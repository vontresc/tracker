// Tracker firmware (Phase 5) — T-Beam Supreme.
// Phase 5: QMI8658+QMC6310 Madgwick attitude, baro pad-relative altitude, flight state machine,
//          LANDED beacon (0.2 Hz) and low-battery beacon (1/min below 3.3 V) per D8.
// MAX-M10S via UBX (2 Hz NAV-PVT @115200, configurable dyn model), BME280, TDMA telemetry,
// NVS config + Wi-Fi config UI (TR-07) with auto-off (TR-08), OTA (TR-11), NVS network key (PR-10).
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <U8g2lib.h>
#include "board.h"
#include "flog_app.h"
#include "flight_sm.h"
#include "sensors.h"
#include "attitude.h"
#include "ble_console.h"
#include "flog_export.h"
#include "keyhex.h"
#include "netkey.h"
#include "proto.h"
#include "radio_link.h"
#include "web_tracker.h"
#include "webcommon.h"

#ifndef FW_NAME
#define FW_NAME "tracker"
#endif

// ---------------- persistent config (TR-07) ----------------
struct TrackerCfg {
  uint16_t id = 0x0001;
  uint8_t  slot = 0;                 // 0..3
  char     name[17] = "rocket";
  float    freqMHz = LORA_FREQ_MHZ;
  uint8_t  profile = 1;              // 0 fast SF7, 1 normal SF9, 2 long SF10
  int8_t   powerDbm = 17;
  uint8_t  rateHz = 2;               // 1 or 2
  uint8_t  dynModel = 8;             // u-blox: 8 = airborne <4g
  uint16_t wifiOffMin = 10;          // 0 = never
  float    declDeg = -2.5f;          // magnetic declination (deg, E positive). Madison WI ~ -2.5
  uint8_t  noseAxis = 2;             // flight::Axis: 2 = +Y (top edge of the T-Beam points out of the nose)
};
static TrackerCfg cfg;
static constexpr const char* kCfgNs = "trkcfg";
static constexpr const char* kWifiNs = "trkwifi";
static const char* kProfileNames[] = {"fast", "normal", "long"};
static const uint8_t kProfileSf[] = {7, 9, 10};

static void loadCfg() {
  Preferences p; p.begin(kCfgNs, true);
  cfg.id = p.getUShort("id", cfg.id);
  cfg.slot = p.getUChar("slot", cfg.slot) & 3;
  p.getString("name", cfg.name, sizeof cfg.name);
  if (!cfg.name[0]) strcpy(cfg.name, "rocket");
  cfg.freqMHz = p.getFloat("freq", cfg.freqMHz);
  cfg.profile = min<uint8_t>(p.getUChar("prof", cfg.profile), 2);
  cfg.powerDbm = constrain(p.getChar("pwr", cfg.powerDbm), 2, RADIO_MAX_DBM);
  cfg.rateHz = p.getUChar("rate", cfg.rateHz) == 1 ? 1 : 2;
  cfg.dynModel = p.getUChar("dyn", cfg.dynModel);
  cfg.wifiOffMin = p.getUShort("wifioff", cfg.wifiOffMin);
  cfg.declDeg = p.getFloat("decl", cfg.declDeg);
  cfg.noseAxis = p.getUChar("nose", cfg.noseAxis) % 6;
  p.end();
  if (cfg.profile == 2) cfg.rateHz = 1;   // SF10 doesn't fit a 110 ms slot at 2 Hz (plan §4.1)
}

static void saveCfg() {
  Preferences p; p.begin(kCfgNs, false);
  p.putUShort("id", cfg.id); p.putUChar("slot", cfg.slot); p.putString("name", cfg.name);
  p.putFloat("freq", cfg.freqMHz); p.putUChar("prof", cfg.profile); p.putChar("pwr", cfg.powerDbm);
  p.putUChar("rate", cfg.rateHz); p.putUChar("dyn", cfg.dynModel); p.putUShort("wifioff", cfg.wifiOffMin);
  p.putFloat("decl", cfg.declDeg);
  p.putUChar("nose", cfg.noseAxis);
  p.end();
}

// ---------------- TDMA (PR-06) ----------------
// 2 Hz: 500 ms frame = 4 x 110 ms tracker slots + 60 ms uplink. 1 Hz: everything doubles.
static uint32_t frameMs() { return cfg.rateHz == 2 ? 500 : 1000; }
static uint32_t slotMs()  { return cfg.rateHz == 2 ? 110 : 220; }
static constexpr uint32_t kGuardMs = 10;

static SFE_UBLOX_GNSS_SERIAL gnss;
static U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
static uint8_t key[proto::kKeyLen];

static bool gnssOk = false, radioOk = false, oledOk = false;
static proto::Telemetry tlm;
static uint32_t txCount = 0, txFail = 0, lastTxFrame = UINT32_MAX;
static bool slotSoon(uint32_t ms);
static bool uplinkSoon(uint32_t ms);
static uint32_t lastBaroMs = 0, lastOledMs = 0, lastPrintMs = 0;
static volatile uint32_t ppsMicros = 0;
static uint32_t itowAtPps = 0;
static uint32_t wifiOffAtMs = 0;           // 0 = never
static volatile bool s_reconfigRadio = false, s_reconfigGnss = false;
static flog::AppLog s_log;
static constexpr float kLowBattV = 3.3f;
static uint32_t s_loopMaxUs = 0, s_loopN = 0, s_slotMiss = 0, s_lastLoopUs = 0;
static uint32_t s_tGnss = 0, s_tTx = 0, s_tWeb = 0, s_tOled = 0;     // D8: below this, beacon at 1/min
static uint16_t s_lastCmdSeq = 0; static bool s_haveCmdSeq = false;
static bool s_ackPending = false; static proto::Ack s_ack;
static bool s_powerOffAfterAck = false;
static constexpr uint32_t kUplinkSlackMs = 8;    // listen this long past the frame end (slot 0 transmits again at +10 ms)
static uint32_t s_rxTestUntilMs = 0;
static bool s_rxDump = false;                    // debug: print every packet heard in the listen window             // debug: keep the receiver on between our own TX slots   // listen this long past the frame end for the base uplink   // remote PowerOff: shut down once the ACK has been sent
static uint32_t s_listenUntilMs = 0;
static uint32_t s_cmdRx = 0, s_cmdBad = 0, s_rxAny = 0, s_listenOpen = 0, s_listenMs = 0, s_txEndInFrame = 0;
static uint32_t s_unixS = 0, s_unixAtMs = 0;   // last GNSS UTC fix and millis() at that time
static uint32_t nowUnix() { return s_unixS ? s_unixS + (millis() - s_unixAtMs) / 1000 : 0; }

static void IRAM_ATTR onPps() { ppsMicros = micros(); }

static bool tdmaActive() { return tlm.timeValid && ppsMicros; }

// ---------------- GNSS ----------------
static void applyGnssModel() {
  bool dm = gnss.setDynamicModel((dynModel)cfg.dynModel);
  bool nr = gnss.setNavigationFrequency(cfg.rateHz);
  Serial.printf("GNSS: dynModel %u %s, nav %u Hz %s\n", cfg.dynModel, dm ? "OK" : "FAIL", cfg.rateHz, nr ? "OK" : "FAIL");
}

static bool beginGnss() {
  for (uint32_t baud : {115200u, 9600u, 38400u}) {
    Serial1.begin(baud, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);
    if (gnss.begin(Serial1, 500)) {
      Serial.printf("GNSS: u-blox found at %lu baud\n", (unsigned long)baud);
      if (baud != 115200) {
        gnss.setSerialRate(115200); delay(100);
        Serial1.updateBaudRate(115200); delay(100);
        if (!gnss.begin(Serial1, 1000)) { Serial.println("GNSS: lost after baud switch"); return false; }
      }
      gnss.setUART1Output(COM_TYPE_UBX);
      applyGnssModel();
      gnss.setAutoPVT(true);
      if (gnss.getModuleInfo())
        Serial.printf("GNSS: %s  FW %s  PROT %d.%02d\n", gnss.getModuleName(), gnss.getFirmwareType(),
                      gnss.getProtocolVersionHigh(), gnss.getProtocolVersionLow());
      return true;
    }
  }
  Serial.println("GNSS: not responding to UBX");
  return false;
}

static void readGnss() {
  if (!gnssOk || slotSoon(40) || uplinkSoon(150)) return;   // PVT bytes wait in the UART buffer; TX slot / uplink first
  if (!gnss.getPVT(0)) return;
  uint8_t fix = gnss.getFixType(0);
  tlm.fix3d     = (fix == 3 || fix == 4) && gnss.getGnssFixOk(0);
  tlm.timeValid = gnss.getTimeValid(0);
  tlm.itowMs    = gnss.getTimeOfWeek(0);
  tlm.latDeg    = gnss.getLatitude(0) / 1e7;
  tlm.lonDeg    = gnss.getLongitude(0) / 1e7;
  tlm.altMslM   = gnss.getAltitudeMSL(0) / 1000.0f;
  tlm.velN      = gnss.getNedNorthVel(0) / 1000.0f;
  tlm.velE      = gnss.getNedEastVel(0) / 1000.0f;
  tlm.velD      = gnss.getNedDownVel(0) / 1000.0f;
  tlm.velValid  = tlm.fix3d;
  tlm.sats      = gnss.getSIV(0);
  tlm.hAccM     = gnss.getHorizontalAccEst(0) / 1000.0f;
  if (tlm.timeValid) itowAtPps = (tlm.itowMs / 1000) * 1000;
  if (tlm.timeValid && gnss.getDateValid(0)) { s_unixS = gnss.getUnixEpoch(0); s_unixAtMs = millis(); }
  sensors::setGps(tlm.fix3d, tlm.altMslM, -tlm.velD);
}

// Pull the latest sensor-task snapshot into the telemetry frame (baro, attitude, flight state).
static sensors::Snapshot s_snap;
static void pullSensors() {
  s_snap = sensors::get();
  tlm.baroValid = s_snap.baroOk && s_snap.pressurePa > 1000;
  tlm.pressurePa = s_snap.pressurePa; tlm.tempC = s_snap.tempC;
  tlm.attValid = s_snap.imuOk;
  tlm.rollDeg = s_snap.roll; tlm.pitchDeg = s_snap.pitch; tlm.headingDeg = s_snap.heading;
  tlm.state = s_snap.state;
}

// D8 beacon rate: normal rate in flight, 0.2 Hz after landing, 1/min below 3.3 V on battery.
static uint32_t beaconIntervalMs() {
  bool onBattery = board::pmuStatus().vbusMv < 4000;
  if (onBattery && tlm.battV > 0.5f && tlm.battV < kLowBattV) return 60000;
  if (tlm.state == proto::FlightState::Landed) return 5000;
  return 0;   // 0 = every TDMA frame
}

// ---------------- radio ----------------
static bool beginRadio() {
  radio_link::Settings rs;
  rs.freqMHz = cfg.freqMHz;
  rs.sf = kProfileSf[cfg.profile];
  rs.powerDbm = cfg.powerDbm;
  bool ok = radio_link::begin(rs);
  Serial.printf("Radio: %s  %.1f MHz SF%u BW%.0f +%d dBm  %u Hz  airtime(44B)=%.1f ms  slot %u/%lums\n", ok ? "OK" : "FAIL",
                rs.freqMHz, rs.sf, rs.bwKHz, rs.powerDbm, cfg.rateHz, radio_link::airtimeMs(proto::kTelemetryLen),
                cfg.slot, (unsigned long)slotMs());
  return ok;
}

static uint32_t netNowMs() {
  return tdmaActive() ? itowAtPps + (micros() - ppsMicros) / 1000
                      : millis() + (cfg.id * 37) % frameMs();      // ALOHA fallback
}
// The TX window is only ~25 ms of each 500 ms frame, and the main loop polls for it. Anything slow in the
// loop (OLED redraw ~40-140 ms, every 500 ms = the same period as the frame) can phase-lock onto the
// window and suppress transmissions for minutes. Slow work therefore asks slotSoon() first and defers.
static uint32_t msToSlot() {
  uint32_t inFrame = netNowMs() % frameMs(), start = cfg.slot * slotMs() + kGuardMs;
  return (start + frameMs() - inFrame) % frameMs();
}
static bool slotSoon(uint32_t ms) { return radioOk && msToSlot() < ms; }
// ms until the base's uplink window (after the 4 tracker slots); 0 while inside it.
static uint32_t msToUplink() {
  uint32_t inF = netNowMs() % frameMs(), u = 4 * slotMs();
  return inF < u ? u - inF : 0;
}
static bool uplinkSoon(uint32_t ms) { return s_listenUntilMs && msToUplink() < ms; }
static bool slotDue(uint32_t& frameOut) {
  uint32_t nowMs = netNowMs();
  uint32_t frame = nowMs / frameMs(), inFrame = nowMs % frameMs();
  uint32_t start = cfg.slot * slotMs() + kGuardMs;
  // latest start that still finishes inside our slot
  uint32_t air = (uint32_t)radio_link::airtimeMs(proto::kTelemetryLen) + 1;
  uint32_t win = slotMs() > air + kGuardMs + 5 ? slotMs() - air - kGuardMs - 5 : 10;
  frameOut = frame;
  return inFrame >= start && inFrame < start + win && frame != lastTxFrame;
}

static void setupWeb();
extern uint32_t s_credsUntil;
// ---------------- uplink (Phase 6) ----------------
// The base transmits commands in the frame's uplink window (after the 4 tracker slots: 440..500 ms at 2 Hz).
// After our own TX we keep the radio in RX until that window has passed, then go to standby.
static void applyCommand(const proto::Command& c) {
  uint8_t res = 0;
  switch (c.cmd) {
    case proto::Cmd::WifiOn:
      if (!web::running()) setupWeb();
      wifiOffAtMs = cfg.wifiOffMin ? millis() + cfg.wifiOffMin * 60000UL : 0;
      s_credsUntil = millis() + 10000;
      ble::advertise(true);
      Serial.println("[uplink] wifi + bluetooth on (remote)");
      break;
    case proto::Cmd::Rearm:
      sensors::rearm(); tlm.state = proto::FlightState::Pad;
      Serial.println("[uplink] rearm (remote)");
      break;
    case proto::Cmd::PowerOff:
      if (tlm.state == proto::FlightState::Boost || tlm.state == proto::FlightState::Coast || tlm.state == proto::FlightState::Descent) {
        res = 2; Serial.println("[uplink] power off refused: in flight");
      } else { s_powerOffAfterAck = true; Serial.println("[uplink] power off (remote): after the ACK"); }
      break;
    default: res = 1;
  }
  s_ack.trackerId = cfg.id; s_ack.slot = cfg.slot; s_ack.cmdSeq = c.seq; s_ack.result = res;
  s_ackPending = true;
}

static void pollUplink() {
  if (!s_listenUntilMs) return;
  radio_link::RxPacket p;
  if (radio_link::poll(p)) {
    s_rxAny++;
    if (s_rxDump) {
      char h[100]; int n = 0;
      for (size_t i = 0; i < p.len && i < 20 && n < 90; i++) n += snprintf(h + n, sizeof h - n, "%02X", p.data[i]);
      Serial.printf("[rxdump] len=%u rssi=%.0f snr=%.1f at %lu ms into listen: %s\n", (unsigned)p.len, p.rssi, p.snr,
                    (unsigned long)(s_listenMs - (s_listenUntilMs - millis())), h);
    }
    proto::Command c;
    auto r = proto::decodeCommand(p.data, p.len, key, c);
    if (r == proto::DecodeResult::Ok && (c.targetId == cfg.id || c.targetId == 0xFFFF)) {
      s_cmdRx++;
      bool dup = s_haveCmdSeq && c.seq == s_lastCmdSeq;
      if (!dup) { s_lastCmdSeq = c.seq; s_haveCmdSeq = true; applyCommand(c); }
      else { s_ack.trackerId = cfg.id; s_ack.slot = cfg.slot; s_ack.cmdSeq = c.seq; s_ack.result = 0; s_ackPending = true; }  // re-ACK retries
    } else if (r == proto::DecodeResult::BadTag) s_cmdBad++;
  }
  if (s_rxTestUntilMs && (int32_t)(millis() - s_rxTestUntilMs) < 0) return;   // rxtest: never drop to standby
  if ((int32_t)(millis() - s_listenUntilMs) >= 0) { s_listenUntilMs = 0; radio_link::standby(); }
}

// ---------------- OLED ----------------
uint32_t s_credsUntil = 10000;             // show Wi-Fi credentials for the first 10 s

static bool drawCreds() {
  if (!web::running() || (int32_t)(millis() - s_credsUntil) >= 0) return false;
  const auto& c = web::config();
  char l[40];
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 10, "WIFI CONFIG");
  oled.drawHLine(0, 12, 128);
  oled.drawStr(0, 24, c.apSsid.c_str());
  snprintf(l, sizeof l, "pw %s", c.apPass.c_str()); oled.drawStr(0, 36, l);
  snprintf(l, sizeof l, "http://%s/", web::apIp().c_str()); oled.drawStr(0, 48, l);
  oled.drawStr(0, 60, "login: admin + pw");
  oled.sendBuffer();
  return true;
}

static void drawOledInner();
static void drawOled() {
  if (!oledOk || millis() - lastOledMs < 500) return;
  if (slotSoon(170) || uplinkSoon(170)) return;   // never let a redraw straddle our TX slot or the uplink window
  lastOledMs = millis();
  if (!sensors::i2cLock(20)) return;      // shares Wire with BME280/QMC6310 in the sensor task
  if (!drawCreds()) drawOledInner();
  sensors::i2cUnlock();
}
static void drawOledInner() {
  char l[32];
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  snprintf(l, sizeof l, "TRK %04X s%u %s", cfg.id, cfg.slot, kProfileNames[cfg.profile]); oled.drawStr(0, 10, l);
  snprintf(l, sizeof l, "%s sats %u %s", tlm.fix3d ? "3D" : "nofix", tlm.sats, tdmaActive() ? "TDMA" : "ALOHA"); oled.drawStr(0, 22, l);
  snprintf(l, sizeof l, "%.5f %.5f", tlm.latDeg, tlm.lonDeg); oled.drawStr(0, 34, l);
  snprintf(l, sizeof l, "%s %+.0fm r%+.0f p%+.0f", flight::stateName(s_snap.state), s_snap.relAlt, tlm.rollDeg, tlm.pitchDeg); oled.drawStr(0, 46, l);
  if (web::running()) {
    long left = wifiOffAtMs ? ((long)(wifiOffAtMs - millis())) / 1000 : -1;
    if (left >= 0) snprintf(l, sizeof l, "WiFi %lum %.2fV tx%lu", (unsigned long)(left / 60 + 1), tlm.battV, (unsigned long)txCount);
    else snprintf(l, sizeof l, "WiFi on %.2fV tx%lu", tlm.battV, (unsigned long)txCount);
  } else snprintf(l, sizeof l, "tx %lu  bat %.2fV", (unsigned long)txCount, tlm.battV);
  oled.drawStr(0, 58, l);
  oled.sendBuffer();
}

// ---------------- web (TR-07/TR-08/TR-11) ----------------
static void sendAsset(AsyncWebServerRequest* r, const char* path) {
  for (size_t i = 0; i < kWebAssetCount_tracker; i++)
    if (!strcmp(kWebAssets_tracker[i].path, path)) {
      auto* resp = r->beginResponse(200, kWebAssets_tracker[i].mime, kWebAssets_tracker[i].data, kWebAssets_tracker[i].len);
      resp->addHeader("Content-Encoding", "gzip"); resp->addHeader("Cache-Control", "no-cache");
      r->send(resp); return;
    }
  r->send(404);
}

static void setupWeb() {
  web::Config wc = web::loadConfig(kWifiNs, "Tracker");
  AsyncWebServer& srv = web::begin(wc, FW_NAME);
  srv.on("/", HTTP_GET, [](AsyncWebServerRequest* r) { if (web::requireAuth(r)) sendAsset(r, "/"); });
  srv.on("/api/config", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    JsonDocument d; char idb[5], fp[9];
    snprintf(idb, sizeof idb, "%04X", cfg.id);
    netkey::fingerprint(key, fp);
    d["id"] = idb; d["slot"] = cfg.slot; d["name"] = cfg.name;
    char fq[8]; snprintf(fq, sizeof fq, "%.1f", cfg.freqMHz); d["freq"] = fq;
    d["profile"] = kProfileNames[cfg.profile]; d["power"] = cfg.powerDbm; d["rate"] = cfg.rateHz;
    d["dyn"] = cfg.dynModel; d["wifi_off"] = cfg.wifiOffMin; d["key_fp"] = fp; d["decl"] = cfg.declDeg;
    d["nose"] = flight::axisName((flight::Axis)cfg.noseAxis);
    String o; serializeJson(d, o); r->send(200, "application/json", o);
  });
  srv.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    JsonDocument d;
    d["fix"] = tlm.fix3d; d["sats"] = tlm.sats; d["hacc"] = tlm.hAccM; d["lat"] = tlm.latDeg; d["lon"] = tlm.lonDeg;
    d["alt"] = tlm.altMslM; d["baro"] = tlm.baroValid; d["p"] = tlm.pressurePa; d["t"] = tlm.tempC; d["bat"] = tlm.battV;
    d["tx"] = txCount; d["txfail"] = txFail; d["tdma"] = tdmaActive(); d["up"] = millis() / 1000;
    d["wifi_left"] = wifiOffAtMs ? (long)(wifiOffAtMs - millis()) / 1000 : -1;
    d["log_n"] = s_log.ring().count(); d["log_cap"] = s_log.ring().capacity();
    const auto im = sensors::get();
    d["state"] = flight::stateName(im.state); d["rel_alt"] = im.relAlt; d["vz"] = im.vz; d["max_alt"] = im.maxAlt;
    d["pad_pa"] = im.padPa;
    d["imu"] = im.imuOk; d["mag"] = im.magOk; d["magcal"] = im.magCal; d["magcal_active"] = sensors::calActive();
    d["roll"] = im.roll; d["pitch"] = im.pitch; d["hdg"] = im.heading; d["g"] = im.accelG;
    d["imu_hz"] = im.imuHz; d["baro_hz"] = im.baroHz; d["gyro_zeroed"] = im.gyroZeroed; d["tilt"] = im.tilt;
    d["nose"] = flight::axisName((flight::Axis)im.noseAxis);
    String o; serializeJson(d, o); r->send(200, "application/json", o);
  });
  srv.on("/api/config", HTTP_POST, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    auto arg = [&](const char* k) { return r->hasParam(k, true) ? r->getParam(k, true)->value() : String(); };
    TrackerCfg n = cfg; String v;
    if ((v = arg("id")).length()) { long id = strtol(v.c_str(), nullptr, 16); if (id < 1 || id > 0xFFFF) { r->send(400, "text/plain", "ID must be 0001-FFFF"); return; } n.id = id; }
    if ((v = arg("slot")).length()) n.slot = v.toInt() & 3;
    if ((v = arg("name")).length()) { v.substring(0, 16).toCharArray(n.name, sizeof n.name); }
    if ((v = arg("freq")).length()) { float f = v.toFloat(); if (f < 919.0f || f > 926.0f) { r->send(400, "text/plain", "channel 919-926 MHz"); return; } n.freqMHz = f; }
    if ((v = arg("profile")).length()) { for (uint8_t i = 0; i < 3; i++) if (v == kProfileNames[i]) n.profile = i; }
    if ((v = arg("power")).length()) n.powerDbm = constrain(v.toInt(), 2, RADIO_MAX_DBM);
    if ((v = arg("rate")).length()) n.rateHz = v.toInt() == 1 ? 1 : 2;
    if ((v = arg("dyn")).length()) { int m = v.toInt(); if (m == 0 || (m >= 2 && m <= 8)) n.dynModel = m; }
    if ((v = arg("wifi_off")).length()) n.wifiOffMin = constrain(v.toInt(), 0, 240);
    if ((v = arg("nose")).length()) { flight::Axis ax; if (!flight::parseAxis(v.c_str(), ax)) { r->send(400, "text/plain", "nose axis +X/-X/+Y/-Y/+Z/-Z"); return; } n.noseAxis = (uint8_t)ax; }
    if ((v = arg("decl")).length()) { float dd = v.toFloat(); if (dd < -30 || dd > 30) { r->send(400, "text/plain", "declination -30..30"); return; } n.declDeg = dd; }
    if (n.profile == 2 && n.rateHz == 2) { r->send(400, "text/plain", "Long (SF10) only fits at 1 Hz"); return; }
    String msg = "Saved.";
    if ((v = arg("netkey")).length()) {
      if (!netkey::set(v.c_str(), key)) { r->send(400, "text/plain", "network key must be 32 hex chars"); return; }
      msg += " Network key changed — update the base too.";
    }
    if ((v = arg("ap_pass")).length()) {
      if (v.length() < 8 || v.length() > 63) { r->send(400, "text/plain", "AP password must be 8-63 chars"); return; }
      web::Config c = web::config(); c.apPass = v; web::saveConfig(kWifiNs, c);
      msg += " New AP password applies after reboot.";
    }
    bool radioChanged = n.freqMHz != cfg.freqMHz || n.profile != cfg.profile || n.powerDbm != cfg.powerDbm;
    bool gnssChanged = n.dynModel != cfg.dynModel || n.rateHz != cfg.rateHz;
    if (n.declDeg != cfg.declDeg) sensors::setDeclination(n.declDeg);
    if (n.noseAxis != cfg.noseAxis) sensors::setNoseAxis(n.noseAxis);
    cfg = n; saveCfg();
    tlm.trackerId = cfg.id; tlm.slot = cfg.slot;
    if (radioChanged) s_reconfigRadio = true;
    if (gnssChanged) s_reconfigGnss = true;
    if (cfg.wifiOffMin) wifiOffAtMs = millis() + cfg.wifiOffMin * 60000UL; else wifiOffAtMs = 0;
    r->send(200, "text/plain", msg);
  });
  s_log.addRoutes(srv, web::requireAuth, "tracker");
  srv.on("/api/debug", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    JsonDocument d; uint32_t now = millis();
    auto g = d["gps"].to<JsonObject>();
    g["ok"] = gnssOk; g["fix3d"] = tlm.fix3d; g["time_valid"] = tlm.timeValid; g["sats"] = tlm.sats; g["hacc_m"] = tlm.hAccM;
    g["lat"] = tlm.latDeg; g["lon"] = tlm.lonDeg; g["alt"] = tlm.altMslM; g["vn"] = tlm.velN; g["ve"] = tlm.velE; g["vd"] = tlm.velD;
    g["itow"] = tlm.itowMs; g["unix"] = nowUnix(); g["pps_age_ms"] = ppsMicros ? (micros() - ppsMicros) / 1000 : -1;
    g["dyn"] = cfg.dynModel; g["rate_hz"] = cfg.rateHz;
    auto l = d["link"].to<JsonObject>();
    const auto& rs = radio_link::settings();
    l["freq"] = rs.freqMHz; l["sf"] = rs.sf; l["bw"] = rs.bwKHz; l["cr"] = rs.cr; l["power"] = rs.powerDbm; l["sync"] = rs.syncWord;
    l["airtime_ms"] = radio_link::airtimeMs(proto::kTelemetryLen); l["radio_err"] = radio_link::lastError();
    l["tx"] = txCount; l["tx_fail"] = txFail; l["seq"] = tlm.seq; l["tdma"] = tdmaActive(); l["slot"] = cfg.slot;
    l["frame_ms"] = frameMs(); l["slot_ms"] = slotMs(); l["beacon_ms"] = beaconIntervalMs();
    l["uplink_rx"] = s_rxAny; l["cmd_rx"] = s_cmdRx; l["cmd_bad"] = s_cmdBad; l["listen_windows"] = s_listenOpen;
    l["last_cmd_seq"] = s_lastCmdSeq; l["key_fp"] = ""; { char fp[9]; netkey::fingerprint(key, fp); l["key_fp"] = fp; }
    auto lp = d["loop"].to<JsonObject>();
    lp["n"] = s_loopN; lp["max_gap_us"] = s_loopMaxUs; lp["gnss_us"] = s_tGnss; lp["tx_us"] = s_tTx; lp["web_us"] = s_tWeb; lp["oled_us"] = s_tOled;
    auto im = sensors::get(); auto se = d["sensors"].to<JsonObject>();
    se["imu"] = im.imuOk; se["mag"] = im.magOk; se["magcal"] = im.magCal; se["baro"] = im.baroOk; se["imu_hz"] = im.imuHz; se["baro_hz"] = im.baroHz;
    se["gyro_zeroed"] = im.gyroZeroed; se["accel_g"] = im.accelG; se["tilt"] = im.tilt; se["state"] = flight::stateName(im.state); se["false_launches"] = im.falseLaunches;
    se["rel_alt"] = im.relAlt; se["vz"] = im.vz; se["pad_pa"] = im.padPa; se["p"] = im.pressurePa;
    auto sy = d["sys"].to<JsonObject>();
    sy["fw"] = FW_NAME; sy["build"] = kWebBuild_tracker; sy["uptime_s"] = now / 1000; sy["heap"] = ESP.getFreeHeap();
    sy["heap_min"] = ESP.getMinFreeHeap(); sy["bat"] = tlm.battV; sy["vbus"] = board::pmuStatus().vbusMv / 1000.0;
    sy["log_n"] = s_log.ring().count(); sy["log_cap"] = s_log.ring().capacity(); sy["log_drop"] = s_log.dropped(); sy["log_write_max_ms"] = s_log.maxWriteUs() / 1000; sy["ws"] = web::clientCount();
    sy["wifi_left_s"] = wifiOffAtMs ? (long)(wifiOffAtMs - now) / 1000 : -1; sy["reset_reason"] = (int)esp_reset_reason();
    s_loopMaxUs = s_tGnss = s_tTx = s_tWeb = s_tOled = 0; s_loopN = 0;       // per-poll maxima
    String out; serializeJson(d, out);
    auto* resp = r->beginResponse(200, "application/json", out); resp->addHeader("Cache-Control", "no-store"); r->send(resp);
  });
  srv.on("/debug", HTTP_GET, [](AsyncWebServerRequest* r) { if (web::requireAuth(r)) sendAsset(r, "/debug.html"); });
  srv.on("/gpscard.js", HTTP_GET, [](AsyncWebServerRequest* r) { sendAsset(r, "/gpscard.js"); });   // GPS status card
  srv.on("/api/magcal", HTTP_POST, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    String a = r->hasParam("a", true) ? r->getParam("a", true)->value() : "";
    if (a == "start") { sensors::calStart(); r->send(200, "text/plain", "Calibrating: rotate the tracker slowly through every orientation, then press Finish."); }
    else if (a == "done") { bool ok = sensors::calFinish(); r->send(ok ? 200 : 400, "text/plain", ok ? "Magnetometer calibration saved." : "Not enough rotation — try again."); }
    else r->send(400, "text/plain", "a=start|done");
  });
  srv.on("/api/rearm", HTTP_POST, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    sensors::rearm(); tlm.state = proto::FlightState::Pad;
    r->send(200, "text/plain", "State reset to PAD; pad reference and gyro zero re-acquiring (keep still ~2 s).");
  });
  wifiOffAtMs = cfg.wifiOffMin ? millis() + cfg.wifiOffMin * 60000UL : 0;
  Serial.printf("[web] tracker config at http://%s/  AP '%s'  auto-off %u min\n", web::apIp().c_str(),
                wc.apSsid.c_str(), cfg.wifiOffMin);
}

static void powerOffNow(const char* why);
static void handleCommand(String c, Print& out, bool fromUsb);
// ---------------- shared by the serial console and the Bluetooth link ----------------
static void printStatus(Print& out) {
  const auto im = sensors::get();
  char b[700]; int n = 0;
  n += snprintf(b + n, sizeof b - n, "{\"type\":\"status\",\"up\":%lu,\"bat\":%.2f,\"usb\":%d,\"fix\":%d,\"sats\":%u,\"hacc\":%.1f,"
                "\"lat\":%.6f,\"lon\":%.6f,\"alt\":%.1f,\"tdma\":%d,\"tx\":%lu,\"txfail\":%lu,",
                (unsigned long)(millis() / 1000), tlm.battV, board::pmuStatus().vbusMv > 4000, tlm.fix3d, tlm.sats, tlm.hAccM,
                tlm.latDeg, tlm.lonDeg, tlm.altMslM, tdmaActive(), (unsigned long)txCount, (unsigned long)txFail);
  n += snprintf(b + n, sizeof b - n, "\"state\":\"%s\",\"rel\":%.2f,\"vz\":%.2f,\"max\":%.1f,\"p\":%.0f,\"t\":%.1f,\"g\":%.2f,"
                "\"roll\":%.1f,\"pitch\":%.1f,\"tilt\":%.1f,\"hdg\":%.1f,\"zeroed\":%d,\"mag\":%d,\"magcal\":%d,\"imu_hz\":%.0f,\"baro_hz\":%.0f,",
                flight::stateName(im.state), im.relAlt, im.vz, im.maxAlt, im.pressurePa, im.tempC, im.accelG,
                im.roll, im.pitch, im.tilt, im.heading, im.gyroZeroed, im.magOk, im.magCal, im.imuHz, im.baroHz);
  n += snprintf(b + n, sizeof b - n, "\"cmd_rx\":%lu,\"cmd_bad\":%lu,\"log_n\":%lu,\"wifi\":%d}\n",
                (unsigned long)s_cmdRx, (unsigned long)s_cmdBad, (unsigned long)s_log.ring().count(), web::running());
  out.write((const uint8_t*)b, n);
}

// Same validation rules as the web form (POST /api/config) and the WisBlock console.
static void handleSet(const String& kv, Print& out) {
  auto err = [&](const char* m) { out.printf("{\"type\":\"err\",\"msg\":\"%s\"}\n", m); };
  int sp = kv.indexOf(' '); if (sp < 0) { err("set <key> <value>"); return; }
  String k = kv.substring(0, sp), v = kv.substring(sp + 1); v.trim();
  TrackerCfg n = cfg;
  if (k == "id") { long id = strtol(v.c_str(), nullptr, 16); if (id < 1 || id > 0xFFFF) { err("id 0001-FFFF (hex)"); return; } n.id = id; }
  else if (k == "slot") n.slot = v.toInt() & 3;
  else if (k == "name") v.substring(0, 16).toCharArray(n.name, sizeof n.name);
  else if (k == "freq") { float f = v.toFloat(); if (f < 919.0f || f > 926.0f) { err("freq 919-926 MHz"); return; } n.freqMHz = f; }
  else if (k == "profile") { bool ok = false; for (uint8_t i = 0; i < 3; i++) if (v == kProfileNames[i]) { n.profile = i; ok = true; } if (!ok) { err("profile fast|normal|long"); return; } }
  else if (k == "power") n.powerDbm = constrain(v.toInt(), 2, RADIO_MAX_DBM);
  else if (k == "rate") n.rateHz = v.toInt() == 1 ? 1 : 2;
  else if (k == "dyn") { int m = v.toInt(); if (!(m == 0 || (m >= 2 && m <= 8))) { err("dyn 0,2..8"); return; } n.dynModel = m; }
  else if (k == "wifi_off") n.wifiOffMin = constrain(v.toInt(), 0, 240);
  else if (k == "decl") { float d = v.toFloat(); if (d < -30 || d > 30) { err("decl -30..30"); return; } n.declDeg = d; }
  else if (k == "nose") { flight::Axis ax; if (!flight::parseAxis(v.c_str(), ax)) { err("nose +X|-X|+Y|-Y|+Z|-Z"); return; } n.noseAxis = (uint8_t)ax; }
  else { err("keys: id slot name freq profile power rate dyn wifi_off decl nose"); return; }
  if (n.profile == 2 && n.rateHz == 2) { if (k == "rate") { err("long (SF10) only fits at 1 Hz"); return; } n.rateHz = 1; }
  bool radioChanged = n.freqMHz != cfg.freqMHz || n.profile != cfg.profile || n.powerDbm != cfg.powerDbm;
  bool gnssChanged = n.dynModel != cfg.dynModel || n.rateHz != cfg.rateHz;
  if (n.declDeg != cfg.declDeg) sensors::setDeclination(n.declDeg);
  if (n.noseAxis != cfg.noseAxis) sensors::setNoseAxis(n.noseAxis);
  cfg = n; saveCfg();
  tlm.trackerId = cfg.id; tlm.slot = cfg.slot;
  if (radioChanged) s_reconfigRadio = true;
  if (gnssChanged) s_reconfigGnss = true;
  handleCommand("cfg", out, false);
}

// One page of a log export, so a slow Bluetooth link never holds the log mutex (or the loop) for long.
static void logChunk(flog::Format f, uint32_t from, uint32_t cnt, Print& out) {
  static flog::Exporter* ex = nullptr;
  static flog::Format exFmt = flog::Format::Csv;
  static char buf[512];
  size_t n;
  if (from == 0 || !ex || exFmt != f) {
    s_log.flush();
    delete ex; ex = new flog::Exporter(f, cfg.name); exFmt = f;
    n = ex->header(buf, sizeof buf); out.write((const uint8_t*)buf, n);
  }
  uint32_t it = from, sent = 0, total; flog::TlmRec r;
  std::string rows;
  s_log.lock();
  total = s_log.ring().count();
  while (sent < cnt && s_log.ring().next(it, &r)) { n = ex->row(r, buf, sizeof buf); rows.append(buf, n); sent++; }
  s_log.unlock();
  out.write((const uint8_t*)rows.data(), rows.size());
  bool done = it >= total;
  if (done) { n = ex->footer(buf, sizeof buf); out.write((const uint8_t*)buf, n); }
  out.printf("{\"type\":\"logchunk\",\"next\":%lu,\"total\":%lu,\"done\":%d}\n", (unsigned long)it, (unsigned long)total, done);
}

// ---------------- serial console ----------------
static String cmdLine;
static void handleCommand(String c, Print& out, bool fromUsb) {
  c.trim(); if (!c.length()) return;
  int sp = c.indexOf(' '); String cmd = sp < 0 ? c : c.substring(0, sp), arg = sp < 0 ? "" : c.substring(sp + 1);
  arg.trim();
  if (cmd == "key") {
    if (arg == "reset") { netkey::resetToBuildDefault(key); }
    else if (arg.length() && !netkey::set(arg.c_str(), key)) { out.println("{\"type\":\"err\",\"msg\":\"key: 32 hex chars | reset\"}"); return; }
    char fp[9]; netkey::fingerprint(key, fp); out.printf("{\"type\":\"ok\",\"key_fp\":\"%s\"}\n", fp);
  } else if (cmd == "wifi") {
    if (arg == "on" && !web::running()) setupWeb(); else if (arg == "off") { web::stop(); wifiOffAtMs = 0; }
    out.printf("{\"type\":\"ok\",\"wifi\":%s}\n", web::running() ? "true" : "false");
  } else if (cmd == "cfg") {
    char fp[9]; netkey::fingerprint(key, fp);
    out.printf("{\"type\":\"cfg\",\"board\":\"%s\",\"id\":\"%04X\",\"name\":\"%s\",\"slot\":%u,\"freq\":%.1f,\"profile\":\"%s\",\"power\":%d,"
               "\"rate\":%u,\"dyn\":%u,\"wifi_off\":%u,\"decl\":%.1f,\"nose\":\"%s\",\"key_fp\":\"%s\"}\n",
               BOARD_NAME, cfg.id, cfg.name, cfg.slot, cfg.freqMHz, kProfileNames[cfg.profile], cfg.powerDbm, cfg.rateHz, cfg.dynModel,
               cfg.wifiOffMin, cfg.declDeg, flight::axisName((flight::Axis)cfg.noseAxis), fp);
  } else if (cmd == "magcal") {
    if (arg == "start") sensors::calStart(); else if (arg == "done") sensors::calFinish();
  } else if (cmd == "rearm") {
    sensors::rearm(); tlm.state = proto::FlightState::Pad; out.println("{\"type\":\"ok\",\"state\":\"PAD\"}");
  } else if (cmd == "imu") {
    const auto im = sensors::get();
    out.printf("{\"type\":\"imu\",\"ok\":%d,\"mag\":%d,\"cal\":%d,\"zeroed\":%d,\"a\":[%.2f,%.2f,%.2f],\"g\":[%.2f,%.2f,%.2f],"
                  "\"bias\":[%.2f,%.2f,%.2f],\"m\":[%.3f,%.3f,%.3f],\"accel_g\":%.2f,\"roll\":%.1f,\"pitch\":%.1f,\"hdg\":%.1f,"
                  "\"n\":%lu,\"imu_hz\":%.0f,\"baro_hz\":%.0f,\"state\":\"%s\",\"rel\":%.2f,\"vz\":%.2f}\n",
                  im.imuOk, im.magOk, im.magCal, im.gyroZeroed, im.ax, im.ay, im.az, im.gx, im.gy, im.gz, im.gyroBias[0],
                  im.gyroBias[1], im.gyroBias[2], im.mx, im.my, im.mz, im.accelG, im.roll, im.pitch, im.heading,
                  (unsigned long)im.imuSamples, im.imuHz, im.baroHz, flight::stateName(im.state), im.relAlt, im.vz);
  } else if (cmd == "uplink") {
    out.printf("{\"type\":\"uplink\",\"rx_any\":%lu,\"cmd_rx\":%lu,\"bad\":%lu,\"windows\":%lu,\"tx_end_in_frame\":%lu,\"listen_ms\":%lu,\"radio_err\":%d}\n",
                  (unsigned long)s_rxAny, (unsigned long)s_cmdRx, (unsigned long)s_cmdBad, (unsigned long)s_listenOpen,
                  (unsigned long)s_txEndInFrame, (unsigned long)s_listenMs, radio_link::lastError());
  } else if (cmd == "loop") {
    out.printf("{\"type\":\"loop\",\"n\":%lu,\"max_gap_us\":%lu,\"gnss_us\":%lu,\"tx_us\":%lu,\"web_us\":%lu,\"oled_us\":%lu,\"tx\":%lu,\"tdma\":%d,\"frame_ms\":%lu}\n",
                  (unsigned long)s_loopN, (unsigned long)s_loopMaxUs, (unsigned long)s_tGnss, (unsigned long)s_tTx,
                  (unsigned long)s_tWeb, (unsigned long)s_tOled, (unsigned long)txCount, tdmaActive(), (unsigned long)frameMs());
    s_loopMaxUs = s_tGnss = s_tTx = s_tWeb = s_tOled = 0; s_loopN = 0;
  } else if (cmd == "log") {
    if (arg == "clear") s_log.clear();
    out.printf("{\"type\":\"log\",\"count\":%lu,\"capacity\":%lu,\"session\":%lu}\n", (unsigned long)s_log.ring().count(),
                  (unsigned long)s_log.ring().capacity(), (unsigned long)s_log.ring().session());
  } else if (cmd == "set") {
    handleSet(arg, out);
  } else if (cmd == "status") {
    printStatus(out);
  } else if (cmd == "logx") {           // chunked export for the Bluetooth page: logx <csv|kml|gpx> <from> <count>
    char f[4] = ""; unsigned long from = 0, cnt = 0;
    if (sscanf(arg.c_str(), "%3s %lu %lu", f, &from, &cnt) != 3 || cnt == 0 || cnt > 200) { out.println("{\"type\":\"err\",\"msg\":\"logx <csv|kml|gpx> <from> <1-200>\"}"); return; }
    logChunk(!strcmp(f, "kml") ? flog::Format::Kml : !strcmp(f, "gpx") ? flog::Format::Gpx : flog::Format::Csv, from, cnt, out);
  } else if (cmd == "ble") {
    if (arg == "on") ble::advertise(true);
    else if (arg == "off" && fromUsb) ble::advertise(false);
    else if (arg == "forget" && fromUsb) ble::forget();
    else if (arg == "pin" && fromUsb) { out.printf("{\"type\":\"ble\",\"pin\":\"%s\"}\n", ble::pin()); return; }
    out.printf("{\"type\":\"ble\",\"adv\":%d,\"connected\":%d,\"name\":\"%s\"}\n", ble::advertising(), ble::connected(), ble::name());
  } else if (cmd == "rxtest") {          // rxtest <seconds>: receiver on continuously, then report counters
    int sec = constrain(arg.toInt(), 1, 120);
    s_rxTestUntilMs = millis() + sec * 1000UL; s_listenUntilMs = s_rxTestUntilMs;
    radio_link::startListening();
    out.printf("{\"type\":\"rxtest\",\"running_s\":%d}\n", sec);
  } else if (cmd == "rxprobe") {        // rxprobe <ms>: raw IRQ flags seen while in RX (no ISR involved)
    float r; uint32_t f = radio_link::rxProbe(constrain(arg.toInt(), 50, 5000), r);
    out.printf("{\"type\":\"rxprobe\",\"flags\":\"0x%04lX\",\"rssi_now\":%.1f}\n", (unsigned long)f, r);
  } else if (cmd == "rxstat") {
    uint32_t i, e; radio_link::rxStats(i, e);
    uint32_t ph, sh; radio_link::rxPathStats(ph, sh);
    out.printf("{\"type\":\"rxpath\",\"via_pin\":%lu,\"via_spi\":%lu}\n", (unsigned long)ph, (unsigned long)sh);
    uint32_t st, fl; int d1; bool la; radio_link::chipState(st, fl, d1, la);
    out.printf("{\"type\":\"chip\",\"status\":\"0x%02lX\",\"mode\":%lu,\"irq_flags\":\"0x%04lX\",\"dio1\":%d,\"latched\":%d}\n",
               (unsigned long)st, (unsigned long)((st >> 4) & 7), (unsigned long)fl, d1, la);
    out.printf("{\"type\":\"rxstat\",\"irqs\":%lu,\"rx_err\":%lu,\"rx_ok\":%lu,\"cmd_rx\":%lu,\"bad_tag\":%lu,\"radio_err\":%d}\n",
               (unsigned long)i, (unsigned long)e, (unsigned long)s_rxAny, (unsigned long)s_cmdRx, (unsigned long)s_cmdBad, radio_link::lastError());
  } else if (cmd == "pwrkey") {
    board::printPowerKey(out);
  } else if (cmd == "poweroff") {
    powerOffNow(fromUsb ? "serial" : "bluetooth");
  } else out.println("{\"type\":\"err\",\"msg\":\"cmds: cfg | key <hex>|reset | wifi on|off | log [clear] | pwrkey | poweroff\"}");
}

// ---------------- power off (PWR button) ----------------
// Hold PWR ~2 s: the AXP2101 long-press IRQ -> show "POWER OFF", flush the log, cut all rails.
// Hold 6 s: the PMU's own hardware shutdown (works even if the firmware is hung). Press PWR again to boot.
// Refused in flight (BOOST/COAST/DESCENT) so a bump can't kill the tracker; the 6 s hardware hold still works.
static void powerOffNow(const char* why) {
  Serial.printf("[power] off (%s): flushing log\n", why);
  if (oledOk && sensors::i2cLock(200)) {
    oled.clearBuffer(); oled.setFont(u8g2_font_9x15B_tf); oled.drawStr(16, 30, "POWER OFF");
    oled.setFont(u8g2_font_6x10_tf); oled.drawStr(4, 52, "press PWR to turn on"); oled.sendBuffer();
    sensors::i2cUnlock();
  }
  s_log.flush();
  radio_link::standby();
  delay(1500);                                   // let the user read the screen; let LittleFS settle
  if (oledOk && sensors::i2cLock(200)) { oled.clearDisplay(); oled.setPowerSave(1); sensors::i2cUnlock(); }
  Serial.flush();
  board::powerOff();
  delay(2000);
  Serial.println("[power] PMU did not cut power (on USB the ESP32 may stay up; unplug USB)");
}

static void pollPowerButton() {
  static uint32_t last = 0;
  if (millis() - last < 50) return;
  last = millis();
  if (!sensors::i2cLock(5)) return;               // PMU is on Wire1, but keep it out of OLED redraws
  int k = board::pollPowerKey();
  sensors::i2cUnlock();
  if (k == 2) {
    bool inFlight = tlm.state == proto::FlightState::Boost || tlm.state == proto::FlightState::Coast ||
                    tlm.state == proto::FlightState::Descent;
    if (inFlight) { Serial.println("[power] long press ignored: in flight (hold 6 s to force)"); return; }
    powerOffNow("PWR button");
  } else if (k == 1 && web::running()) {
    s_credsUntil = millis() + 10000;              // short PWR press: show Wi-Fi credentials, like BOOT
  }
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
  loadCfg();
  Serial.printf("\n### Tracker fw (Phase 5)  id=%04X slot=%u ###\n", cfg.id, cfg.slot);

  board::beginPower();
  board::printPowerRails(Serial);
  board::configurePowerKey(Serial);
  oledOk = oled.begin();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  bool forceWifi = digitalRead(BUTTON_PIN) == LOW;     // hold BOOT at power-on

  sensors::setNoseAxis(cfg.noseAxis);
  sensors::begin(cfg.declDeg);          // starts the 250 Hz sensor/flight task

  pinMode(GPS_PPS, INPUT);
  attachInterrupt(GPS_PPS, onPps, RISING);
  gnssOk = beginGnss();

  netkey::load(key);
  char fp[9]; netkey::fingerprint(key, fp);
  Serial.printf("Network key fingerprint: %s\n", fp);
  radioOk = beginRadio();

  tlm.trackerId = cfg.id;
  tlm.slot = cfg.slot;
  tlm.state = proto::FlightState::Pad;
#ifndef NO_BLE
  ble::begin(cfg.id, key);
#else
  Serial.println("[ble] disabled at build time (NO_BLE)");
#endif
  s_log.begin("/trk", 48000, "/trk.log");   // 48k x 48 B = 2.3 MB (~58% of 3.9 MB fs), ~6.7 h at 2 Hz
  setupWeb();
  if (forceWifi) { wifiOffAtMs = 0; Serial.println("[web] BOOT held: Wi-Fi forced on (no auto-off)"); }
}

void loop() {
  pollUplink();
  // Inside the base's uplink window (the last 60 ms of the frame) do nothing but listen: readGnss() can block
  // for hundreds of ms without a fix (loop max_gap 0.4-1.1 s measured), and a command arriving then was missed.
  // Outside that window the loop runs normally; readGnss/OLED defer when the window is close (uplinkSoon()).
  if (s_listenUntilMs && msToUplink() == 0) {
    while (s_listenUntilMs) { pollUplink(); delay(1); }
  }
  uint32_t lt0 = micros();
  if (s_lastLoopUs) { uint32_t gap = lt0 - s_lastLoopUs; if (gap > s_loopMaxUs) s_loopMaxUs = gap; }
  s_lastLoopUs = lt0; s_loopN++;
  readGnss();
  s_tGnss = max<uint32_t>(s_tGnss, micros() - lt0);
  pullSensors();

  pollUplink();
  if (s_reconfigRadio) { s_reconfigRadio = false; radioOk = beginRadio(); }
  if (s_reconfigGnss) { s_reconfigGnss = false; if (gnssOk) applyGnssModel(); }

  uint32_t frame;
  static uint32_t lastBeaconMs = 0;
  bool due = radioOk && slotDue(frame) && !web::otaInProgress();
  if (due) {
    lastTxFrame = frame;                                   // consume the slot either way
    uint32_t bi = beaconIntervalMs();
    if (bi && millis() - lastBeaconMs < bi) due = false;   // D8: skip this frame
  }
  if (due) {
    uint32_t tt = micros();
    lastBeaconMs = millis();
    tlm.battV = board::pmuStatus().battMv / 1000.0f;
    if (s_listenUntilMs) { s_listenUntilMs = 0; radio_link::standby(); }
    // The ACK goes out ALONE in our slot. Sent back-to-back with telemetry, the base's SX1276 FIFO is
    // overwritten by the telemetry before the base loop reads it (the ACK was never seen, 2026-12-01).
    // Costs one telemetry frame per command.
    bool ackOnly = s_ackPending;
    if (s_ackPending) {
      uint8_t ab[proto::kAckLen]; proto::encodeAck(s_ack, key, ab);
      radio_link::transmit(ab, sizeof ab);
      s_ackPending = false;
      Serial.printf("[uplink] ack seq %u (result %u)\n", s_ack.cmdSeq, s_ack.result);
      if (s_powerOffAfterAck) { delay(50); powerOffNow("base uplink"); }
    }
    if (!ackOnly) {
    tlm.seq++;
    uint8_t buf[proto::kTelemetryLen];
    proto::encodeTelemetry(tlm, key, buf);
    if (radio_link::transmit(buf, sizeof buf)) txCount++; else txFail++;
    // listen through this frame's uplink window (slots 0-3 then uplink at 4*slotMs)
    uint32_t inFrame = (tdmaActive() ? itowAtPps + (micros() - ppsMicros) / 1000 : millis() + (cfg.id * 37) % frameMs()) % frameMs();
    uint32_t until = 4 * slotMs() + (frameMs() - 4 * slotMs());   // = end of frame
    // The base fires ~452 ms into the frame by ITS estimate of our TX end; our real TX end is ~20 ms later
    // (encode + SPI + BUSY), and its command is 45 ms on air. 15 ms of slack closed the window ~3 ms before the
    // command finished, so no uplink was ever received. kUplinkSlackMs covers that plus loop latency; the next
    // telemetry TX stops listening anyway, so a long tail costs nothing.
    s_listenUntilMs = millis() + (until > inFrame ? until - inFrame : 0) + kUplinkSlackMs;
    s_txEndInFrame = inFrame; s_listenMs = s_listenUntilMs - millis(); s_listenOpen++;
    radio_link::startListening();
    s_log.append(flog::fromTelemetry(tlm, nowUnix()));   // TR-10: every transmitted sample
    } else {
      // keep listening for a possible retry in this frame's uplink window
      uint32_t inFrame = netNowMs() % frameMs();
      s_listenUntilMs = millis() + (frameMs() > inFrame ? frameMs() - inFrame : 0) + kUplinkSlackMs;
      radio_link::startListening();
    }
    s_tTx = max<uint32_t>(s_tTx, micros() - tt);
    if (millis() - lastPrintMs > 2000) {
      lastPrintMs = millis();
      Serial.printf("[TX] seq=%u fix=%d sats=%u %.6f,%.6f alt=%.1f p=%.0fPa bat=%.2fV tx=%lu fail=%lu %s wifi=%d\n",
                    tlm.seq, tlm.fix3d, tlm.sats, tlm.latDeg, tlm.lonDeg, tlm.altMslM, tlm.pressurePa, tlm.battV,
                    (unsigned long)txCount, (unsigned long)txFail, tdmaActive() ? "TDMA" : "ALOHA", web::running());
    }
  }

  uint32_t tw = micros();
  if (web::running()) {
    web::loop();
    if (wifiOffAtMs && (int32_t)(millis() - wifiOffAtMs) >= 0 && !web::clientCount() && !web::otaInProgress()) {
      web::stop(); wifiOffAtMs = 0;   // TR-08
    }
  }

  pollPowerButton();
  static bool btnPrev = true;
  bool btn = digitalRead(BUTTON_PIN);
  if (!btn && btnPrev && web::running()) s_credsUntil = millis() + 10000;
  btnPrev = btn;

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(cmdLine, Serial, true); cmdLine = ""; }
    else if (cmdLine.length() < 96) cmdLine += ch;
  }
  ble::setFlightLock(tlm.state == proto::FlightState::Boost || tlm.state == proto::FlightState::Coast ||
                     tlm.state == proto::FlightState::Descent);
  if (!slotSoon(60)) {                         // never let a Bluetooth reply straddle our TX slot
    String bl;
    if (ble::readLine(bl)) handleCommand(bl, ble::stream(), false);
  }
  ble::loop();
  s_tWeb = max<uint32_t>(s_tWeb, micros() - tw);
  uint32_t to = micros();
  drawOled();
  s_tOled = max<uint32_t>(s_tOled, micros() - to);
  delay(1);
}
