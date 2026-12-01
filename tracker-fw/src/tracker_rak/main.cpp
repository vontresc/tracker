// Tracker firmware — WisBlock build (RAK4631 core on RAK19007 base).
//   Slot A: RAK12500 ZOE-M8Q GNSS (UART1 @9600, UBX NAV-PVT 2 Hz, airborne <4g; PPS on WB_IO1)
//   Slot C: RAK1902 LPS22HB baro       Slot D: RAK12033 IIM-42652 IMU       (both I2C)
// Same air protocol, TDMA slots, uplink commands and flight logic as the T-Beam tracker (src/tracker),
// so the existing base station receives it unchanged. Differences: no Wi-Fi / web UI (nRF52 has none) —
// configuration is over the USB serial console; no OLED; no magnetometer (IMU-only attitude);
// flight log in spare internal flash, ~73 min at 2 Hz (same flog::Ring format, export over serial).
#include <Arduino.h>
#include <InternalFileSystem.h>
using namespace Adafruit_LittleFS_Namespace;
#include "attitude.h"
#include "board.h"
#include "flight_sm.h"
#include "flog.h"
#include "flog_export.h"
#include "flog_iflash.h"
#include "kvstore.h"
#include "netkey.h"
#include "proto.h"
#include "radio_link.h"
#include "ubx_port.h"
#include "../tracker/sensors.h"
#include "ble_console.h"

// ---------------- persistent config ----------------
struct TrackerCfg {
  uint16_t id = 0x0001;
  uint8_t  slot = 0;                 // 0..3
  char     name[17] = "rocket";
  float    freqMHz = LORA_FREQ_MHZ;
  uint8_t  profile = 1;              // 0 fast SF7, 1 normal SF9, 2 long SF10
  int8_t   powerDbm = 17;
  uint8_t  rateHz = 2;               // 1 or 2
  uint8_t  dynModel = 8;             // u-blox: 8 = airborne <4g
  float    declDeg = -2.5f;
  uint8_t  noseAxis = 2;             // flight::Axis (+Y = toward the RAK19007 USB end; set to match the sled)
};
static TrackerCfg cfg;
static constexpr const char* kCfgNs = "trkcfg";
static const char* kProfileNames[] = {"fast", "normal", "long"};
static const uint8_t kProfileSf[] = {7, 9, 10};

static void loadCfg() {
  KvStore p; p.begin(kCfgNs, true);
  cfg.id = p.getUShort("id", cfg.id);
  cfg.slot = p.getUChar("slot", cfg.slot) & 3;
  p.getString("name", cfg.name, sizeof cfg.name);
  if (!cfg.name[0]) strcpy(cfg.name, "rocket");
  cfg.freqMHz = p.getFloat("freq", cfg.freqMHz);
  cfg.profile = min<uint8_t>(p.getUChar("prof", cfg.profile), 2);
  cfg.powerDbm = constrain(p.getChar("pwr", cfg.powerDbm), 2, RADIO_MAX_DBM);
  cfg.rateHz = p.getUChar("rate", cfg.rateHz) == 1 ? 1 : 2;
  cfg.dynModel = p.getUChar("dyn", cfg.dynModel);
  cfg.declDeg = p.getFloat("decl", cfg.declDeg);
  cfg.noseAxis = p.getUChar("nose", cfg.noseAxis) % 6;
  p.end();
  if (cfg.profile == 2) cfg.rateHz = 1;   // SF10 doesn't fit a 110 ms slot at 2 Hz
}
static void saveCfg() {
  KvStore p; p.begin(kCfgNs, false);
  p.putUShort("id", cfg.id); p.putUChar("slot", cfg.slot); p.putString("name", cfg.name);
  p.putFloat("freq", cfg.freqMHz); p.putUChar("prof", cfg.profile); p.putChar("pwr", cfg.powerDbm);
  p.putUChar("rate", cfg.rateHz); p.putUChar("dyn", cfg.dynModel); p.putFloat("decl", cfg.declDeg);
  p.putUChar("nose", cfg.noseAxis);
  p.end();
}

// ---------------- TDMA (same frame as the T-Beam tracker) ----------------
static uint32_t frameMs() { return cfg.rateHz == 2 ? 500 : 1000; }
static uint32_t slotMs()  { return cfg.rateHz == 2 ? 110 : 220; }
static constexpr uint32_t kGuardMs = 10;
static constexpr float kLowBattV = 3.3f;

static ubx::Port gnss;
static uint8_t key[proto::kKeyLen];
static bool gnssOk = false, radioOk = false;
static proto::Telemetry tlm;
static uint32_t txCount = 0, txFail = 0, lastTxFrame = UINT32_MAX, lastPrintMs = 0;
static volatile uint32_t ppsMicros = 0;
static uint32_t itowAtPps = 0;
static uint32_t s_unixS = 0, s_unixAtMs = 0;
static uint16_t s_lastCmdSeq = 0; static bool s_haveCmdSeq = false;
static bool s_ackPending = false; static proto::Ack s_ack;
static bool s_powerOffAfterAck = false;
static constexpr uint32_t kUplinkSlackMs = 8;
static uint32_t s_listenUntilMs = 0, s_cmdRx = 0, s_cmdBad = 0;
static bool s_reconfigRadio = false, s_reconfigGnss = false;
static uint32_t nowUnix() { return s_unixS ? s_unixS + (millis() - s_unixAtMs) / 1000 : 0; }

static void onPps() { ppsMicros = micros(); }
static bool tdmaActive() { return tlm.timeValid && ppsMicros && micros() - ppsMicros < 3000000; }

// ---------------- flight log (QSPI flash) ----------------
static flog::IFlashStore s_store;   // RAK4631 has no external flash: use spare internal flash
static flog::Ring s_ring;
static bool s_logOk = false;
static uint32_t s_logLastFlush = 0;

static flog::TlmRec toRec(const proto::Telemetry& t) {
  flog::TlmRec r{};
  r.unixS = nowUnix(); r.uptimeMs = millis(); r.trackerId = t.trackerId; r.pktSeq = t.seq;
  r.lat_e7 = (int32_t)lround(t.latDeg * 1e7); r.lon_e7 = (int32_t)lround(t.lonDeg * 1e7);
  r.altMsl_cm = (int32_t)lround(t.altMslM * 100.0f);
  r.velN_cms = (int16_t)constrain(lround(t.velN * 100.0f), -32768L, 32767L);
  r.velE_cms = (int16_t)constrain(lround(t.velE * 100.0f), -32768L, 32767L);
  r.velD_cms = (int16_t)constrain(lround(t.velD * 100.0f), -32768L, 32767L);
  r.pressurePa = (uint32_t)max(0.0f, t.pressurePa);
  r.temp_c100 = (int16_t)lround(t.tempC * 100.0f);
  r.battMv = (uint16_t)lround(t.battV * 1000.0f);
  r.sats = t.sats;
  r.flags = (t.fix3d ? 1 : 0) | (t.velValid ? 2 : 0) | (t.baroValid ? 4 : 0) | (t.attValid ? 8 : 0) |
            (t.timeValid ? 16 : 0) | (((uint8_t)t.state & 7) << 5);
  return r;
}

static void beginLog() {
  if (!s_store.begin()) { Serial.printf("[log] firmware image ends at 0x%lX, past the log region: log disabled\n", (unsigned long)s_store.imageEnd()); return; }
  const uint32_t slot = 4 + sizeof(flog::TlmRec) + 2;
  uint32_t cap = s_store.capacityBytes() / slot;                // ~8.8k records = ~73 min at 2 Hz
  s_logOk = s_ring.open(&s_store, sizeof(flog::TlmRec), cap);
  Serial.printf("[log] internal flash 0x%lX-0x%lX (fw ends 0x%lX)  %s  %lu/%lu records  session %lu\n",
                (unsigned long)flog::IFlashStore::kBase, (unsigned long)flog::IFlashStore::kEnd, (unsigned long)s_store.imageEnd(),
                s_logOk ? "OK" : "OPEN FAILED", (unsigned long)s_ring.count(), (unsigned long)s_ring.capacity(),
                (unsigned long)s_ring.session());
}

static void dumpLog(flog::Format f, Print& out) {
  if (!s_logOk) { out.println("{\"type\":\"err\",\"msg\":\"log unavailable\"}"); return; }
  s_ring.flush();
  flog::Exporter ex(f, cfg.name);
  char buf[512]; size_t n;
  n = ex.header(buf, sizeof buf); out.write(buf, n);
  uint32_t it = 0; flog::TlmRec r;
  while (s_ring.next(it, &r)) { n = ex.row(r, buf, sizeof buf); out.write(buf, n); }
  n = ex.footer(buf, sizeof buf); out.write(buf, n);
}

// One page of an export, so a slow link (Bluetooth) never stalls the TDMA loop for long. The Exporter is
// kept between calls (KML/GPX track state); from == 0 starts a new export with the header.
static void logChunk(flog::Format f, uint32_t from, uint32_t cnt, Print& out) {
  if (!s_logOk) { out.println("{\"type\":\"err\",\"msg\":\"log unavailable\"}"); return; }
  static flog::Exporter* ex = nullptr;
  static flog::Format exFmt = flog::Format::Csv;
  char buf[512]; size_t n;
  if (from == 0 || !ex || exFmt != f) {
    s_ring.flush();
    delete ex; ex = new flog::Exporter(f, cfg.name); exFmt = f;
    n = ex->header(buf, sizeof buf); out.write(buf, n);
  }
  uint32_t it = from, sent = 0; flog::TlmRec r;
  while (sent < cnt && s_ring.next(it, &r)) { n = ex->row(r, buf, sizeof buf); out.write(buf, n); sent++; }
  bool done = it >= s_ring.count();
  if (done) { n = ex->footer(buf, sizeof buf); out.write(buf, n); }
  out.printf("{\"type\":\"logchunk\",\"next\":%lu,\"total\":%lu,\"done\":%d}\n", (unsigned long)it, (unsigned long)s_ring.count(), done);
}

// ---------------- GNSS ----------------
static bool beginGnss() {
  Serial1.begin(9600);                // never scan baud rates: >100 framing errors latch the M8's UART RX off
  gnss.begin(Serial1);
  char ver[31];
  bool ok = false;
  for (int i = 0; i < 8 && !(ok = gnss.version(ver)); i++) delay(500);   // M8 needs a few s after 3V3_S power-up
  if (!ok) { Serial.println("GNSS: no UBX reply on UART1 @9600"); return false; }
  uint8_t fail = ubx::setupTracker(gnss, cfg.dynModel, cfg.rateHz);
  uint8_t dm = gnss.dynModel();
  Serial.printf("GNSS: ZOE-M8Q '%s'  setup %s (0x%X)  dyn %u  %u Hz\n", ver, fail ? "PARTIAL" : "OK", fail, dm, cfg.rateHz);
  return true;
}

static void readGnss() {
  if (!gnssOk || !gnss.poll()) return;
  const auto& p = gnss.pvt();
  tlm.fix3d     = (p.fixType == 3 || p.fixType == 4) && p.gnssFixOk;
  tlm.timeValid = p.timeValid;
  tlm.itowMs    = p.itowMs;
  tlm.latDeg    = p.latDeg;  tlm.lonDeg = p.lonDeg;  tlm.altMslM = p.altMslM;
  tlm.velN = p.velN; tlm.velE = p.velE; tlm.velD = p.velD;
  tlm.velValid  = tlm.fix3d;
  tlm.sats      = p.numSv;
  tlm.hAccM     = p.hAccM;
  if (tlm.timeValid) itowAtPps = (tlm.itowMs / 1000) * 1000;
  uint32_t u = ubx::unixTime(p);
  if (u) { s_unixS = u; s_unixAtMs = millis(); }
  sensors::setGps(tlm.fix3d, tlm.altMslM, -tlm.velD);
}

static sensors::Snapshot s_snap;
static void pullSensors() {
  s_snap = sensors::get();
  tlm.baroValid = s_snap.baroOk && s_snap.pressurePa > 1000;
  tlm.pressurePa = s_snap.pressurePa; tlm.tempC = s_snap.tempC;
  tlm.attValid = s_snap.imuOk;
  tlm.rollDeg = s_snap.roll; tlm.pitchDeg = s_snap.pitch; tlm.headingDeg = s_snap.heading;
  tlm.state = s_snap.state;
}

// D8 beacon rate: every frame in flight, 0.2 Hz after landing, 1/min below 3.3 V on battery.
static uint32_t beaconIntervalMs() {
  bool onBattery = board::pmuStatus().vbusMv < 4000;
  if (onBattery && tlm.battV > 0.5f && tlm.battV < kLowBattV) return 60000;
  if (tlm.state == proto::FlightState::Landed) return 5000;
  return 0;
}

// ---------------- radio ----------------
static bool beginRadio() {
  radio_link::Settings rs;
  rs.freqMHz = cfg.freqMHz; rs.sf = kProfileSf[cfg.profile]; rs.powerDbm = cfg.powerDbm;
  bool ok = radio_link::begin(rs);
  Serial.printf("Radio: %s  %.1f MHz SF%u BW%.0f +%d dBm  %u Hz  airtime(44B)=%.1f ms  slot %u/%lums\n", ok ? "OK" : "FAIL",
                rs.freqMHz, rs.sf, rs.bwKHz, rs.powerDbm, cfg.rateHz, radio_link::airtimeMs(proto::kTelemetryLen),
                cfg.slot, (unsigned long)slotMs());
  return ok;
}
static uint32_t netNowMs() {
  return tdmaActive() ? itowAtPps + (micros() - ppsMicros) / 1000 : millis() + (cfg.id * 37) % frameMs();   // ALOHA fallback
}
static bool slotDue(uint32_t& frameOut) {
  uint32_t nowMs = netNowMs();
  uint32_t frame = nowMs / frameMs(), inFrame = nowMs % frameMs();
  uint32_t start = cfg.slot * slotMs() + kGuardMs;
  uint32_t air = (uint32_t)radio_link::airtimeMs(proto::kTelemetryLen) + 1;
  uint32_t win = slotMs() > air + kGuardMs + 5 ? slotMs() - air - kGuardMs - 5 : 10;
  frameOut = frame;
  return inFrame >= start && inFrame < start + win && frame != lastTxFrame;
}

// ---------------- uplink ----------------
static void applyCommand(const proto::Command& c) {
  uint8_t res = 0;
  switch (c.cmd) {
    case proto::Cmd::Rearm: sensors::rearm(); tlm.state = proto::FlightState::Pad; Serial.println("[uplink] rearm (remote)"); break;
    case proto::Cmd::PowerOff:
      if (tlm.state == proto::FlightState::Boost || tlm.state == proto::FlightState::Coast || tlm.state == proto::FlightState::Descent) {
        res = 2; Serial.println("[uplink] power off refused: in flight");
      } else { s_powerOffAfterAck = true; Serial.println("[uplink] power off (remote): after the ACK"); }
      break;
    case proto::Cmd::WifiOn: ble::advertise(true); Serial.println("[uplink] config link on (remote): Bluetooth advertising"); break;
    default: res = 1;
  }
  s_ack.trackerId = cfg.id; s_ack.slot = cfg.slot; s_ack.cmdSeq = c.seq; s_ack.result = res;
  s_ackPending = true;
}
static void pollUplink() {
  if (!s_listenUntilMs) return;
  radio_link::RxPacket p;
  if (radio_link::poll(p)) {
    proto::Command c;
    auto r = proto::decodeCommand(p.data, p.len, key, c);
    if (r == proto::DecodeResult::Ok && (c.targetId == cfg.id || c.targetId == 0xFFFF)) {
      s_cmdRx++;
      if (!(s_haveCmdSeq && c.seq == s_lastCmdSeq)) { s_lastCmdSeq = c.seq; s_haveCmdSeq = true; applyCommand(c); }
      else { s_ack.trackerId = cfg.id; s_ack.slot = cfg.slot; s_ack.cmdSeq = c.seq; s_ack.result = 0; s_ackPending = true; }
    } else if (r == proto::DecodeResult::BadTag) s_cmdBad++;
  }
  if ((int32_t)(millis() - s_listenUntilMs) >= 0) { s_listenUntilMs = 0; radio_link::standby(); }
}

// ---------------- power off ----------------
// The RAK19007 has no PMU and no power switch, so "off" is nRF52 System OFF: radio, GPS and sensors powered
// down, ~5 uA from the battery. It wakes only on the RST button, a USB plug-in, or a battery reconnect.
//
// Press-twice power off: RST is wired to the chip's reset line, so a press can't be timed while held. Instead,
// each boot sets a flag in GPREGRET2 (survives a pin reset, cleared by power-on reset) and clears it again
// kPwrArmMs later; the blue LED is lit while armed. A second RST press inside that window boots with the flag
// still set, and the tracker powers straight off. Two presses < ~0.5 s apart are still caught first by the
// bootloader (firmware-update mode), so the usable gap is roughly 0.6-3 s.
static constexpr uint8_t  kPwrArmMagic = 0xA5;
static constexpr uint32_t kPwrArmMs = 3000;
static bool sdEnabled() { uint8_t en = 0; sd_softdevice_is_enabled(&en); return en; }
static void setPwrArm(bool on) {
  if (sdEnabled()) { if (on) sd_power_gpregret_set(1, kPwrArmMagic); else sd_power_gpregret_clr(1, 0xFF); }
  else NRF_POWER->GPREGRET2 = on ? kPwrArmMagic : 0;
}
static TimerHandle_t s_pwrArmTimer = nullptr;
static void pwrArmExpired(TimerHandle_t) { setPwrArm(false); digitalWrite(LED_BLUE, LOW); }

// Called first thing in setup(): before the radio, sensors or SoftDevice exist.
static void checkPressTwicePowerOff() {
  pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  uint32_t why = readResetReason();
  bool pinReset = (why & POWER_RESETREAS_RESETPIN_Msk) || why == 0;   // 0: bootloader already consumed it
  if (NRF_POWER->GPREGRET2 == kPwrArmMagic && pinReset) {
    NRF_POWER->GPREGRET2 = 0;                      // so the wake-up press boots normally
    for (int i = 0; i < 3; i++) { digitalWrite(LED_GREEN, HIGH); delay(120); digitalWrite(LED_GREEN, LOW); delay(120); }
    pinMode(SENSOR_RAIL_EN, OUTPUT); digitalWrite(SENSOR_RAIL_EN, LOW);
    pinMode(RADIO_POWER_EN, OUTPUT); digitalWrite(RADIO_POWER_EN, LOW);
    NRF_POWER->SYSTEMOFF = 1;                      // SoftDevice isn't running yet: direct System OFF
    while (true) {}
  }
  NRF_POWER->GPREGRET2 = kPwrArmMagic;             // armed: a second press now powers off
  digitalWrite(LED_BLUE, HIGH);
  s_pwrArmTimer = xTimerCreate("pwrarm", pdMS_TO_TICKS(kPwrArmMs), pdFALSE, nullptr, pwrArmExpired);
  if (s_pwrArmTimer) xTimerStart(s_pwrArmTimer, 0); else NRF_POWER->GPREGRET2 = 0;
}

static void powerOffNow() {
  Serial.println("[power] off: flushing log, System OFF (press RST or replug to wake)");
  if (s_pwrArmTimer) xTimerStop(s_pwrArmTimer, 0);
  setPwrArm(false);                              // the wake-up press must boot normally
  if (s_logOk) s_ring.flush();
  radio_link::standby();
  ble::advertise(false);
  digitalWrite(SENSOR_RAIL_EN, LOW);            // 3V3_S off: GPS + sensors
  digitalWrite(RADIO_POWER_EN, LOW);
  digitalWrite(LED_GREEN, LOW); digitalWrite(LED_BLUE, LOW);
  Serial.flush(); delay(300);
  sd_power_system_off();                        // SoftDevice-safe System OFF; never returns
  NRF_POWER->SYSTEMOFF = 1;                     // fallback if the SoftDevice isn't enabled
  while (true) {}
}

// ---------------- serial console (JSON replies, same style as the T-Beam tracker) ----------------
static String cmdLine;
static void printCfg(Print& out) {
  char fp[9]; netkey::fingerprint(key, fp);
  char b[400];
  int n = snprintf(b, sizeof b, "{\"type\":\"cfg\",\"board\":\"%s\",\"id\":\"%04X\",\"name\":\"%s\",\"slot\":%u,\"freq\":%.1f,\"profile\":\"%s\",\"power\":%d,"
                "\"rate\":%u,\"dyn\":%u,\"decl\":%.1f,\"nose\":\"%s\",\"key_fp\":\"%s\"}\n",
                BOARD_NAME, cfg.id, cfg.name, cfg.slot, cfg.freqMHz, kProfileNames[cfg.profile], cfg.powerDbm, cfg.rateHz, cfg.dynModel,
                cfg.declDeg, flight::axisName((flight::Axis)cfg.noseAxis), fp);
  out.write(b, n);
}
static void err(Print& out, const char* m) { out.printf("{\"type\":\"err\",\"msg\":\"%s\"}\n", m); }

static void handleSet(const String& kv, Print& out) {
  int sp = kv.indexOf(' '); if (sp < 0) { err(out, "set <key> <value>"); return; }
  String k = kv.substring(0, sp), v = kv.substring(sp + 1); v.trim();
  TrackerCfg n = cfg;
  if (k == "id") { long id = strtol(v.c_str(), nullptr, 16); if (id < 1 || id > 0xFFFF) { err(out, "id 0001-FFFF (hex)"); return; } n.id = id; }
  else if (k == "slot") n.slot = v.toInt() & 3;
  else if (k == "name") v.substring(0, 16).toCharArray(n.name, sizeof n.name);
  else if (k == "freq") { float f = v.toFloat(); if (f < 919.0f || f > 926.0f) { err(out, "freq 919-926 MHz"); return; } n.freqMHz = f; }
  else if (k == "profile") { bool ok = false; for (uint8_t i = 0; i < 3; i++) if (v == kProfileNames[i]) { n.profile = i; ok = true; } if (!ok) { err(out, "profile fast|normal|long"); return; } }
  else if (k == "power") n.powerDbm = constrain(v.toInt(), 2, RADIO_MAX_DBM);
  else if (k == "rate") n.rateHz = v.toInt() == 1 ? 1 : 2;
  else if (k == "dyn") { int m = v.toInt(); if (!(m == 0 || (m >= 2 && m <= 8))) { err(out, "dyn 0,2..8"); return; } n.dynModel = m; }
  else if (k == "decl") { float d = v.toFloat(); if (d < -30 || d > 30) { err(out, "decl -30..30"); return; } n.declDeg = d; }
  else if (k == "nose") { flight::Axis ax; if (!flight::parseAxis(v.c_str(), ax)) { err(out, "nose +X|-X|+Y|-Y|+Z|-Z"); return; } n.noseAxis = (uint8_t)ax; }
  else { err(out, "keys: id slot name freq profile power rate dyn decl nose"); return; }
  if (n.profile == 2 && n.rateHz == 2) { if (k == "rate") { err(out, "long (SF10) only fits at 1 Hz"); return; } n.rateHz = 1; }
  bool radioChanged = n.freqMHz != cfg.freqMHz || n.profile != cfg.profile || n.powerDbm != cfg.powerDbm;
  bool gnssChanged = n.dynModel != cfg.dynModel || n.rateHz != cfg.rateHz;
  if (n.declDeg != cfg.declDeg) sensors::setDeclination(n.declDeg);
  if (n.noseAxis != cfg.noseAxis) sensors::setNoseAxis(n.noseAxis);
  cfg = n; saveCfg();
  tlm.trackerId = cfg.id; tlm.slot = cfg.slot;
  s_reconfigRadio |= radioChanged; s_reconfigGnss |= gnssChanged;
  printCfg(out);
}

static void handleCommand(String c, Print& out, bool fromUsb) {
  c.trim(); if (!c.length()) return;
  int sp = c.indexOf(' '); String cmd = sp < 0 ? c : c.substring(0, sp), arg = sp < 0 ? "" : c.substring(sp + 1);
  arg.trim();
  if (cmd == "cfg") printCfg(out);
  else if (cmd == "set") handleSet(arg, out);
  else if (cmd == "key") {
    if (arg == "reset") netkey::resetToBuildDefault(key);
    else if (arg.length() && !netkey::set(arg.c_str(), key)) { err(out, "key: 32 hex chars | reset"); return; }
    char fp[9]; netkey::fingerprint(key, fp); out.printf("{\"type\":\"ok\",\"key_fp\":\"%s\"}\n", fp);
  } else if (cmd == "rearm") { sensors::rearm(); tlm.state = proto::FlightState::Pad; out.println("{\"type\":\"ok\",\"state\":\"PAD\"}"); }
  else if (cmd == "status" || cmd == "imu") {
    // The nRF52 core's printf uses a 256-byte buffer: build the line in parts.
    const auto im = sensors::get();
    char b[600]; int n = 0;
    n += snprintf(b + n, sizeof b - n, "{\"type\":\"status\",\"up\":%lu,\"bat\":%.2f,\"usb\":%d,\"fix\":%d,\"sats\":%u,\"hacc\":%.1f,"
                  "\"lat\":%.6f,\"lon\":%.6f,\"alt\":%.1f,\"pvt_n\":%lu,\"tdma\":%d,\"tx\":%lu,\"txfail\":%lu,",
                  (unsigned long)(millis() / 1000), tlm.battV, board::pmuStatus().vbusMv > 0, tlm.fix3d, tlm.sats, tlm.hAccM,
                  tlm.latDeg, tlm.lonDeg, tlm.altMslM, (unsigned long)gnss.pvtCount(), tdmaActive(), (unsigned long)txCount, (unsigned long)txFail);
    n += snprintf(b + n, sizeof b - n, "\"state\":\"%s\",\"rel\":%.2f,\"vz\":%.2f,\"max\":%.1f,\"p\":%.0f,\"t\":%.1f,\"g\":%.2f,"
                  "\"roll\":%.1f,\"pitch\":%.1f,\"tilt\":%.1f,\"zeroed\":%d,\"imu_hz\":%.0f,\"baro_hz\":%.0f,",
                  flight::stateName(im.state), im.relAlt, im.vz, im.maxAlt, im.pressurePa, im.tempC, im.accelG,
                  im.roll, im.pitch, im.tilt, im.gyroZeroed, im.imuHz, im.baroHz);
    n += snprintf(b + n, sizeof b - n, "\"cmd_rx\":%lu,\"cmd_bad\":%lu,\"log_n\":%lu,\"gnss_ck_err\":%lu}\n",
                  (unsigned long)s_cmdRx, (unsigned long)s_cmdBad, (unsigned long)(s_logOk ? s_ring.count() : 0),
                  (unsigned long)gnss.parser().badChecksums());
    out.write(b, n);
  } else if (cmd == "log") {
    if (arg == "clear") { if (s_logOk) s_ring.clear(); }
    else if (arg == "csv") { dumpLog(flog::Format::Csv, out); return; }
    else if (arg == "kml") { dumpLog(flog::Format::Kml, out); return; }
    else if (arg == "gpx") { dumpLog(flog::Format::Gpx, out); return; }
    out.printf("{\"type\":\"log\",\"ok\":%d,\"count\":%lu,\"capacity\":%lu,\"session\":%lu}\n", s_logOk,
                  (unsigned long)(s_logOk ? s_ring.count() : 0), (unsigned long)(s_logOk ? s_ring.capacity() : 0),
                  (unsigned long)(s_logOk ? s_ring.session() : 0));
  } else if (cmd == "logx") {           // chunked export for the Bluetooth page: logx <csv|kml|gpx> <from> <count>
    char f[4] = ""; unsigned long from = 0, cnt = 0;
    if (sscanf(arg.c_str(), "%3s %lu %lu", f, &from, &cnt) != 3 || cnt == 0 || cnt > 200) { err(out, "logx <csv|kml|gpx> <from> <1-200>"); return; }
    flog::Format fmt = !strcmp(f, "kml") ? flog::Format::Kml : !strcmp(f, "gpx") ? flog::Format::Gpx : flog::Format::Csv;
    logChunk(fmt, from, cnt, out);
  } else if (cmd == "ble") {
    if (arg == "on") ble::advertise(true);
    else if (arg == "off" && fromUsb) ble::advertise(false);
    else if (arg == "forget" && fromUsb) ble::forget();
    else if (arg == "pin" && fromUsb) { out.printf("{\"type\":\"ble\",\"pin\":\"%s\"}\n", ble::pin()); return; }
    out.printf("{\"type\":\"ble\",\"adv\":%d,\"connected\":%d,\"name\":\"%s\"}\n", ble::advertising(), ble::connected(), ble::name());
  } else if (cmd == "fsls") {           // debug: list InternalFS (settings, key, bonds)
    static void (*walk)(const char*, Print&, int) = nullptr;
    walk = [](const char* dir, Print& o, int depth) {
      File d = InternalFS.open(dir, FILE_O_READ);
      if (!d) { o.printf("  (cannot open %s)\n", dir); return; }
      for (File e = d.openNextFile(); e; e = d.openNextFile()) {
        char p[64]; snprintf(p, sizeof p, "%s%s%s", dir, strcmp(dir, "/") ? "/" : "", e.name());
        o.printf("  %s%s  %lu B\n", p, e.isDirectory() ? "/" : "", (unsigned long)e.size());
        bool isDir = e.isDirectory(); e.close();
        if (isDir && depth < 3) walk(p, o, depth + 1);
      }
      d.close();
    };
    out.println("InternalFS:"); walk("/", out, 0);
  } else if (cmd == "poweroff") { powerOffNow();
  } else if (cmd == "reboot") { Serial.flush(); delay(300); NVIC_SystemReset(); }
  else err(out, "cmds: cfg | set <k> <v> | status | rearm | key <hex>|reset | log [clear|csv|kml|gpx] | logx | ble [on|off|pin|forget] | poweroff | reboot");
}

// ---------------- main ----------------
void setup() {
  checkPressTwicePowerOff();                     // second RST press within 3 s of boot -> straight back off
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);         // don't wait for USB in flight
  board::beginPower();
  loadCfg();
  Serial.printf("\n### Tracker fw (WisBlock %s)  id=%04X slot=%u ###\n", BOARD_NAME, cfg.id, cfg.slot);
  board::printPowerRails(Serial);
  board::i2cScan(board::sensorBus(), "sensors", Serial);

  sensors::setNoseAxis(cfg.noseAxis);
  sensors::begin(cfg.declDeg);

  pinMode(GPS_PPS, INPUT);
  attachInterrupt(digitalPinToInterrupt(GPS_PPS), onPps, RISING);
  gnssOk = beginGnss();

  netkey::load(key);
  char fp[9]; netkey::fingerprint(key, fp);
  Serial.printf("Network key fingerprint: %s\n", fp);
  radioOk = beginRadio();

  tlm.trackerId = cfg.id; tlm.slot = cfg.slot; tlm.state = proto::FlightState::Pad;
  beginLog();
  ble::begin(cfg.name, cfg.id);
  Serial.println("console: cfg | set <k> <v> | status | rearm | key | log [clear|csv|kml|gpx] | ble [on|off|pin|forget] | poweroff | reboot");
}

void loop() {
  pollUplink();
  readGnss();
  pullSensors();
  ble::setFlightLock(tlm.state == proto::FlightState::Boost || tlm.state == proto::FlightState::Coast ||
                     tlm.state == proto::FlightState::Descent);
  pollUplink();
  if (s_reconfigRadio) { s_reconfigRadio = false; radioOk = beginRadio(); }
  if (s_reconfigGnss) { s_reconfigGnss = false; if (gnssOk) ubx::setupTracker(gnss, cfg.dynModel, cfg.rateHz); }

  uint32_t frame;
  static uint32_t lastBeaconMs = 0;
  bool due = radioOk && slotDue(frame);
  if (due) {
    lastTxFrame = frame;
    uint32_t bi = beaconIntervalMs();
    if (bi && millis() - lastBeaconMs < bi) due = false;
  }
  if (due) {
    lastBeaconMs = millis();
    tlm.battV = board::batteryVolts();
    if (s_listenUntilMs) { s_listenUntilMs = 0; radio_link::standby(); }
    bool ackOnly = s_ackPending;                    // ACK alone in the slot: see src/tracker/main.cpp
    if (s_ackPending) {
      uint8_t ab[proto::kAckLen]; proto::encodeAck(s_ack, key, ab);
      radio_link::transmit(ab, sizeof ab);
      s_ackPending = false;
      Serial.printf("[uplink] ack seq %u (result %u)\n", s_ack.cmdSeq, s_ack.result);
      if (s_powerOffAfterAck) { delay(50); powerOffNow(); }
    }
    if (!ackOnly) {
    tlm.seq++;
    uint8_t buf[proto::kTelemetryLen];
    proto::encodeTelemetry(tlm, key, buf);
    bool armed = NRF_POWER->GPREGRET2 == kPwrArmMagic;   // keep the "press again to power off" LED steady
    digitalWrite(LED_BLUE, HIGH);
    if (radio_link::transmit(buf, sizeof buf)) txCount++; else txFail++;
    if (!armed) digitalWrite(LED_BLUE, LOW);
    // Listen through the rest of this frame for the base's uplink window.
    uint32_t inFrame = netNowMs() % frameMs();
    s_listenUntilMs = millis() + (frameMs() > inFrame ? frameMs() - inFrame : 0) + kUplinkSlackMs;   // see src/tracker/main.cpp
    radio_link::startListening();
    if (s_logOk) {
      s_ring.append(&(const flog::TlmRec&)toRec(tlm));
      if (millis() - s_logLastFlush > 5000) { s_logLastFlush = millis(); s_ring.flush(); }
    }
    if (millis() - lastPrintMs > 2000) {
      lastPrintMs = millis();
      Serial.printf("[TX] seq=%u fix=%d sats=%u %.6f,%.6f alt=%.1f p=%.0fPa %s bat=%.2fV tx=%lu fail=%lu %s\n",
                    tlm.seq, tlm.fix3d, tlm.sats, tlm.latDeg, tlm.lonDeg, tlm.altMslM, tlm.pressurePa,
                    flight::stateName(tlm.state), tlm.battV, (unsigned long)txCount, (unsigned long)txFail,
                    tdmaActive() ? "TDMA" : "ALOHA");
    }
    } else {                                        // ACK-only frame: keep listening for a retry
      uint32_t inFrame = netNowMs() % frameMs();
      s_listenUntilMs = millis() + (frameMs() > inFrame ? frameMs() - inFrame : 0) + kUplinkSlackMs;
      radio_link::startListening();
    }
  }

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(cmdLine, Serial, true); cmdLine = ""; }
    else if (cmdLine.length() < 96) cmdLine += ch;
  }
  {
    static String bleLine;
    String line;
    while (ble::readLine(bleLine, line)) handleCommand(line, ble::stream(), false);
    ble::loop();
  }
  digitalWrite(LED_GREEN, tlm.fix3d ? HIGH : ((millis() / 250) & 1));   // solid = 3D fix, blink = searching
  delay(1);
}
