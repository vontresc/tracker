#include <WiFi.h>
// Base station firmware (Phase 3) — T-Beam v1.1.
// Phase 3: WPA2 AP + optional hotspot STA, web UI (map/radar/telemetry), WebSocket /ws, OTA /update.
// RX + auth + decode (Phase 1) and navigation display:
//   OLED pages: NAV (az/el/range to selected tracker), LIST (all trackers), STATUS (base).
//   Button IO38: short press = next tracker, long press (>0.8 s) = next page.
//   Base position: live GPS, or fixed/manual position (BS-02); units imperial/metric (BS-14).
//   Settings persist in NVS. Serial commands: type "help".
#include <Arduino.h>
#include <stdarg.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <U8g2lib.h>
#include "board.h"
#include "flog_app.h"
#include "flog_export.h"
#include "geo.h"
#include "nav.h"
#include "netkey.h"
#include "proto.h"
#include "radio_link.h"
#include "webcommon.h"
#include "web_base.h"
#include <ArduinoJson.h>

static constexpr int      kMaxTrackers   = 4;
static constexpr uint32_t kStaleMs       = 10000;   // BS-11: signal-lost threshold
static constexpr uint32_t kLongPressMs   = 800;

struct TrackerEntry {
  bool used = false;
  proto::Telemetry last;
  proto::ReplayGuard guard;
  uint32_t rxCount = 0, lost = 0, lastRxMs = 0;
  float rssi = 0, snr = 0;
  float rssiMin = 0, rssiMax = -200, snrMin = 99; uint32_t lastGapMs = 0, maxGapMs = 0;
  uint32_t lastPktMs = 0;         // arrival time of the last telemetry (for uplink timing)
  bool restored = false;          // last position came from NVS after a reboot (BS-08)
  uint32_t restoredUnix = 0;
  uint32_t lkpSavedMs = 0;
};

enum class Page : uint8_t { Nav = 0, List = 1, Status = 2, Wifi = 3, Count = 4 };

static TrackerEntry trackers[kMaxTrackers];
static uint32_t cntBadTag = 0, cntReplay = 0, cntOther = 0, cntFull = 0;
static uint8_t key[proto::kKeyLen];
static char s_keyFp[9] = "";
static TinyGPSPlus gps;
// $GPGSV sky view: TinyGPSCustom fields for msg number + 4 satellites per sentence
struct SvInfo { int prn, el, az, snr; };
static SvInfo s_sv[24]; static int s_svN = 0;
static TinyGPSCustom gsvTotal(gps, "GPGSV", 1), gsvMsg(gps, "GPGSV", 2);
// $GPGST: receiver's 1-sigma lat/lon error (m) -> the GPS card's "±" accuracy. The NEO-6M sends it only after
// CFG-MSG enables it (gpsEnableGst at boot); without it the card falls back to an HDOP estimate.
static TinyGPSCustom gstLat(gps, "GPGST", 6), gstLon(gps, "GPGST", 7);
static float gstHacc() {
  if (!gstLat.isValid() || gstLat.age() > 5000 || !*gstLat.value() || !*gstLon.value()) return -1;
  float a = atof(gstLat.value()), b = atof(gstLon.value());
  return sqrtf(a * a + b * b);
}
// UBX CFG-MSG: NMEA GST (F0 07) once per fix on UART1 (rates for I2C, UART1, UART2, USB, SPI, reserved).
static void gpsEnableGst() {
  const uint8_t f[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x07, 0x59};
  Serial1.write(f, sizeof f);
}
static TinyGPSCustom gsvPrn[4] = {TinyGPSCustom(gps, "GPGSV", 4), TinyGPSCustom(gps, "GPGSV", 8), TinyGPSCustom(gps, "GPGSV", 12), TinyGPSCustom(gps, "GPGSV", 16)};
static TinyGPSCustom gsvEl[4]  = {TinyGPSCustom(gps, "GPGSV", 5), TinyGPSCustom(gps, "GPGSV", 9), TinyGPSCustom(gps, "GPGSV", 13), TinyGPSCustom(gps, "GPGSV", 17)};
static TinyGPSCustom gsvAz[4]  = {TinyGPSCustom(gps, "GPGSV", 6), TinyGPSCustom(gps, "GPGSV", 10), TinyGPSCustom(gps, "GPGSV", 14), TinyGPSCustom(gps, "GPGSV", 18)};
static TinyGPSCustom gsvSnr[4] = {TinyGPSCustom(gps, "GPGSV", 7), TinyGPSCustom(gps, "GPGSV", 11), TinyGPSCustom(gps, "GPGSV", 15), TinyGPSCustom(gps, "GPGSV", 19)};
static SvInfo s_svBuild[24]; static int s_svBuildN = 0;
static void pollGsv() {
  if (!gsvMsg.isUpdated()) return;
  int msg = atoi(gsvMsg.value()), total = atoi(gsvTotal.value());
  if (msg == 1) s_svBuildN = 0;
  for (int i = 0; i < 4 && s_svBuildN < 24; i++) {
    if (!gsvPrn[i].isUpdated() && msg != 1) continue;
    int prn = atoi(gsvPrn[i].value());
    if (prn <= 0) continue;
    s_svBuild[s_svBuildN++] = {prn, atoi(gsvEl[i].value()), atoi(gsvAz[i].value()), atoi(gsvSnr[i].value())};
  }
  if (msg == total) { memcpy(s_sv, s_svBuild, sizeof(SvInfo) * s_svBuildN); s_svN = s_svBuildN; }
}
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
static Preferences prefs;
static nav::BasePosition basePos;
static nav::Units units = nav::Units::Imperial;
static bool oledOk = false;
static int selected = 0;
static Page page = Page::Nav;
static uint32_t lastOledMs = 0, lastStatsMs = 0;
static String cmdLine;
static uint32_t s_nmeaUntil = 0;   // raw NMEA passthrough to serial until this time

// ---------------- persistence ----------------
static void loadSettings() {
  prefs.begin("base", true);
  units = (nav::Units)prefs.getUChar("units", (uint8_t)nav::Units::Imperial);
  basePos.setMode((nav::PosMode)prefs.getUChar("posmode", (uint8_t)nav::PosMode::Auto));
  if (prefs.getBool("fixset", false))
    basePos.setFixed(prefs.getDouble("flat", 0), prefs.getDouble("flon", 0), prefs.getDouble("falt", 0));
  prefs.end();
}

static void saveSettings() {
  prefs.begin("base", false);
  prefs.putUChar("units", (uint8_t)units);
  prefs.putUChar("posmode", (uint8_t)basePos.mode());
  prefs.putBool("fixset", basePos.hasFixed());
  if (basePos.hasFixed()) {
    auto f = basePos.fixed();
    prefs.putDouble("flat", f.latDeg); prefs.putDouble("flon", f.lonDeg); prefs.putDouble("falt", f.altM);
  }
  prefs.end();
}

// ---------------- tracker table ----------------
// ---------------- Phase 4: log, last-known persistence (BS-08), alerts (BS-11) ----------------
static flog::AppLog s_log;
static constexpr float kLowBattV = 3.5f;
enum AlertBits : uint8_t { AL_LOST = 1, AL_LANDED = 2, AL_LOWBAT = 4 };
static uint8_t s_alerts[kMaxTrackers] = {0};      // currently-active alert bits per table slot
static uint32_t s_lkpSavedMs = 0;

static uint32_t baseUnix() {
  if (!gps.date.isValid() || !gps.time.isValid() || gps.date.year() < 2024) return 0;
  uint32_t t = flog::civilToUnix(gps.date.year(), gps.date.month(), gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
  return t ? t + gps.time.age() / 1000 : 0;
}

// Last-known position per tracker in NVS ("lkp"): key = id hex, value = packed Telemetry (proto bytes, no tag)
static void saveLkp(const proto::Telemetry& t) {
  Preferences p; p.begin("lkp", false);
  char k[6]; snprintf(k, sizeof k, "%04X", t.trackerId);
  p.putBytes(k, &t, sizeof t);
  p.putULong((String(k) + "u").c_str(), baseUnix());
  p.end();
}

static void loadLkp();   // defined after findOrAdd

static TrackerEntry* findOrAdd(uint16_t id) {
  for (auto& t : trackers) if (t.used && t.last.trackerId == id) return &t;
  for (auto& t : trackers) if (!t.used) { t = TrackerEntry(); t.used = true; t.last.trackerId = id; return &t; }
  return nullptr;
}

static void loadLkp() {
  Preferences p; p.begin("lkp", true);
  int n = 0;
  // NVS has no key iteration in Preferences; we store an index of IDs.
  String idx = p.getString("idx", "");
  p.end();
  int start = 0;
  while (start < (int)idx.length()) {
    int comma = idx.indexOf(',', start); if (comma < 0) comma = idx.length();
    String k = idx.substring(start, comma); start = comma + 1;
    if (k.length() != 4) continue;
    proto::Telemetry t;
    Preferences q; q.begin("lkp", true);
    size_t got = q.getBytes(k.c_str(), &t, sizeof t);
    uint32_t at = q.getULong((k + "u").c_str(), 0);
    q.end();
    if (got != sizeof t) continue;
    TrackerEntry* e = findOrAdd(t.trackerId);
    if (!e) break;
    e->last = t; e->lastRxMs = millis() - 3600000UL;   // shows as LOST until a fresh packet arrives
    e->restored = true; e->restoredUnix = at;
    n++;
  }
  Serial.printf("[lkp] restored %d last-known position(s)\n", n);
}

static void indexLkp(uint16_t id) {
  Preferences p; p.begin("lkp", false);
  String idx = p.getString("idx", "");
  char k[6]; snprintf(k, sizeof k, "%04X", id);
  if (idx.indexOf(k) < 0) { if (idx.length()) idx += ","; idx += k; p.putString("idx", idx); }
  p.end();
}

static int usedCount() { int n = 0; for (auto& t : trackers) n += t.used; return n; }

static TrackerEntry* selectedEntry() {
  int n = 0;
  for (auto& t : trackers) if (t.used) { if (n == selected) return &t; n++; }
  return nullptr;
}

static bool lookTo(const TrackerEntry& e, uint32_t now, geo::Look& out, nav::PosSource& src) {
  geo::Lla b;
  src = basePos.resolve(now, b);
  if (src == nav::PosSource::None || !e.last.fix3d) return false;
  out = geo::look(b, {e.last.latDeg, e.last.lonDeg, e.last.altMslM});
  return true;
}

// ---------------- serial output ----------------
// Every JSON message goes to serial and to WebSocket clients.
static char s_out[640];
static size_t s_outLen = 0;
static void outf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(s_out + s_outLen, sizeof(s_out) - s_outLen, fmt, ap);
  va_end(ap);
  if (n > 0) s_outLen = min(sizeof(s_out) - 1, s_outLen + (size_t)n);
}
static void outEnd() {
  if (s_outLen < sizeof(s_out) - 1) s_out[s_outLen++] = '\n';
  Serial.write((const uint8_t*)s_out, s_outLen);
  web::broadcast(s_out, s_outLen - 1);
  s_outLen = 0;
}

static void emitJson(const TrackerEntry& e) {
  const auto& t = e.last;
  outf("{\"type\":\"tlm\",\"id\":\"%04X\",\"seq\":%u,\"state\":%u,\"fix\":%d,\"sats\":%u,"
                "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f,\"vn\":%.1f,\"ve\":%.1f,\"vd\":%.1f,"
                "\"gs\":%.1f,\"crs\":%.0f,\"hacc\":%.0f,\"p\":%.0f,\"t\":%.0f,\"bat\":%.2f,"
                "\"rssi\":%.1f,\"snr\":%.1f,\"rx\":%lu,\"lost\":%lu,\"age_ms\":%lu,\"restored\":%s,"
                "\"att\":%d,\"roll\":%.1f,\"pitch\":%.1f,\"hdg\":%.1f,\"baro\":%d",
                t.trackerId, t.seq, (unsigned)t.state, t.fix3d, t.sats, t.latDeg, t.lonDeg, t.altMslM, t.velN,
                t.velE, t.velD, proto::derivedGroundSpeed(t), proto::derivedCourseDeg(t), t.hAccM, t.pressurePa,
                t.tempC, t.battV, e.rssi, e.snr, (unsigned long)e.rxCount, (unsigned long)e.lost,
                (unsigned long)(millis() - e.lastRxMs), e.restored ? "true" : "false",
                t.attValid, t.rollDeg, t.pitchDeg, t.headingDeg, t.baroValid);
  geo::Look lk; nav::PosSource src;
  if (lookTo(e, millis(), lk, src))
    outf(",\"az\":%.1f,\"el\":%.1f,\"rng\":%.0f,\"gnd\":%.0f,\"bsrc\":\"%s\"", lk.azimuthDeg,
         lk.elevationDeg, lk.slantM, lk.groundM, nav::toString(src));
  outf("}");
  outEnd();
}

static void emitStats() {
  geo::Lla b; auto src = basePos.resolve(millis(), b);
  bool have = src != nav::PosSource::None;
  outf("{\"type\":\"stats\",\"bad_tag\":%lu,\"replay\":%lu,\"other\":%lu,\"full\":%lu,"
                "\"bsrc\":\"%s\",\"bmode\":\"%s\",\"base_lat\":%.7f,\"base_lon\":%.7f,\"base_alt\":%.1f,"
                "\"base_sats\":%lu,\"units\":\"%s\",\"bat\":%.2f,\"key_fp\":\"%s\",\"log_n\":%lu,\"log_cap\":%lu,\"unix\":%lu}",
                (unsigned long)cntBadTag, (unsigned long)cntReplay, (unsigned long)cntOther, (unsigned long)cntFull,
                nav::toString(src), nav::toString(basePos.mode()), have ? b.latDeg : 0.0, have ? b.lonDeg : 0.0,
                have ? b.altM : 0.0, (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
                nav::toString(units), board::pmuStatus().battMv / 1000.0f, s_keyFp,
                (unsigned long)s_log.ring().count(), (unsigned long)s_log.ring().capacity(), (unsigned long)baseUnix());
  outEnd();
}

static void emitAlert(const TrackerEntry& e, const char* kind, bool active, const char* detail) {
  outf("{\"type\":\"alert\",\"id\":\"%04X\",\"kind\":\"%s\",\"active\":%s,\"detail\":\"%s\",\"unix\":%lu}",
       e.last.trackerId, kind, active ? "true" : "false", detail, (unsigned long)baseUnix());
  outEnd();
}

static void checkAlerts() {
  uint32_t now = millis();
  for (int i = 0; i < kMaxTrackers; i++) {
    TrackerEntry& e = trackers[i];
    if (!e.used) continue;
    uint8_t cur = 0;
    if (now - e.lastRxMs > kStaleMs) cur |= AL_LOST;
    if (e.last.state == proto::FlightState::Landed) cur |= AL_LANDED;
    if (e.last.battV > 0.5f && e.last.battV < kLowBattV) cur |= AL_LOWBAT;
    uint8_t changed = cur ^ s_alerts[i];
    char d[48];
    if (changed & AL_LOST) { snprintf(d, sizeof d, "no packets for %lus", (unsigned long)((now - e.lastRxMs) / 1000)); emitAlert(e, "lost", cur & AL_LOST, d); }
    if (changed & AL_LANDED) emitAlert(e, "landed", cur & AL_LANDED, "");
    if (changed & AL_LOWBAT) { snprintf(d, sizeof d, "%.2f V", e.last.battV); emitAlert(e, "lowbat", cur & AL_LOWBAT, d); }
    s_alerts[i] = cur;
  }
}

// ---------------- uplink (Phase 6 / BS-10) ----------------
// One pending command at a time. Sent in the frame's uplink window: the tracker transmits in its slot at
// slot*110+10 ms (2 Hz frame), so the base fires ~ (440+15) - (slot*110+10) ms after that tracker's packet
// arrives. Retries every frame until the tracker's ACK arrives (max 8 tries).
struct PendingCmd { bool active = false; proto::Command c; uint8_t tries = 0; uint32_t fireAtMs = 0; uint32_t startedMs = 0; uint32_t rxMs = 0; };
static PendingCmd s_cmd;
static uint16_t s_cmdSeq = (uint16_t)esp_random();
static constexpr uint8_t kMaxTries = 8;

static void emitCmdStatus(const char* status, uint16_t id) {
  outf("{\"type\":\"cmd\",\"id\":\"%04X\",\"cmd\":\"%s\",\"seq\":%u,\"status\":\"%s\",\"tries\":%u}",
       id, proto::toString(s_cmd.c.cmd), s_cmd.c.seq, status, s_cmd.tries);
  outEnd();
}

static bool queueCommand(uint16_t target, proto::Cmd cmd, uint32_t arg) {
  if (s_cmd.active) return false;
  s_cmd = PendingCmd();
  s_cmd.active = true; s_cmd.c.targetId = target; s_cmd.c.cmd = cmd; s_cmd.c.arg = arg; s_cmd.c.seq = ++s_cmdSeq;
  s_cmd.startedMs = millis();
  emitCmdStatus("queued", target);
  return true;
}

// Called whenever telemetry from the command's target arrives: schedule the TX into this frame's uplink window.
static void scheduleUplink(const proto::Telemetry& t, uint32_t rxMs) {
  if (!s_cmd.active || (s_cmd.c.targetId != t.trackerId && s_cmd.c.targetId != 0xFFFF) || s_cmd.fireAtMs) return;
  // The tracker's packet really ends ~20 ms later in its frame than slot start + airtime (encode, SPI, BUSY):
  // measured tx_end_in_frame = 101 ms for slot 0 vs 82 ms assumed. Without this the command ran ~17 ms past
  // the end of the frame, into slot 0's next transmission, and slot-0 trackers never heard it (2026-12-01).
  constexpr uint32_t kTrackerTxLatencyMs = 20;
  uint32_t trackerTx = t.slot * 110 + 10 + kTrackerTxLatencyMs;
  uint32_t airtime = (uint32_t)radio_link::airtimeMs(proto::kTelemetryLen);
  uint32_t uplinkAt = 440 + 12;                         // inside the 60 ms uplink window
  uint32_t delay = uplinkAt > trackerTx + airtime ? uplinkAt - (trackerTx + airtime) : 5;
  s_cmd.fireAtMs = rxMs + delay; s_cmd.rxMs = rxMs;
}

static void serviceUplink() {
  if (!s_cmd.active) return;
  if (millis() - s_cmd.startedMs > 20000) { emitCmdStatus("timeout", s_cmd.c.targetId); s_cmd.active = false; return; }
  if (!s_cmd.fireAtMs || (int32_t)(millis() - s_cmd.fireAtMs) < 0) return;
  uint8_t b[proto::kCmdLen]; proto::encodeCommand(s_cmd.c, key, b);
  uint32_t late = millis() - s_cmd.fireAtMs, off = millis() - s_cmd.rxMs, t0 = millis();
  bool ok = radio_link::transmit(b, sizeof b);          // returns to RX
  uint32_t dur = millis() - t0;
  s_cmd.tries++; s_cmd.fireAtMs = 0;
  outf("{\"type\":\"cmddbg\",\"after_rx_ms\":%lu,\"late_ms\":%lu,\"tx_ms\":%lu,\"ok\":%d,\"err\":%d}",
       (unsigned long)off, (unsigned long)late, (unsigned long)dur, ok, radio_link::lastError()); outEnd();
  emitCmdStatus("sent", s_cmd.c.targetId);
  if (s_cmd.tries >= kMaxTries) { emitCmdStatus("no_ack", s_cmd.c.targetId); s_cmd.active = false; }
}

static bool handleAck(const radio_link::RxPacket& p) {
  proto::Ack a;
  if (proto::decodeAck(p.data, p.len, key, a) != proto::DecodeResult::Ok) return false;
  if (s_cmd.active && a.cmdSeq == s_cmd.c.seq) { emitCmdStatus(a.result == 0 ? "acked" : a.result == 2 ? "refused_flight" : "failed", a.trackerId); s_cmd.active = false; }
  return true;
}

// ---------------- OLED ----------------
static void drawHeader(const char* title) {
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 9, title);
  geo::Lla b; auto src = basePos.resolve(millis(), b);
  const char* s = src == nav::PosSource::GpsLive ? "GPS" : src == nav::PosSource::Fixed ? "FIX"
                : src == nav::PosSource::GpsStale ? "gps?" : "NOPOS";
  oled.drawStr(128 - oled.getStrWidth(s), 9, s);
  oled.drawHLine(0, 11, 128);
}

static void drawNav() {
  char l[32], d[20];
  TrackerEntry* e = selectedEntry();
  if (!e) { drawHeader("NAV"); oled.drawStr(0, 36, "waiting for tracker"); return; }
  snprintf(l, sizeof l, "NAV %04X %d/%d", e->last.trackerId, selected + 1, usedCount());
  drawHeader(l);
  uint32_t now = millis(), age = now - e->lastRxMs;
  geo::Look lk; nav::PosSource src;
  if (lookTo(*e, now, lk, src)) {
    oled.setFont(u8g2_font_logisoso16_tf);
    snprintf(l, sizeof l, "%03.0f", lk.azimuthDeg); oled.drawStr(0, 32, l);
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(40, 22, geo::compassPoint(lk.azimuthDeg));
    oled.drawStr(40, 32, "AZ");
    oled.setFont(u8g2_font_logisoso16_tf);
    snprintf(l, sizeof l, "%+03.0f", lk.elevationDeg); oled.drawStr(70, 32, l);
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(112, 32, "EL");
    nav::fmtDistance(lk.slantM, units, d, sizeof d); snprintf(l, sizeof l, "Rng %s", d); oled.drawStr(0, 44, l);
    nav::fmtDistance(lk.groundM, units, d, sizeof d); snprintf(l, sizeof l, "Gnd %s", d); oled.drawStr(0, 54, l);
    nav::fmtHeight(lk.enu.u, units, d, sizeof d); oled.drawStr(128 - oled.getStrWidth(d), 54, d);
  } else {
    geo::Lla b;
    oled.drawStr(0, 26, e->last.fix3d ? "tracker fix OK" : "tracker: NO FIX");
    if (basePos.resolve(now, b) == nav::PosSource::None) oled.drawStr(0, 38, "base: no position");
    snprintf(l, sizeof l, "trk sats %u", e->last.sats); oled.drawStr(0, 50, l);
  }
  if (age > kStaleMs) snprintf(l, sizeof l, "LOST %lus  %.0fdBm", (unsigned long)(age / 1000), e->rssi);
  else {
    static const char* kSt[] = {"PAD", "BOOST", "COAST", "DESC", "LANDED", "?", "?", "?"};
    snprintf(l, sizeof l, "%s %.1fs %.0fdBm", kSt[(int)e->last.state & 7], age / 1000.0f, e->rssi);
  }
  oled.drawStr(0, 64, l);
}

static void drawList() {
  char l[32], d[20];
  drawHeader("TRACKERS");
  int n = 0, row = 0; uint32_t now = millis();
  for (auto& e : trackers) {
    if (!e.used) continue;
    geo::Look lk; nav::PosSource src;
    bool ok = lookTo(e, now, lk, src);
    if (ok) nav::fmtDistance(lk.slantM, units, d, sizeof d); else strcpy(d, e.last.fix3d ? "--" : "nofix");
    uint32_t age = (now - e.lastRxMs) / 1000;
    snprintf(l, sizeof l, "%c%04X %3.0f %-8s%3lus", n == selected ? '>' : ' ', e.last.trackerId,
             ok ? lk.azimuthDeg : 0.0, d, (unsigned long)age);
    oled.drawStr(0, 23 + 11 * row++, l);
    n++;
  }
  if (!n) oled.drawStr(0, 36, "none received yet");
}

static void drawStatus() {
  char l[32], d[20];
  drawHeader("BASE");
  geo::Lla b; auto src = basePos.resolve(millis(), b);
  snprintf(l, sizeof l, "mode %s src %s", nav::toString(basePos.mode()), nav::toString(src)); oled.drawStr(0, 22, l);
  if (src != nav::PosSource::None) {
    snprintf(l, sizeof l, "%.5f %.5f", b.latDeg, b.lonDeg); oled.drawStr(0, 33, l);
    nav::fmtAltitude(b.altM, units, d, sizeof d);
    snprintf(l, sizeof l, "alt %s sats %lu", d, (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0));
    oled.drawStr(0, 44, l);
  } else oled.drawStr(0, 33, "no GPS fix, no fixed pos");
  auto st = board::pmuStatus();
  snprintf(l, sizeof l, "bat %.2fV %s %s", st.battMv / 1000.0f, st.batteryPresent ? "" : "(none)",
           nav::toString(units));
  oled.drawStr(0, 55, l);
  snprintf(l, sizeof l, "badtag %lu replay %lu", (unsigned long)cntBadTag, (unsigned long)cntReplay);
  oled.drawStr(0, 64, l);
}

static uint32_t s_credsUntil = 10000;      // credentials splash for the first 10 s

static void drawWifi() {
  char l[40];
  drawHeader("WIFI");
  const auto& c = web::config();
  oled.drawStr(0, 23, c.apSsid.c_str());
  snprintf(l, sizeof l, "pw %s", c.apPass.c_str()); oled.drawStr(0, 34, l);
  snprintf(l, sizeof l, "http://%s/", web::apIp().c_str()); oled.drawStr(0, 45, l);
  String sta = web::staIp();
  if (sta.length()) { snprintf(l, sizeof l, "hotspot %s", sta.c_str()); oled.drawStr(0, 56, l); }
  snprintf(l, sizeof l, "login admin  ws %u", (unsigned)web::clientCount()); oled.drawStr(0, 64, l);
}

static void drawOled(bool force = false) {
  if (!oledOk || (!force && millis() - lastOledMs < 250)) return;
  lastOledMs = millis();
  oled.clearBuffer();
  if ((int32_t)(millis() - s_credsUntil) < 0 && web::running()) { drawWifi(); oled.sendBuffer(); return; }
  switch (page) {
    case Page::Nav: drawNav(); break;
    case Page::List: drawList(); break;
    case Page::Wifi: drawWifi(); break;
    default: drawStatus(); break;
  }
  oled.sendBuffer();
}

// ---------------- button ----------------
static void pollButton() {
  static bool prev = true;
  static uint32_t downAt = 0;
  static bool longFired = false;
  bool cur = digitalRead(BUTTON_PIN);   // active LOW
  uint32_t now = millis();
  if (!cur && prev) { downAt = now; longFired = false; }
  if (!cur && !longFired && now - downAt > kLongPressMs) {
    longFired = true;
    page = (Page)(((uint8_t)page + 1) % (uint8_t)Page::Count);
    drawOled(true);
  }
  if (cur && !prev && !longFired && now - downAt > 30) {
    int n = usedCount();
    if (n) selected = (selected + 1) % n;
    if (page == Page::Status) page = Page::Nav;
    drawOled(true);
  }
  prev = cur;
}

// ---------------- serial console ----------------
static void handleCommand(String c) {
  c.trim();
  if (!c.length()) return;
  String arg; int sp = c.indexOf(' ');
  String cmd = sp < 0 ? c : c.substring(0, sp);
  if (sp >= 0) { arg = c.substring(sp + 1); arg.trim(); }
  cmd.toLowerCase();

  if (cmd == "help") {
    { outf("%s", "{\"type\":\"help\",\"cmds\":[\"pos <lat> <lon> [alt_m]\",\"pos here\",\"pos clear\","
                     "\"mode auto|gps|fixed\",\"units imperial|metric\",\"page nav|list|status|wifi\",\"cmd <id> wifi|rearm|poweroff\",\"trackers clear|stale\",\"next\",\"stats\"]}"); outEnd(); }
  } else if (cmd == "pos") {
    double la, lo, al;
    if (arg == "clear") { basePos.clearFixed(); saveSettings(); }
    else if (arg == "here") {
      if (!basePos.hasGps()) { { outf("%s", "{\"type\":\"err\",\"msg\":\"no GPS fix to copy\"}"); outEnd(); } return; }
      auto g = basePos.lastGps(); basePos.setFixed(g.latDeg, g.lonDeg, g.altM); saveSettings();
    } else if (nav::parseLatLonAlt(arg.c_str(), la, lo, al)) { basePos.setFixed(la, lo, al); saveSettings(); }
    else { { outf("%s", "{\"type\":\"err\",\"msg\":\"usage: pos <lat> <lon> [alt_m] | here | clear\"}"); outEnd(); } return; }
    auto f = basePos.fixed();
    outf("{\"type\":\"ok\",\"fixed\":%s,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f}",
                  basePos.hasFixed() ? "true" : "false", f.latDeg, f.lonDeg, f.altM); outEnd();
  } else if (cmd == "mode") {
    nav::PosMode m;
    if (!nav::parseMode(arg.c_str(), m)) { { outf("%s", "{\"type\":\"err\",\"msg\":\"mode auto|gps|fixed\"}"); outEnd(); } return; }
    basePos.setMode(m); saveSettings();
    outf("{\"type\":\"ok\",\"mode\":\"%s\"}", nav::toString(m)); outEnd();
  } else if (cmd == "units") {
    nav::Units u;
    if (!nav::parseUnits(arg.c_str(), u)) { { outf("%s", "{\"type\":\"err\",\"msg\":\"units imperial|metric\"}"); outEnd(); } return; }
    units = u; saveSettings();
    outf("{\"type\":\"ok\",\"units\":\"%s\"}", nav::toString(u)); outEnd();
  } else if (cmd == "page") {
    arg.toLowerCase();
    page = arg == "list" ? Page::List : arg == "status" ? Page::Status : arg == "wifi" ? Page::Wifi : Page::Nav;
    outf("{\"type\":\"ok\",\"page\":%u}", (unsigned)page); outEnd();
  } else if (cmd == "next") {
    int n = usedCount(); if (n) selected = (selected + 1) % n;
    outf("{\"type\":\"ok\",\"selected\":%d}", selected); outEnd();
  } else if (cmd == "key") {
    if (arg == "reset") netkey::resetToBuildDefault(key);
    else if (arg.length() && !netkey::set(arg.c_str(), key)) { outf("%s", "{\"type\":\"err\",\"msg\":\"key: 32 hex chars | reset\"}"); outEnd(); return; }
    netkey::fingerprint(key, s_keyFp);
    outf("{\"type\":\"ok\",\"key_fp\":\"%s\"}", s_keyFp); outEnd();
  } else if (cmd == "cmd") {
    int sp2 = arg.indexOf(' ');
    String ids = sp2 < 0 ? arg : arg.substring(0, sp2), what = sp2 < 0 ? "" : arg.substring(sp2 + 1);
    what.trim();
    long id = strtol(ids.c_str(), nullptr, 16);
    proto::Cmd c;
    if (id <= 0 || id > 0xFFFF || !proto::parseCmd(what.c_str(), c)) { outf("%s", "{\"type\":\"err\",\"msg\":\"cmd <id hex> wifi|rearm|poweroff\"}"); outEnd(); return; }
    if (!queueCommand((uint16_t)id, c, 0)) { outf("%s", "{\"type\":\"err\",\"msg\":\"a command is already in progress\"}"); outEnd(); }
  } else if (cmd == "gps") {
    if (arg == "raw") { s_nmeaUntil = millis() + 10000; return; }
    outf("{\"type\":\"gps\",\"chars\":%lu,\"sentences_fix\":%lu,\"failed_cksum\":%lu,\"passed_cksum\":%lu,"
         "\"loc_valid\":%d,\"loc_age_ms\":%lu,\"sats\":%lu,\"hdop\":%.1f,\"alt_valid\":%d,\"date_valid\":%d,\"time_valid\":%d,"
         "\"lat\":%.7f,\"lon\":%.7f,\"hacc_m\":%.1f}",
         (unsigned long)gps.charsProcessed(), (unsigned long)gps.sentencesWithFix(), (unsigned long)gps.failedChecksum(),
         (unsigned long)gps.passedChecksum(), gps.location.isValid(), (unsigned long)gps.location.age(),
         (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0), gps.hdop.isValid() ? gps.hdop.hdop() : 99.9,
         gps.altitude.isValid(), gps.date.isValid(), gps.time.isValid(), gps.location.lat(), gps.location.lng(), gstHacc());
    s_outLen--;                           // reopen the object: append the GPGSV sky view for the GPS card
    outf(",\"sv\":[");
    for (int i = 0; i < s_svN && i < 16; i++)
      outf("%s{\"prn\":%d,\"el\":%d,\"snr\":%d}", i ? "," : "", s_sv[i].prn, s_sv[i].el, s_sv[i].snr);
    outf("]}");
    outEnd();
  } else if (cmd == "stats") {
    emitStats();
    for (auto& e : trackers) if (e.used) emitJson(e);   // includes restored last-known positions
  } else if (cmd == "log") {
    if (arg == "clear") s_log.clear();
    outf("{\"type\":\"log\",\"count\":%lu,\"capacity\":%lu,\"session\":%lu}", (unsigned long)s_log.ring().count(),
         (unsigned long)s_log.ring().capacity(), (unsigned long)s_log.ring().session()); outEnd();
  } else if (cmd == "txpwr") {           // debug: txpwr <dBm> — re-init the radio at this TX power
    radio_link::Settings rs = radio_link::settings(); rs.powerDbm = constrain(arg.toInt(), 2, 20);
    bool ok = radio_link::begin(rs); radio_link::startListening();
    outf("{\"type\":\"txpwr\",\"dbm\":%d,\"ok\":%d,\"err\":%d}", rs.powerDbm, ok, radio_link::lastError()); outEnd();
  } else if (cmd == "txtest") {          // debug: transmit one 16-byte command frame right now (no scheduling)
    proto::Command c; c.targetId = 0xFFFF; c.seq = ++s_cmdSeq; c.cmd = proto::Cmd::Rearm;
    uint8_t b[proto::kCmdLen]; proto::encodeCommand(c, key, b);
    uint32_t t0 = millis(); bool ok = radio_link::transmit(b, sizeof b);
    outf("{\"type\":\"txtest\",\"ok\":%d,\"err\":%d,\"tx_ms\":%lu,\"seq\":%u}", ok, radio_link::lastError(), (unsigned long)(millis() - t0), c.seq); outEnd();
  } else if (cmd == "trackers" && (arg == "clear" || arg == "stale")) {
    // clear: forget every tracker in the table (live ones reappear with their next packet).
    // stale: forget only trackers not heard for kStaleMs (old IDs, restored last-known entries).
    int n = 0;
    for (int i = 0; i < kMaxTrackers; i++) {
      auto& e = trackers[i];
      if (!e.used) continue;
      bool stale = !e.lastRxMs || millis() - e.lastRxMs > kStaleMs;
      if (arg == "clear" || stale) { e = TrackerEntry(); s_alerts[i] = 0; n++; }
    }
    selected = 0;
    outf("{\"type\":\"trackers\",\"cleared\":%d,\"mode\":\"%s\"}", n, arg.c_str()); outEnd();
    emitStats();
    for (auto& e : trackers) if (e.used) emitJson(e);
  } else if (cmd == "lkp" && arg == "clear") {
    Preferences p; p.begin("lkp", false); p.clear(); p.end();
    outf("%s", "{\"type\":\"ok\",\"lkp\":\"cleared\"}"); outEnd();
  } else {
    { outf("%s", "{\"type\":\"err\",\"msg\":\"unknown command, try help\"}"); outEnd(); }
  }
  drawOled(true);
}

static void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(cmdLine); cmdLine = ""; }
    else if (cmdLine.length() < 96) cmdLine += ch;
  }
}

// ---------------- web (Phase 3) ----------------
static constexpr const char* kWifiNs = "basewifi";
static volatile bool s_wsCmdPending = false;
static char s_wsCmd[100];

static void serveAssets(AsyncWebServer& srv) {
  for (size_t i = 0; i < kWebAssetCount_base; i++) {
    const WebAsset& a = kWebAssets_base[i];
    srv.on(a.path, HTTP_GET, [&a](AsyncWebServerRequest* r) {
      // HTML: never cache (it carries the ?v=<build> links). Versioned assets: cache "forever" —
      // a new firmware build changes the URL, so Chrome can't keep serving a stale app.js.
      bool html = !strcmp(a.mime, "text/html");
      String etag = String("\"") + kWebBuild_base + "\"";
      if (!html && r->hasHeader("If-None-Match") && r->header("If-None-Match") == etag) { r->send(304); return; }
      auto* resp = r->beginResponse(200, a.mime, a.data, a.len);
      resp->addHeader("Content-Encoding", "gzip");
      resp->addHeader("Cache-Control", html ? "no-store" : (r->hasParam("v") ? "public, max-age=31536000, immutable" : "no-cache"));
      if (!html) resp->addHeader("ETag", etag);
      r->send(resp);
    });
  }
}

static void setupWeb() {
  web::Config wc = web::loadConfig(kWifiNs, "TrackerBase");
  AsyncWebServer& srv = web::begin(wc, FW_NAME);
  serveAssets(srv);
  srv.on("/settings", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    for (size_t i = 0; i < kWebAssetCount_base; i++)
      if (!strcmp(kWebAssets_base[i].path, "/settings.html")) {
        auto* resp = r->beginResponse(200, "text/html", kWebAssets_base[i].data, kWebAssets_base[i].len);
        resp->addHeader("Content-Encoding", "gzip"); r->send(resp); return;
      }
    r->send(404);
  });
  srv.on("/api/wifi", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    const auto& c = web::config();
    JsonDocument d;
    d["ap_ssid"] = c.apSsid; d["sta_en"] = c.staEnabled; d["sta_ssid"] = c.staSsid; d["host"] = c.hostname;
    d["ap_ip"] = web::apIp(); d["sta_ip"] = web::staIp();
    String out; serializeJson(d, out); r->send(200, "application/json", out);
  });
  srv.on("/api/wifi", HTTP_POST, [](AsyncWebServerRequest* r) {
    if (!web::requireAuth(r)) return;
    web::Config c = web::config();
    auto arg = [&](const char* k) { return r->hasParam(k, true) ? r->getParam(k, true)->value() : String(); };
    String v;
    if ((v = arg("ap_ssid")).length() && v.length() <= 31) c.apSsid = v;
    if ((v = arg("ap_pass")).length()) {
      if (v.length() < 8 || v.length() > 63) { r->send(400, "text/plain", "AP password must be 8-63 chars"); return; }
      c.apPass = v;
    }
    c.staEnabled = r->hasParam("sta_en", true);
    if ((v = arg("sta_ssid")).length() || !c.staEnabled) c.staSsid = v;
    if ((v = arg("sta_pass")).length()) c.staPass = v;
    if ((v = arg("host")).length() && v.length() <= 24) c.hostname = v;
    web::saveConfig(kWifiNs, c);
    r->send(200, "text/html", "<meta http-equiv=refresh content='8;url=/'>Saved. Restarting Wi-Fi&hellip;");
    xTaskCreate([](void*) { vTaskDelay(pdMS_TO_TICKS(1500)); ESP.restart(); }, "rst", 2048, nullptr, 1, nullptr);
  });
  s_log.addRoutes(srv, nullptr, "base", web::requireAuth);   // downloads open on the WPA2 AP; clear needs admin
  srv.on("/api/debug", HTTP_GET, [](AsyncWebServerRequest* r) {
    JsonDocument d; uint32_t now = millis();
    auto g = d["gps"].to<JsonObject>();
    g["chars"] = gps.charsProcessed(); g["passed"] = gps.passedChecksum(); g["failed"] = gps.failedChecksum();
    g["with_fix"] = gps.sentencesWithFix(); g["loc_valid"] = gps.location.isValid();
    g["loc_age_ms"] = gps.location.isValid() ? gps.location.age() : -1;
    g["sats"] = gps.satellites.isValid() ? gps.satellites.value() : 0; g["hdop"] = gps.hdop.isValid() ? gps.hdop.hdop() : 99.9;
    g["lat"] = gps.location.lat(); g["lon"] = gps.location.lng(); g["alt"] = gps.altitude.meters();
    g["time_valid"] = gps.time.isValid(); g["date_valid"] = gps.date.isValid(); g["unix"] = baseUnix();
    geo::Lla b; auto src = basePos.resolve(now, b);
    g["pos_src"] = nav::toString(src); g["pos_mode"] = nav::toString(basePos.mode());
    auto sv = g["sv"].to<JsonArray>();
    for (int i = 0; i < s_svN; i++) { auto o = sv.add<JsonObject>(); o["prn"] = s_sv[i].prn; o["el"] = s_sv[i].el; o["az"] = s_sv[i].az; o["snr"] = s_sv[i].snr; }
    auto l = d["link"].to<JsonObject>();
    const auto& rs = radio_link::settings();
    l["freq"] = rs.freqMHz; l["sf"] = rs.sf; l["bw"] = rs.bwKHz; l["cr"] = rs.cr; l["sync"] = rs.syncWord;
    l["airtime_ms"] = radio_link::airtimeMs(proto::kTelemetryLen); l["radio_err"] = radio_link::lastError();
    l["radio_restarts"] = radio_link::restarts(); l["bad_tag"] = cntBadTag; l["replay"] = cntReplay; l["other"] = cntOther; l["full"] = cntFull; l["key_fp"] = s_keyFp;
    l["cmd_active"] = s_cmd.active; l["cmd_seq"] = s_cmd.c.seq; l["cmd_tries"] = s_cmd.tries;
    auto ts = l["trackers"].to<JsonArray>();
    for (auto& e : trackers) {
      if (!e.used) continue;
      auto o = ts.add<JsonObject>(); char id[5]; snprintf(id, sizeof id, "%04X", e.last.trackerId);
      o["id"] = id; o["slot"] = e.last.slot; o["rx"] = e.rxCount; o["lost"] = e.lost;
      o["loss_pct"] = e.rxCount + e.lost ? 100.0 * e.lost / (e.rxCount + e.lost) : 0.0;
      o["age_ms"] = e.lastRxMs ? now - e.lastRxMs : -1; o["rssi"] = e.rssi; o["snr"] = e.snr;
      o["rssi_min"] = e.rssiMin; o["rssi_max"] = e.rssiMax; o["snr_min"] = e.snrMin < 99 ? e.snrMin : 0;
      o["gap_ms"] = e.lastGapMs; o["max_gap_ms"] = e.maxGapMs; o["seq"] = e.last.seq; o["restored"] = e.restored;
      o["trk_fix"] = e.last.fix3d; o["trk_sats"] = e.last.sats; o["trk_hacc"] = e.last.hAccM; o["trk_time"] = e.last.timeValid;
      o["trk_bat"] = e.last.battV; o["trk_state"] = (int)e.last.state;
    }
    auto sy = d["sys"].to<JsonObject>();
    sy["fw"] = FW_NAME; sy["build"] = kWebBuild_base; sy["uptime_s"] = now / 1000; sy["heap"] = ESP.getFreeHeap();
    sy["heap_min"] = ESP.getMinFreeHeap(); sy["ws"] = web::clientCount(); sy["ws_drops"] = web::wsDrops(); sy["ws_kicks"] = web::wsKicks();
    sy["ap_ip"] = web::apIp(); sy["sta_ip"] = web::staIp(); sy["wifi_rssi"] = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
    sy["ap_clients"] = WiFi.softAPgetStationNum(); auto st = board::pmuStatus(); sy["bat"] = st.battMv / 1000.0; sy["vbus"] = st.vbusMv / 1000.0;
    sy["log_n"] = s_log.ring().count(); sy["log_cap"] = s_log.ring().capacity(); sy["log_drop"] = s_log.dropped(); sy["log_write_max_ms"] = s_log.maxWriteUs() / 1000; sy["reset_reason"] = (int)esp_reset_reason();
    String out; serializeJson(d, out);
    auto* resp = r->beginResponse(200, "application/json", out); resp->addHeader("Cache-Control", "no-store"); r->send(resp);
  });
  srv.on("/debug", HTTP_GET, [](AsyncWebServerRequest* r) {
    for (size_t i = 0; i < kWebAssetCount_base; i++)
      if (!strcmp(kWebAssets_base[i].path, "/debug.html")) {
        auto* resp = r->beginResponse(200, "text/html", kWebAssets_base[i].data, kWebAssets_base[i].len);
        resp->addHeader("Content-Encoding", "gzip"); resp->addHeader("Cache-Control", "no-store"); r->send(resp); return;
      }
    r->send(404);
  });
  // WebSocket -> command console (same commands as serial). Parsed on the main loop, not the async task.
  web::ws().onEvent([](AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType t, void* arg, uint8_t* data, size_t len) {
    if (t == WS_EVT_CONNECT) { Serial.printf("[ws] client %u connected\n", c->id()); return; }
    if (t != WS_EVT_DATA) return;
    auto* info = (AwsFrameInfo*)arg;
    if (!info->final || info->index || info->len != len || info->opcode != WS_TEXT || s_wsCmdPending) return;
    JsonDocument d;
    if (deserializeJson(d, data, len)) return;
    const char* cmd = d["cmd"] | "";
    const char* a = d["arg"] | "";
    if (!*cmd || strlen(cmd) + strlen(a) + 2 > sizeof(s_wsCmd)) return;
    snprintf(s_wsCmd, sizeof s_wsCmd, "%s %s", cmd, a);
    s_wsCmdPending = true;
  });
  Serial.printf("[web] open http://%s/  (or http://%s.local/)  AP '%s'\n", web::apIp().c_str(),
                wc.hostname.c_str(), wc.apSsid.c_str());
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n### Base station fw (Phase 4) ###");
  board::beginPower();
  board::printPowerRails(Serial);
  oledOk = oled.begin();
  pinMode(BUTTON_PIN, INPUT);
  loadSettings();
  Serial1.begin(GPS_BAUD_DEFAULT, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(100); gpsEnableGst();
  netkey::load(key);
  netkey::fingerprint(key, s_keyFp);
  Serial.printf("Network key fingerprint: %s\n", s_keyFp);
  radio_link::Settings rs;
  bool ok = radio_link::begin(rs);
  Serial.printf("Radio: %s  %.1f MHz SF%u BW%.0f  airtime(44B)=%.1f ms\n", ok ? "OK" : "FAIL", rs.freqMHz, rs.sf,
                rs.bwKHz, radio_link::airtimeMs(proto::kTelemetryLen));
  radio_link::startListening();
  s_log.begin("/base", 10000, "/base.log");   // 10k x 48 B = 480 KB (~54% of 896 KB fs), ~1.4 h @ 2 Hz
  loadLkp();
  setupWeb();
  emitStats();
  // replay restored trackers to the console so the web UI shows last-known markers right away
  for (auto& e : trackers) if (e.used && e.restored) emitJson(e);
}

void loop() {
  while (Serial1.available()) {
    char gc = Serial1.read();
    if (s_nmeaUntil && (int32_t)(millis() - s_nmeaUntil) < 0) Serial.write(gc); else s_nmeaUntil = 0;
    bool done = gps.encode(gc);
    if (done) pollGsv();
    if (done && gps.location.isUpdated() && gps.location.isValid())
      basePos.updateGps(gps.location.lat(), gps.location.lng(),
                        gps.altitude.isValid() ? gps.altitude.meters() : 0.0, millis());
  }

  // RX watchdog: the SX1276 on this board has been seen going deaf (no IRQ, no packets) for hours while
  // the tracker was transmitting normally; a reboot cured it. If we have heard a tracker before and then
  // hear nothing at all for kRxDeadMs, re-initialise the radio (cheap, and harmless if nobody is sending).
  static uint32_t s_lastAnyRxMs = 0, s_lastRadioKickMs = 0;
  constexpr uint32_t kRxDeadMs = 30000;
  if (s_lastAnyRxMs && millis() - s_lastAnyRxMs > kRxDeadMs && millis() - s_lastRadioKickMs > kRxDeadMs) {
    s_lastRadioKickMs = millis();
    bool ok = radio_link::restart();
    Serial.printf("[radio] no packets for %lus - receiver re-initialised (%s, restart #%lu)\n",
                  (unsigned long)((millis() - s_lastAnyRxMs) / 1000), ok ? "ok" : "FAILED", (unsigned long)radio_link::restarts());
  }

  radio_link::RxPacket p;
  bool gotPkt = radio_link::poll(p);
  if (gotPkt) s_lastAnyRxMs = millis();
  if (gotPkt && !handleAck(p)) {
    proto::Telemetry t;
    auto r = proto::decodeTelemetry(p.data, p.len, key, t);
    if (r == proto::DecodeResult::Ok) {
      TrackerEntry* e = findOrAdd(t.trackerId);
      if (!e) cntFull++;
      else if (!e->guard.acceptOrResync(t.seq, !e->lastRxMs || millis() - e->lastRxMs > kStaleMs)) cntReplay++;
      else {
        if (e->guard.resynced()) Serial.printf("[rx] tracker %04X sequence restarted at %u (reboot?), resynced\n", t.trackerId, t.seq);
        else if (e->rxCount) e->lost += e->guard.lastGap();
        e->last = t; e->rxCount++; e->lastRxMs = millis(); e->rssi = p.rssi; e->snr = p.snr;
        if (e->lastPktMs) { e->lastGapMs = p.atMs - e->lastPktMs; if (e->lastGapMs > e->maxGapMs && e->rxCount > 2) e->maxGapMs = e->lastGapMs; }
        if (p.rssi < e->rssiMin || e->rxCount <= 1) e->rssiMin = p.rssi;
        if (p.rssi > e->rssiMax) e->rssiMax = p.rssi;
        if (p.snr < e->snrMin) e->snrMin = p.snr;
        e->restored = false; e->lastPktMs = p.atMs;
        scheduleUplink(t, p.atMs);
        s_log.append(flog::fromTelemetry(t, baseUnix(), p.rssi, p.snr));        // BS-09
        if (t.fix3d && millis() - e->lkpSavedMs > 30000) {                      // BS-08 (NVS wear: <= 1 write / 30 s / tracker)
          e->lkpSavedMs = millis(); indexLkp(t.trackerId); saveLkp(t);
        }
        emitJson(*e);
      }
    } else if (r == proto::DecodeResult::BadTag) cntBadTag++;
    else cntOther++;
  }

  serviceUplink();
  pollButton();
  pollSerial();
  if (s_wsCmdPending) { handleCommand(String(s_wsCmd)); s_wsCmdPending = false; }
  web::loop();
  if (millis() - lastStatsMs > 10000) { lastStatsMs = millis(); emitStats(); }
  static uint32_t lastAlertMs = 0;
  if (millis() - lastAlertMs > 1000) { lastAlertMs = millis(); checkAlerts(); }
  drawOled();
}
