// Handheld base station firmware — LilyGO T-Echo Plus (nRF52840, SX1262, L76K, 1.54" e-paper).
// Port of src/base/main.cpp (T-Beam v1.1): same LoRa RX/auth/decode, replay guard, uplink commands (BS-10),
// last-known positions (BS-08), alerts (BS-11) and packet log (BS-09). Differences:
//   * no Wi-Fi: the web UI is replaced by the e-paper pages in epd_ui.cpp (radar, bearing, distance);
//     the console (same JSON lines as the T-Beam base) is on USB serial and on Bluetooth (Nordic UART)
//   * log in spare internal flash (flog::IFlashStore, as on the WisBlock tracker), export via console
//   * no magnetometer: the radar is north-up; when walking, a turn arrow uses the GPS course over ground
//
// Buttons: BUTTON1 (P1.10) short = next tracker (CMD page: next command), hold 0.8 s = next page,
//          hold 4 s = power off (System OFF; press BUTTON1 to wake).
//          Touch pad: NAV/LIST = front light, CMD = select / confirm, STATUS = Bluetooth advertising on.
//          The second side key is the nRF reset pin (bootloader) and is not used.
#include <Arduino.h>
#include <stdarg.h>
#include <SPI.h>
#include <TinyGPSPlus.h>
#include "board.h"
#include "flog.h"
#include "flog_export.h"
#include "flog_iflash.h"
#include "geo.h"
#include "kvstore.h"
#include "nmea_sky.h"
#include "survey.h"
#include "nav.h"
#include "netkey.h"
#include "proto.h"
#include "radio_link.h"
#include "epd_ui.h"
#include "../tracker_rak/ble_console.h"

static constexpr int      kMaxTrackers = ui::kMaxTrk;
static constexpr uint32_t kStaleMs     = ui::kStaleMs;
static constexpr uint32_t kLongPressMs = 800, kOffPressMs = 4000;
static constexpr float    kLowBattV    = 3.5f;

struct TrackerEntry {
  bool used = false;
  proto::Telemetry last;
  proto::ReplayGuard guard;
  uint32_t rxCount = 0, lost = 0, lastRxMs = 0;
  float rssi = 0, snr = 0;
  bool restored = false;
  uint32_t restoredUnix = 0;
};

static TrackerEntry trackers[kMaxTrackers];
static uint32_t cntBadTag = 0, cntReplay = 0, cntOther = 0, cntFull = 0;
static uint8_t key[proto::kKeyLen];
static char s_keyFp[9] = "";
static uint16_t s_baseId = 0;
static TinyGPSPlus gps;
// Satellites in view per constellation (GSV field 3). The L76K was only emitting GGA+RMC, so these are
// enabled at boot with PCAS03; "in view" vs "used" separates an antenna problem from slow acquisition.
static TinyGPSCustom gsvGp(gps, "GPGSV", 3), gsvBd(gps, "BDGSV", 3), gsvGb(gps, "GBGSV", 3), gsvGl(gps, "GLGSV", 3);
static TinyGPSCustom gsaFix(gps, "GNGSA", 2), gsaPdop(gps, "GNGSA", 15);
// $xxGST: 1-sigma latitude / longitude error (m) estimated by the receiver -> the card's "±" accuracy.
static TinyGPSCustom gstLatN(gps, "GNGST", 6), gstLonN(gps, "GNGST", 7), gstLatP(gps, "GPGST", 6), gstLonP(gps, "GPGST", 7);
static float gstHacc() {   // horizontal 1-sigma (m), or -1 when the receiver doesn't report GST
  TinyGPSCustom* la = gstLatN.isValid() ? &gstLatN : &gstLatP;
  TinyGPSCustom* lo = gstLatN.isValid() ? &gstLonN : &gstLonP;
  if (!la->isValid() || la->age() > 5000 || !*la->value() || !*lo->value()) return -1;
  float a = atof(la->value()), b = atof(lo->value());
  return sqrtf(a * a + b * b);
}
// Base-position survey ("pos survey [minutes]"): averages good fixes, then saves the mean as the fixed
// position and switches to mode fixed. Runs once automatically at boot when no fixed position is saved.
static nav::Survey s_survey;
static constexpr uint32_t kSurveyDefaultS = 300, kSurveyMinEpochs = 60;
static char s_surveyMsg[64] = "";
static nav::NmeaSky s_sky;           // per-satellite signal + used flags for the web GPS card
static int gsvCount(TinyGPSCustom& c) { return c.isValid() && c.age() < 5000 ? atoi(c.value()) : -1; }
static int satsInView() {
  TinyGPSCustom* all[] = {&gsvGp, &gsvBd, &gsvGb, &gsvGl};
  int n = 0, v; for (TinyGPSCustom* c : all) if ((v = gsvCount(*c)) > 0) n += v;
  return n;
}

// L76K proprietary command: "$<body>*<xor>\r\n"
static void l76kSend(const char* body) {
  uint8_t x = 0; for (const char* p = body; *p; p++) x ^= (uint8_t)*p;
  char b[96]; int n = snprintf(b, sizeof b, "$%s*%02X\r\n", body, x);
  Serial1.write((const uint8_t*)b, n);
}
static void l76kSetup() {
  l76kSend("PCAS04,7");                                   // GPS + BeiDou + GLONASS
  delay(50);
  l76kSend("PCAS03,1,0,1,1,1,0,0,0,0,0,,,0,1,,,,0");      // GGA, GSA, GSV, RMC, GST at 1 Hz
}
static nav::BasePosition basePos;
static ui::Model s_ui;
static int selected = 0;
static bool s_dirty = true, s_urgent = true, s_inService = false;

// ---------------- settings (KvStore "base") ----------------
struct Settings {
  uint8_t ver = 1, units = 0, posMode = 0, fixSet = 0;
  double fLat = 0, fLon = 0, fAlt = 0;
  uint8_t rot = 3, beep = 1, light = 0, pad = 0;
};
static Settings s_set;

static void loadSettings() {
  KvStore kv; kv.begin("base", true);
  Settings s;
  if (kv.getBytes("set", &s, sizeof s) == sizeof s && s.ver == 1) s_set = s;
  kv.end();
  s_ui.units = (nav::Units)s_set.units;
  basePos.setMode((nav::PosMode)s_set.posMode);
  if (s_set.fixSet) basePos.setFixed(s_set.fLat, s_set.fLon, s_set.fAlt);
}
static void saveSettings() {
  s_set.units = (uint8_t)s_ui.units; s_set.posMode = (uint8_t)basePos.mode(); s_set.fixSet = basePos.hasFixed();
  if (basePos.hasFixed()) { auto f = basePos.fixed(); s_set.fLat = f.latDeg; s_set.fLon = f.lonDeg; s_set.fAlt = f.altM; }
  KvStore kv; kv.begin("base", false); kv.putBytes("set", &s_set, sizeof s_set); kv.end();
}

// ---------------- time ----------------
static uint32_t baseUnix() {
  if (!gps.date.isValid() || !gps.time.isValid() || gps.date.year() < 2024) return 0;
  uint32_t t = flog::civilToUnix(gps.date.year(), gps.date.month(), gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
  return t ? t + gps.time.age() / 1000 : 0;
}

// ---------------- last-known positions (BS-08): one blob, written at most every 30 s ----------------
struct LkpBlob { uint8_t ver = 1, n = 0; proto::Telemetry t[kMaxTrackers]; uint32_t unix[kMaxTrackers] = {0}; };
static uint32_t s_lkpSavedMs = 0;
static bool s_lkpDirty = false;

static TrackerEntry* findOrAdd(uint16_t id) {
  for (auto& t : trackers) if (t.used && t.last.trackerId == id) return &t;
  for (auto& t : trackers) if (!t.used) { t = TrackerEntry(); t.used = true; t.last.trackerId = id; return &t; }
  return nullptr;
}
static void saveLkp() {
  static LkpBlob b; b = LkpBlob();
  for (auto& e : trackers) if (e.used && e.last.fix3d && b.n < kMaxTrackers) { b.t[b.n] = e.last; b.unix[b.n] = e.restored ? e.restoredUnix : baseUnix(); b.n++; }
  KvStore kv; kv.begin("lkp", false); kv.putBytes("all", &b, sizeof b); kv.end();
}
static void loadLkp() {
  static LkpBlob b;
  KvStore kv; kv.begin("lkp", true);
  bool ok = kv.getBytes("all", &b, sizeof b) == sizeof b && b.ver == 1 && b.n <= kMaxTrackers;
  kv.end();
  if (!ok) { Serial.println("[lkp] none saved"); return; }
  for (uint8_t i = 0; i < b.n; i++) {
    TrackerEntry* e = findOrAdd(b.t[i].trackerId);
    if (!e) break;
    e->last = b.t[i]; e->lastRxMs = millis() - 3600000UL;   // LOST until a fresh packet arrives
    e->restored = true; e->restoredUnix = b.unix[i];
  }
  Serial.printf("[lkp] restored %u last-known position(s)\n", b.n);
}

static int usedCount() { int n = 0; for (auto& t : trackers) n += t.used; return n; }
static TrackerEntry* selectedEntry() {
  int n = 0;
  for (auto& t : trackers) if (t.used) { if (n == selected) return &t; n++; }
  return nullptr;
}
static bool lookTo(const TrackerEntry& e, uint32_t now, geo::Look& out) {
  geo::Lla b;
  if (basePos.resolve(now, b) == nav::PosSource::None || !e.last.fix3d) return false;
  out = geo::look(b, {e.last.latDeg, e.last.lonDeg, e.last.altMslM});
  return true;
}

// ---------------- console output: every JSON line goes to USB and (if connected) Bluetooth ----------------
static char s_out[1024];   // longest line: "gps" with the sky view (~700 B)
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
  if (ble::connected()) ble::stream().write((const uint8_t*)s_out, s_outLen);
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
  geo::Look lk;
  if (lookTo(e, millis(), lk))
    outf(",\"az\":%.1f,\"el\":%.1f,\"rng\":%.0f,\"gnd\":%.0f", lk.azimuthDeg, lk.elevationDeg, lk.slantM, lk.groundM);
  outf("}");
  outEnd();
}

// ---------------- packet log (internal flash, same ring + TlmRec as the trackers) ----------------
static flog::IFlashStore s_store;
static flog::Ring s_ring;
static bool s_logOk = false, s_logPaused = false;   // paused: debug, to measure flash-erase side effects
static uint32_t s_logLastFlush = 0;

// Flash writes stall the CPU for a page erase (~85 ms), and the core's UART receives one byte per DMA
// transfer, so a stall drops GPS bytes (measured: 18 of 19 NMEA sentences failed while logging per packet).
// Records are queued in RAM and written in one burst every kLogBatchMs, in a gap in the NMEA stream.
// This also cuts flash wear from one page erase per record to ~2 per batch.
static constexpr uint8_t  kLogQ = 64;               // 32 s at 2 Hz
static constexpr uint32_t kLogBatchMs = 20000;
static flog::TlmRec s_logQ[kLogQ];
static uint8_t s_logQn = 0;
static uint32_t s_logQSince = 0, s_logQDropped = 0, s_gpsLastByteMs = 0;

static uint32_t s_drainMaxMs = 0, s_drainLastMs = 0, s_drainN = 0;
static void drainLog() {
  if (!s_logOk || !s_logQn) return;
  uint32_t t0 = millis();
  s_store.beginBatch();                  // one lock + one page program for the whole batch
  for (uint8_t i = 0; i < s_logQn; i++) s_ring.append(&s_logQ[i]);
  s_logQn = 0;
  s_ring.flush();
  s_store.endBatch();
  s_logLastFlush = millis();
  s_drainLastMs = s_logLastFlush - t0; s_drainN++;
  if (s_drainLastMs > s_drainMaxMs) s_drainMaxMs = s_drainLastMs;
}
static void queueLog(const flog::TlmRec& r) {
  if (s_logQn == kLogQ) { s_logQDropped++; return; }
  if (!s_logQn) s_logQSince = millis();
  s_logQ[s_logQn++] = r;
}

static flog::TlmRec toRec(const proto::Telemetry& t, float rssi, float snr) {
  flog::TlmRec r{};
  r.unixS = baseUnix(); r.uptimeMs = millis(); r.trackerId = t.trackerId; r.pktSeq = t.seq;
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
  r.rssi = (int8_t)constrain(lround(rssi), -128L, 127L);
  r.snr_q4 = (int8_t)constrain(lround(snr * 4.0f), -128L, 127L);
  return r;
}

static void beginLog() {
  if (!s_store.begin()) { Serial.printf("[log] firmware image ends at 0x%lX, past the log region: log disabled\n", (unsigned long)s_store.imageEnd()); return; }
  const uint32_t slot = 4 + sizeof(flog::TlmRec) + 2;
  s_logOk = s_ring.open(&s_store, sizeof(flog::TlmRec), s_store.capacityBytes() / slot);
  Serial.printf("[log] internal flash  %s  %lu/%lu records  session %lu\n", s_logOk ? "OK" : "OPEN FAILED",
                (unsigned long)s_ring.count(), (unsigned long)s_ring.capacity(), (unsigned long)s_ring.session());
}

// One page of an export so a slow link (Bluetooth) never blocks reception for long (same protocol as the WisBlock tracker).
static void logChunk(flog::Format f, uint32_t from, uint32_t cnt, Print& out) {
  if (!s_logOk) { out.println("{\"type\":\"err\",\"msg\":\"log unavailable\"}"); return; }
  static flog::Exporter* ex = nullptr;
  static flog::Format exFmt = flog::Format::Csv;
  char buf[512]; size_t n;
  if (from == 0 || !ex || exFmt != f) {
    drainLog();
    delete ex; ex = new flog::Exporter(f, "base"); exFmt = f;
    n = ex->header(buf, sizeof buf); out.write(buf, n);
  }
  uint32_t it = from, sent = 0; flog::TlmRec r;
  while (sent < cnt && s_ring.next(it, &r)) { n = ex->row(r, buf, sizeof buf); out.write(buf, n); sent++; }
  bool done = it >= s_ring.count();
  if (done) { n = ex->footer(buf, sizeof buf); out.write(buf, n); }
  out.printf("{\"type\":\"logchunk\",\"next\":%lu,\"total\":%lu,\"done\":%d}\n", (unsigned long)it, (unsigned long)s_ring.count(), done);
}
static void dumpLog(flog::Format f, Print& out) {
  uint32_t from = 0, total = s_logOk ? s_ring.count() : 0;
  do { logChunk(f, from, 200, out); from += 200; } while (s_logOk && from < total);
}

// ---------------- buzzer ----------------
static void beep(uint16_t hz, uint16_t ms) { if (s_set.beep) tone(BUZZER_PIN, hz, ms); }

// ---------------- alerts (BS-11) ----------------
enum AlertBits : uint8_t { AL_LOST = 1, AL_LANDED = 2, AL_LOWBAT = 4 };
static uint8_t s_alerts[kMaxTrackers] = {0};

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
    if (changed & AL_LOST) {
      snprintf(d, sizeof d, "no packets for %lus", (unsigned long)((now - e.lastRxMs) / 1000));
      emitAlert(e, "lost", cur & AL_LOST, d);
      if (!e.restored) { if (cur & AL_LOST) beep(1200, 400); else beep(3000, 80); }
    }
    if (changed & AL_LANDED) { emitAlert(e, "landed", cur & AL_LANDED, ""); if (cur & AL_LANDED) beep(2700, 600); }
    if (changed & AL_LOWBAT) { snprintf(d, sizeof d, "%.2fV", e.last.battV); emitAlert(e, "lowbat", cur & AL_LOWBAT, d); }
    if (changed) s_dirty = true;
    s_alerts[i] = cur;
  }
}

static void emitStats() {
  geo::Lla b; auto src = basePos.resolve(millis(), b);
  bool have = src != nav::PosSource::None;
  outf("{\"type\":\"stats\",\"board\":\"%s\",\"bad_tag\":%lu,\"replay\":%lu,\"other\":%lu,\"full\":%lu,"
       "\"bsrc\":\"%s\",\"bmode\":\"%s\",\"base_lat\":%.7f,\"base_lon\":%.7f,\"base_alt\":%.1f,"
       "\"base_sats\":%lu,\"units\":\"%s\",\"bat\":%.2f,\"key_fp\":\"%s\",\"log_n\":%lu,\"log_cap\":%lu,\"unix\":%lu,"
       "\"ble\":\"%s\",\"base_hdop\":%.1f,\"base_fix_age_ms\":%lu,\"gps_chars\":%lu,\"gps_bad\":%lu,\"base_in_view\":%d}",
       BOARD_NAME, (unsigned long)cntBadTag, (unsigned long)cntReplay, (unsigned long)cntOther, (unsigned long)cntFull,
       nav::toString(src), nav::toString(basePos.mode()), have ? b.latDeg : 0.0, have ? b.lonDeg : 0.0,
       have ? b.altM : 0.0, (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
       nav::toString(s_ui.units), board::batteryVolts(), s_keyFp,
       (unsigned long)(s_logOk ? s_ring.count() : 0), (unsigned long)(s_logOk ? s_ring.capacity() : 0),
       (unsigned long)baseUnix(), ble::name(), gps.hdop.isValid() ? gps.hdop.hdop() : 99.9,
       (unsigned long)(gps.location.isValid() ? gps.location.age() : 0xFFFFFFFFu),
       (unsigned long)gps.charsProcessed(), (unsigned long)gps.failedChecksum(), satsInView());
  outEnd();
}

// ---------------- uplink (BS-10), identical timing to the T-Beam base ----------------
struct PendingCmd { bool active = false; proto::Command c; uint8_t tries = 0; uint32_t fireAtMs = 0, startedMs = 0, rxMs = 0; };
static PendingCmd s_cmd;
static uint16_t s_cmdSeq = 0;
static constexpr uint8_t kMaxTries = 8;

static void emitCmdStatus(const char* status, uint16_t id) {
  outf("{\"type\":\"cmd\",\"id\":\"%04X\",\"cmd\":\"%s\",\"seq\":%u,\"status\":\"%s\",\"tries\":%u}",
       id, proto::toString(s_cmd.c.cmd), s_cmd.c.seq, status, s_cmd.tries);
  outEnd();
  snprintf(s_ui.cmdStatus, sizeof s_ui.cmdStatus, "%04X %s: %s", id, proto::toString(s_cmd.c.cmd), status);
  if (strcmp(status, "sent")) { s_dirty = true; }
}
static bool queueCommand(uint16_t target, proto::Cmd cmd, uint32_t arg) {
  if (s_cmd.active) return false;
  s_cmd = PendingCmd();
  s_cmd.active = true; s_cmd.c.targetId = target; s_cmd.c.cmd = cmd; s_cmd.c.arg = arg; s_cmd.c.seq = ++s_cmdSeq;
  s_cmd.startedMs = millis();
  emitCmdStatus("queued", target);
  return true;
}
// Fire into the uplink window of the frame this tracker's packet arrived in (see src/base/main.cpp for the numbers).
static void scheduleUplink(const proto::Telemetry& t, uint32_t rxMs) {
  if (!s_cmd.active || (s_cmd.c.targetId != t.trackerId && s_cmd.c.targetId != 0xFFFF) || s_cmd.fireAtMs) return;
  constexpr uint32_t kTrackerTxLatencyMs = 20;
  uint32_t trackerTx = t.slot * 110 + 10 + kTrackerTxLatencyMs;
  uint32_t airtime = (uint32_t)radio_link::airtimeMs(proto::kTelemetryLen);
  uint32_t uplinkAt = 440 + 12;
  uint32_t delay = uplinkAt > trackerTx + airtime ? uplinkAt - (trackerTx + airtime) : 5;
  s_cmd.fireAtMs = rxMs + delay; s_cmd.rxMs = rxMs;
}
static void serviceUplink() {
  if (!s_cmd.active) return;
  if (millis() - s_cmd.startedMs > 20000) { emitCmdStatus("timeout", s_cmd.c.targetId); s_cmd.active = false; beep(600, 300); return; }
  if (!s_cmd.fireAtMs || (int32_t)(millis() - s_cmd.fireAtMs) < 0) return;
  uint8_t b[proto::kCmdLen]; proto::encodeCommand(s_cmd.c, key, b);
  ledOn(LED_BLUE);
  radio_link::transmit(b, sizeof b);                    // returns to RX
  ledOff(LED_BLUE);
  s_cmd.tries++; s_cmd.fireAtMs = 0;
  emitCmdStatus("sent", s_cmd.c.targetId);
  if (s_cmd.tries >= kMaxTries) { emitCmdStatus("no_ack", s_cmd.c.targetId); s_cmd.active = false; beep(600, 300); }
}
static bool handleAck(const radio_link::RxPacket& p) {
  proto::Ack a;
  if (proto::decodeAck(p.data, p.len, key, a) != proto::DecodeResult::Ok) return false;
  if (s_cmd.active && a.cmdSeq == s_cmd.c.seq) {
    emitCmdStatus(a.result == 0 ? "acked" : a.result == 2 ? "refused_flight" : "failed", a.trackerId);
    s_cmd.active = false;
    beep(a.result == 0 ? 3000 : 600, a.result == 0 ? 120 : 300);
  }
  return true;
}

// ---------------- radio + GPS: also called from the e-paper busy-wait, so nothing is missed during a refresh ----------------
static uint32_t s_lastAnyRxMs = 0, s_lastRadioKickMs = 0, s_ledOffAt = 0;
static bool s_moving = false;
static uint32_t s_gpsLastPollUs = 0, s_gpsMaxGapMs = 0, s_nmeaUntil = 0;

static void saveSettings();
static void surveyEpoch() {
  bool done = s_survey.add(gps.location.lat(), gps.location.lng(), gps.altitude.isValid() ? gps.altitude.meters() : 0.0,
                           gps.satellites.isValid() ? gps.satellites.value() : 0, gps.hdop.isValid() ? gps.hdop.hdop() : 99.9f,
                           gstHacc(), millis());
  if (!done) return;
  if (!s_survey.ok(kSurveyMinEpochs)) {
    snprintf(s_surveyMsg, sizeof s_surveyMsg, "failed: %lu good epochs (need %lu)", (unsigned long)s_survey.used(), (unsigned long)kSurveyMinEpochs);
    Serial.printf("[survey] %s\n", s_surveyMsg); return;
  }
  basePos.setFixed(s_survey.lat(), s_survey.lon(), s_survey.alt());
  basePos.setMode(nav::PosMode::FixedOnly);
  saveSettings();
  snprintf(s_surveyMsg, sizeof s_surveyMsg, "saved: %lu epochs, scatter %.1f m H / %.1f m V", (unsigned long)s_survey.used(), s_survey.sigmaH(), s_survey.sigmaV());
  Serial.printf("[survey] %s  %.7f,%.7f,%.1f\n", s_surveyMsg, s_survey.lat(), s_survey.lon(), s_survey.alt());
  s_dirty = true;
}

static void pollGps() {
  uint32_t nowUs = micros();
  if (s_gpsLastPollUs) { uint32_t g = (nowUs - s_gpsLastPollUs) / 1000; if (g > s_gpsMaxGapMs) s_gpsMaxGapMs = g; }
  s_gpsLastPollUs = nowUs;
  if (Serial1.available()) s_gpsLastByteMs = millis();
  while (Serial1.available()) {
    char ch = Serial1.read();
    if (s_nmeaUntil) { if ((int32_t)(millis() - s_nmeaUntil) < 0) Serial.write(ch); else s_nmeaUntil = 0; }
    s_sky.setClock(millis()); s_sky.feed(ch);
    if (gps.encode(ch) && gps.location.isUpdated() && gps.location.isValid())
    {
      basePos.updateGps(gps.location.lat(), gps.location.lng(), gps.altitude.isValid() ? gps.altitude.meters() : 0.0, millis());
      if (s_survey.running()) surveyEpoch();
    }
  }
  // GPS course is only meaningful while moving; hysteresis so the turn arrow doesn't flicker on and off.
  bool fresh = gps.speed.isValid() && gps.speed.age() < 3000 && gps.course.isValid();
  float v = fresh ? gps.speed.mps() : 0;
  bool m = s_moving ? v > 0.6f : v > 1.2f;
  if (m != s_moving) { s_moving = m; s_dirty = true; }
}

static void pollRadio() {
  constexpr uint32_t kRxDeadMs = 30000;   // same receiver watchdog as the T-Beam base
  if (s_lastAnyRxMs && millis() - s_lastAnyRxMs > kRxDeadMs && millis() - s_lastRadioKickMs > kRxDeadMs) {
    s_lastRadioKickMs = millis();
    bool ok = radio_link::restart();
    Serial.printf("[radio] no packets for %lus - receiver re-initialised (%s)\n", (unsigned long)((millis() - s_lastAnyRxMs) / 1000), ok ? "ok" : "FAILED");
  }
  radio_link::RxPacket p;
  if (!radio_link::poll(p)) return;
  s_lastAnyRxMs = millis();
  if (handleAck(p)) return;
  proto::Telemetry t;
  auto r = proto::decodeTelemetry(p.data, p.len, key, t);
  if (r == proto::DecodeResult::BadTag) { cntBadTag++; return; }
  if (r != proto::DecodeResult::Ok) { cntOther++; return; }
  TrackerEntry* e = findOrAdd(t.trackerId);
  if (!e) { cntFull++; return; }
  if (!e->guard.acceptOrResync(t.seq, !e->lastRxMs || millis() - e->lastRxMs > kStaleMs)) { cntReplay++; return; }
  if (!e->guard.resynced() && e->rxCount) e->lost += e->guard.lastGap();
  bool wasLost = !e->rxCount || millis() - e->lastRxMs > kStaleMs;
  e->last = t; e->rxCount++; e->lastRxMs = millis(); e->rssi = p.rssi; e->snr = p.snr; e->restored = false;
  scheduleUplink(t, p.atMs);
  ledOn(LED_GREEN); s_ledOffAt = millis() + 40;          // RX blink, turned off in loop()
  if (s_logOk && !s_logPaused) queueLog(toRec(t, p.rssi, p.snr));
  if (t.fix3d) s_lkpDirty = true;
  emitJson(*e);
  if (e == selectedEntry() || s_ui.page == ui::Page::List) s_dirty = true;
  if (wasLost) s_urgent = true;
}

static void pollInputs();
static void pollConsoles();
extern uint32_t g_drawLastMs, g_drawMaxMs;

// Everything time-critical. Re-entrancy guard: the busy callback must not recurse into a redraw.
static void service() {
  if (s_inService) return;
  s_inService = true;
  pollRadio();
  serviceUplink();
  pollGps();
  s_inService = false;
}
static void epdBusy(const void*) { service(); }

// ---------------- console (USB serial + Bluetooth) ----------------
static void err(const char* m) { outf("{\"type\":\"err\",\"msg\":\"%s\"}", m); outEnd(); }

static volatile uint32_t s_touchEdges = 0;   // diagnostics: every level change on the touch pad pin
static void onTouchEdge() { s_touchEdges++; }
// Touch-pad watchdog. The pad output once stuck LOW ("pressed") until a reflash (2026-12-09): the backlight and
// menu stopped working. Nobody holds the pad for 10 s, so a LOW that long is treated as stuck: the pin is
// re-initialised (input off, then pull-up back on) and the press that ends it is not delivered as a tap.
static constexpr uint32_t kTouchStuckMs = 10000;
static uint32_t s_touchRecoveries = 0, s_touchLastRecoverMs = 0;
static void touchReinit() {
  detachInterrupt(digitalPinToInterrupt(TOUCH_PIN));
  pinMode(TOUCH_PIN, INPUT_PULLDOWN); delay(2);
  pinMode(TOUCH_PIN, INPUT_PULLUP); delay(2);
  attachInterrupt(digitalPinToInterrupt(TOUCH_PIN), onTouchEdge, CHANGE);
  s_touchRecoveries++; s_touchLastRecoverMs = millis();
  Serial.printf("[touch] pad stuck LOW for %lu s: re-initialised (%lu so far), now reads %d\n",
                (unsigned long)(kTouchStuckMs / 1000), (unsigned long)s_touchRecoveries, digitalRead(TOUCH_PIN));
}

static void handleCommand(String c, Print& out, bool fromUsb) {
  c.trim();
  if (!c.length()) return;
  String arg; int sp = c.indexOf(' ');
  String cmd = sp < 0 ? c : c.substring(0, sp);
  if (sp >= 0) { arg = c.substring(sp + 1); arg.trim(); }
  cmd.toLowerCase();
  s_dirty = s_urgent = true;

  if (cmd == "help") {
    outf("%s", "{\"type\":\"help\",\"cmds\":[\"pos <lat> <lon> [alt_m]\",\"pos here\",\"pos clear\",\"pos survey [min]|stop\",\"pos status\",\"mode auto|gps|fixed\","
               "\"units imperial|metric\",\"page nav|list|cmd|status\",\"next\",\"cmd <id> wifi|rearm|poweroff\","
               "\"trackers clear|stale\",\"lkp clear\",\"key <hex>|reset\",\"gps\",\"stats\",\"log [clear|csv|kml|gpx]\","
               "\"logx <csv|kml|gpx> <from> <n>\",\"rot 0-3\",\"beep on|off\",\"light on|off\",\"ble on|off|pin|forget\",\"poweroff\",\"reboot\"]}");
    outEnd();
  } else if (cmd == "pos" && (arg == "survey" || arg.startsWith("survey "))) {
    // pos survey [minutes]: average good fixes, then save as the fixed position (mode fixed)
    long mins = arg.length() > 7 ? arg.substring(7).toInt() : kSurveyDefaultS / 60;
    if (arg.substring(7) == "stop") { s_survey.stop(); snprintf(s_surveyMsg, sizeof s_surveyMsg, "stopped"); }
    else { s_survey.start((uint32_t)constrain(mins, 1L, 60L) * 60, millis()); snprintf(s_surveyMsg, sizeof s_surveyMsg, "running"); }
    outf("{\"type\":\"survey\",\"running\":%d,\"msg\":\"%s\",\"duration_s\":%lu}", s_survey.running(), s_surveyMsg,
         (unsigned long)s_survey.durationS()); outEnd();
  } else if (cmd == "pos" && arg == "status") {
    auto f = basePos.fixed();
    outf("{\"type\":\"survey\",\"running\":%d,\"msg\":\"%s\",\"elapsed_s\":%lu,\"duration_s\":%lu,\"epochs\":%lu,\"used\":%lu,"
         "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f,\"sigma_h\":%.1f,\"sigma_v\":%.1f,\"fixed\":%s,\"mode\":\"%s\",\"flat\":%.7f,\"flon\":%.7f,\"falt\":%.1f}",
         s_survey.running(), s_surveyMsg, (unsigned long)s_survey.elapsedS(millis()), (unsigned long)s_survey.durationS(),
         (unsigned long)s_survey.seen(), (unsigned long)s_survey.used(), s_survey.lat(), s_survey.lon(), s_survey.alt(),
         s_survey.sigmaH(), s_survey.sigmaV(), basePos.hasFixed() ? "true" : "false", nav::toString(basePos.mode()), f.latDeg, f.lonDeg, f.altM);
    outEnd();
  } else if (cmd == "pos") {
    double la, lo, al;
    if (arg == "clear") basePos.clearFixed();
    else if (arg == "here") {
      if (!basePos.hasGps()) { err("no GPS fix to copy"); return; }
      auto g = basePos.lastGps(); basePos.setFixed(g.latDeg, g.lonDeg, g.altM);
    } else if (nav::parseLatLonAlt(arg.c_str(), la, lo, al)) basePos.setFixed(la, lo, al);
    else { err("usage: pos <lat> <lon> [alt_m] | here | clear"); return; }
    saveSettings();
    auto f = basePos.fixed();
    outf("{\"type\":\"ok\",\"fixed\":%s,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f}", basePos.hasFixed() ? "true" : "false", f.latDeg, f.lonDeg, f.altM); outEnd();
  } else if (cmd == "mode") {
    nav::PosMode m;
    if (!nav::parseMode(arg.c_str(), m)) { err("mode auto|gps|fixed"); return; }
    basePos.setMode(m); saveSettings();
    outf("{\"type\":\"ok\",\"mode\":\"%s\"}", nav::toString(m)); outEnd();
  } else if (cmd == "units") {
    nav::Units u;
    if (!nav::parseUnits(arg.c_str(), u)) { err("units imperial|metric"); return; }
    s_ui.units = u; saveSettings();
    outf("{\"type\":\"ok\",\"units\":\"%s\"}", nav::toString(u)); outEnd();
  } else if (cmd == "page") {
    arg.toLowerCase();
    s_ui.page = arg == "list" ? ui::Page::List : arg == "cmd" ? ui::Page::Cmd : arg == "status" ? ui::Page::Status : ui::Page::Nav;
    outf("{\"type\":\"ok\",\"page\":%u}", (unsigned)s_ui.page); outEnd();
  } else if (cmd == "next") {
    int n = usedCount(); if (n) selected = (selected + 1) % n;
    outf("{\"type\":\"ok\",\"selected\":%d}", selected); outEnd();
  } else if (cmd == "key") {
    if (arg == "reset") netkey::resetToBuildDefault(key);
    else if (arg.length() && !netkey::set(arg.c_str(), key)) { err("key: 32 hex chars | reset"); return; }
    netkey::fingerprint(key, s_keyFp);
    outf("{\"type\":\"ok\",\"key_fp\":\"%s\"}", s_keyFp); outEnd();
  } else if (cmd == "cmd") {
    int sp2 = arg.indexOf(' ');
    String ids = sp2 < 0 ? arg : arg.substring(0, sp2), what = sp2 < 0 ? "" : arg.substring(sp2 + 1);
    what.trim();
    long id = strtol(ids.c_str(), nullptr, 16);
    proto::Cmd pc;
    if (id <= 0 || id > 0xFFFF || !proto::parseCmd(what.c_str(), pc)) { err("cmd <id hex> wifi|rearm|poweroff"); return; }
    if (!queueCommand((uint16_t)id, pc, 0)) err("a command is already in progress");
  } else if (cmd == "gps" && arg == "setup") {      // re-send the L76K configuration
    l76kSetup(); outf("%s", "{\"type\":\"ok\",\"gps\":\"setup sent\"}"); outEnd(); return;
  } else if (cmd == "gps" && arg == "raw") {        // raw NMEA passthrough to USB for 10 s
    s_nmeaUntil = millis() + 10000;
    return;
  } else if (cmd == "gps") {
    outf("{\"type\":\"gps\",\"chars\":%lu,\"passed_cksum\":%lu,\"failed_cksum\":%lu,\"loc_valid\":%d,\"loc_age_ms\":%lu,"
         "\"sats\":%lu,\"hdop\":%.1f,\"speed\":%.1f,\"course\":%.0f,\"moving\":%d,\"lat\":%.7f,\"lon\":%.7f,\"max_gap_ms\":%lu,\"draw_last_ms\":%lu,\"draw_max_ms\":%lu,"
         "\"in_view\":%d,\"view_gps\":%d,\"view_bds\":%d,\"view_glo\":%d,\"fix_mode\":%d,\"pdop\":\"%s\"}",
         (unsigned long)gps.charsProcessed(), (unsigned long)gps.passedChecksum(), (unsigned long)gps.failedChecksum(),
         gps.location.isValid(), (unsigned long)gps.location.age(), (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
         gps.hdop.isValid() ? gps.hdop.hdop() : 99.9, gps.speed.mps(), gps.course.deg(), s_moving, gps.location.lat(), gps.location.lng(), (unsigned long)s_gpsMaxGapMs,
         (unsigned long)g_drawLastMs, (unsigned long)g_drawMaxMs,
         satsInView(), gsvCount(gsvGp), max(gsvCount(gsvBd), gsvCount(gsvGb)), gsvCount(gsvGl),
         gsaFix.isValid() ? atoi(gsaFix.value()) : 0, gsaPdop.isValid() ? gsaPdop.value() : "");
    if (arg == "reset") { s_gpsMaxGapMs = 0; g_drawMaxMs = 0; }
    // GPS time and the sky view, appended to the same JSON object (s_out holds 1024 B: cap the list).
    s_outLen--;
    outf(",\"hacc_m\":%.1f,\"alt\":%.1f,\"time_valid\":%d,\"time\":\"%02u:%02u:%02u\",\"sv\":[", gstHacc(),
         gps.altitude.isValid() ? gps.altitude.meters() : 0.0, gps.time.isValid() && gps.time.age() < 5000,
         gps.time.hour(), gps.time.minute(), gps.time.second());
    { nav::SkySat sv[24]; int n = s_sky.list(sv, 24, millis());
      for (int i = 0; i < n && s_outLen < sizeof(s_out) - 24; i++)
        outf("%s[\"%c%u\",%u,%d,%d]", i ? "," : "", sv[i].sys, sv[i].prn, sv[i].cno, sv[i].el, sv[i].used); }
    outf("]}");
    outEnd();
  } else if (cmd == "stats") {
    emitStats();
    for (auto& e : trackers) if (e.used) emitJson(e);
  } else if (cmd == "log") {
    if (arg == "clear") { s_logQn = 0; if (s_logOk) s_ring.clear(); }
    else if (arg == "pause" || arg == "resume") s_logPaused = arg == "pause";
    else if (arg == "csv") { dumpLog(flog::Format::Csv, out); return; }
    else if (arg == "kml") { dumpLog(flog::Format::Kml, out); return; }
    else if (arg == "gpx") { dumpLog(flog::Format::Gpx, out); return; }
    outf("{\"type\":\"log\",\"ok\":%d,\"count\":%lu,\"capacity\":%lu,\"session\":%lu,\"queued\":%u,\"dropped\":%lu,\"paused\":%d,\"drains\":%lu,\"drain_last_ms\":%lu,\"drain_max_ms\":%lu}", s_logOk,
         (unsigned long)(s_logOk ? s_ring.count() : 0), (unsigned long)(s_logOk ? s_ring.capacity() : 0),
         (unsigned long)(s_logOk ? s_ring.session() : 0), s_logQn, (unsigned long)s_logQDropped, s_logPaused,
         (unsigned long)s_drainN, (unsigned long)s_drainLastMs, (unsigned long)s_drainMaxMs); outEnd();
  } else if (cmd == "logx") {
    char f[4] = ""; unsigned long from = 0, cnt = 0;
    if (sscanf(arg.c_str(), "%3s %lu %lu", f, &from, &cnt) != 3 || cnt == 0 || cnt > 200) { err("logx <csv|kml|gpx> <from> <1-200>"); return; }
    logChunk(!strcmp(f, "kml") ? flog::Format::Kml : !strcmp(f, "gpx") ? flog::Format::Gpx : flog::Format::Csv, from, cnt, out);
  } else if (cmd == "trackers" && (arg == "clear" || arg == "stale")) {
    int n = 0;
    for (int i = 0; i < kMaxTrackers; i++) {
      auto& e = trackers[i];
      if (!e.used) continue;
      bool stale = !e.lastRxMs || millis() - e.lastRxMs > kStaleMs;
      if (arg == "clear" || stale) { e = TrackerEntry(); s_alerts[i] = 0; n++; }
    }
    selected = 0;
    outf("{\"type\":\"trackers\",\"cleared\":%d,\"mode\":\"%s\"}", n, arg.c_str()); outEnd();
  } else if (cmd == "lkp" && arg == "clear") {
    KvStore kv; kv.begin("lkp", false); kv.remove("all"); kv.end();
    outf("%s", "{\"type\":\"ok\",\"lkp\":\"cleared\"}"); outEnd();
  } else if (cmd == "rot") {
    s_set.rot = arg.toInt() & 3; saveSettings(); ui::setRotation(s_set.rot);
    outf("{\"type\":\"ok\",\"rot\":%u}", s_set.rot); outEnd();
  } else if (cmd == "beep") {
    s_set.beep = arg != "off"; saveSettings();
    outf("{\"type\":\"ok\",\"beep\":%u}", s_set.beep); outEnd(); beep(2700, 80);
  } else if (cmd == "io") {               // raw input levels (1 = released for these active-LOW inputs)
    outf("{\"type\":\"io\",\"button1\":%d,\"button2\":%d,\"touch\":%d,\"touch_edges\":%lu,\"light\":%d,\"drv_en\":%d,"
         "\"touch_recoveries\":%lu,\"touch_last_recover_s\":%ld}",
         digitalRead(BUTTON_PIN), digitalRead(BUTTON2_PIN), digitalRead(TOUCH_PIN), (unsigned long)s_touchEdges, digitalRead(EPD_BL),
         digitalRead(PIN_DRV_EN), (unsigned long)s_touchRecoveries,
         s_touchRecoveries ? (long)((millis() - s_touchLastRecoverMs) / 1000) : -1L); outEnd();
    if (arg == "reset") s_touchEdges = 0;
    // diagnostics: io pull up|down|none re-configures the touch pad input
    else if (arg == "drv on" || arg == "drv off") { digitalWrite(PIN_DRV_EN, arg == "drv on" ? HIGH : LOW); s_touchEdges = 0; }
    else if (arg.startsWith("pull ")) {
      String m = arg.substring(5);
      detachInterrupt(digitalPinToInterrupt(TOUCH_PIN));
      pinMode(TOUCH_PIN, m == "down" ? INPUT_PULLDOWN : m == "none" ? INPUT : INPUT_PULLUP);
      attachInterrupt(digitalPinToInterrupt(TOUCH_PIN), onTouchEdge, CHANGE);
      s_touchEdges = 0;
    }
  } else if (cmd == "light") {
    s_set.light = arg == "on"; digitalWrite(EPD_BL, s_set.light ? HIGH : LOW);
    outf("{\"type\":\"ok\",\"light\":%u}", s_set.light); outEnd();
  } else if (cmd == "ble") {
    if (arg == "on") ble::advertise(true);
    else if (arg == "off" && fromUsb) ble::advertise(false);
    else if (arg == "forget" && fromUsb) ble::forget();
    else if (arg == "pin" && fromUsb) { outf("{\"type\":\"ble\",\"pin\":\"%s\"}", ble::pin()); outEnd(); return; }
    outf("{\"type\":\"ble\",\"name\":\"%s\",\"adv\":%d,\"conn\":%d}", ble::name(), ble::advertising(), ble::connected()); outEnd();
  } else if (cmd == "poweroff") {
    extern void powerOffNow(); powerOffNow();
  } else if (cmd == "reboot" && fromUsb) {
    drainLog();
    Serial.flush(); delay(100); NVIC_SystemReset();
  } else err("unknown command, try help");
}

static String s_usbLine, s_bleBuf;
static void pollConsoles() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(s_usbLine, Serial, true); s_usbLine = ""; }
    else if (s_usbLine.length() < 120) s_usbLine += ch;
  }
  String line;
  if (ble::readLine(s_bleBuf, line)) handleCommand(line, ble::stream(), false);
}

// ---------------- power off ----------------
void powerOffNow() {
  Serial.println("[power] off: flushing log, System OFF (press BUTTON1 to wake)");
  drainLog();
  if (s_lkpDirty) saveLkp();
  radio_link::standby();
  ble::advertise(false);
  ui::drawOff();
  Serial.flush(); delay(100);
  board::powerOff();                     // never returns
}

// ---------------- buttons ----------------
static constexpr proto::Cmd kCmdMap[ui::kCmdOptions] = {proto::Cmd::WifiOn, proto::Cmd::Rearm, proto::Cmd::PowerOff};
static uint32_t s_confirmAt = 0;

static void onShort() {
  if (s_ui.page == ui::Page::Cmd) { s_ui.cmdOpt = (s_ui.cmdOpt + 1) % ui::kCmdOptions; s_ui.cmdConfirm = false; }
  else { int n = usedCount(); if (n) selected = (selected + 1) % n; }
}
static void onLong() {
  s_ui.page = (ui::Page)(((uint8_t)s_ui.page + 1) % (uint8_t)ui::Page::Count);
  s_ui.cmdConfirm = false;
}
static void onTouch() {
  switch (s_ui.page) {
    case ui::Page::Cmd: {
      TrackerEntry* e = selectedEntry();
      if (!e) break;
      if (!s_ui.cmdConfirm) { s_ui.cmdConfirm = true; s_confirmAt = millis(); break; }
      s_ui.cmdConfirm = false;
      if (!queueCommand(e->last.trackerId, kCmdMap[s_ui.cmdOpt], 0)) snprintf(s_ui.cmdStatus, sizeof s_ui.cmdStatus, "busy: wait for the last command");
      break;
    }
    case ui::Page::Status: ble::advertise(true); break;
    default: s_set.light = !s_set.light; digitalWrite(EPD_BL, s_set.light ? HIGH : LOW); break;
  }
}

static void pollInputs() {
  static bool prev = true, longFired = false, tPrev = true;
  static uint32_t downAt = 0, tDownAt = 0;
  uint32_t now = millis();
  bool cur = digitalRead(BUTTON_PIN);    // active LOW
  if (!cur && prev) { downAt = now; longFired = false; }
  if (!cur && now - downAt > kOffPressMs) powerOffNow();
  if (!cur && !longFired && now - downAt > kLongPressMs) { longFired = true; onLong(); s_dirty = s_urgent = true; }
  if (cur && !prev && !longFired && now - downAt > 30) { onShort(); s_dirty = s_urgent = true; }
  prev = cur;
  bool t = digitalRead(TOUCH_PIN);       // active LOW
  static bool tStuck = false;
  if (!t && tPrev) tDownAt = now;
  if (!t && now - tDownAt > kTouchStuckMs) {       // stuck: re-initialise, retry every 10 s while it stays LOW
    touchReinit(); tStuck = true; tDownAt = now;
  }
  if (t && !tPrev && !tStuck && now - tDownAt > 30) { onTouch(); s_dirty = s_urgent = true; }
  if (t) tStuck = false;
  tPrev = t;
  if (s_ui.cmdConfirm && now - s_confirmAt > 5000) { s_ui.cmdConfirm = false; s_dirty = s_urgent = true; }
}

// ---------------- display model + refresh policy ----------------
static void buildModel() {
  uint32_t now = millis();
  int n = 0;
  for (auto& e : trackers) {
    if (!e.used || n >= kMaxTrackers) continue;
    ui::Trk& u = s_ui.trk[n++];
    u = ui::Trk();
    u.id = e.last.trackerId; u.fix = e.last.fix3d; u.sats = e.last.sats; u.state = (uint8_t)e.last.state;
    u.ageMs = now - e.lastRxMs; u.rssi = e.rssi; u.battV = e.last.battV; u.restored = e.restored;
    u.climb = proto::derivedClimb(e.last);
    geo::Look lk;
    if ((u.look = lookTo(e, now, lk))) {
      u.az = lk.azimuthDeg; u.el = lk.elevationDeg; u.slantM = lk.slantM; u.groundM = lk.groundM; u.upM = lk.enu.u;
    }
  }
  s_ui.n = n;
  if (selected >= n) selected = 0;
  s_ui.sel = selected;
  geo::Lla b; s_ui.src = basePos.resolve(now, b);
  s_ui.mode = basePos.mode();
  if (s_ui.src != nav::PosSource::None) { s_ui.lat = b.latDeg; s_ui.lon = b.lonDeg; s_ui.alt = b.altM; }
  s_ui.sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  s_ui.moving = s_moving; s_ui.courseDeg = gps.course.deg();
  static float bat = 0; static uint32_t batAt = 0;
  if (!batAt || now - batAt > 10000) { batAt = now; bat = board::batteryVolts(); }
  s_ui.battV = bat; s_ui.usb = board::pmuStatus().vbusMv > 0;
  s_ui.bleName = ble::name(); s_ui.blePin = ble::pin(); s_ui.bleAdv = ble::advertising(); s_ui.bleConn = ble::connected();
  s_ui.keyFp = s_keyFp;
  s_ui.logN = s_logOk ? s_ring.count() : 0; s_ui.logCap = s_logOk ? s_ring.capacity() : 0;
  s_ui.badTag = cntBadTag; s_ui.replay = cntReplay;
}

// Partial refresh (~0.5 s) on change, at most every 1.5 s (immediately after a button press); a periodic
// redraw keeps ages current; a full refresh every 40 partials (or 10 min) clears e-paper ghosting.
uint32_t g_drawLastMs = 0, g_drawMaxMs = 0;
static void updateDisplay() {
  static uint32_t lastMs = 0, lastFullMs = 0;
  static uint16_t partials = 0;
  uint32_t now = millis();
  // An uplink is scheduled into this frame's 60 ms window: don't spend tens of ms rendering right now.
  if (s_cmd.active && s_cmd.fireAtMs) return;
  bool periodic = now - lastMs > (s_ui.page == ui::Page::Status ? 30000u : 10000u);
  if (!periodic && !(s_dirty && (s_urgent || now - lastMs > 1500))) return;
  bool full = partials >= 40 || now - lastFullMs > 600000;
  s_dirty = s_urgent = false;
  buildModel();
  uint32_t t0 = millis();
  ui::draw(s_ui, full);
  lastMs = millis();
  g_drawLastMs = lastMs - t0; if (g_drawLastMs > g_drawMaxMs) g_drawMaxMs = g_drawLastMs;
  if (full) { partials = 0; lastFullMs = lastMs; } else partials++;
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
  board::beginPower();
  Serial.printf("\n### Base station fw (%s handheld) ###\n", BOARD_NAME);
  board::printPowerRails(Serial);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(TOUCH_PIN, INPUT_PULLUP);
  pinMode(BUTTON2_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TOUCH_PIN), onTouchEdge, CHANGE);
  s_baseId = (uint16_t)(NRF_FICR->DEVICEID[0] ^ (NRF_FICR->DEVICEID[0] >> 16));
  s_cmdSeq = (uint16_t)(NRF_FICR->DEVICEID[1] ^ micros());
  loadSettings();
  digitalWrite(EPD_BL, s_set.light ? HIGH : LOW);
  ui::begin(epdBusy, s_set.rot);
  ui::splash("Tracker base", "T-Echo Plus - starting");

  Serial1.begin(GPS_BAUD_DEFAULT);       // L76K NMEA on the variant's Serial1 pins
  delay(100); l76kSetup();
  if (!basePos.hasFixed()) { s_survey.start(kSurveyDefaultS, millis()); snprintf(s_surveyMsg, sizeof s_surveyMsg, "running (auto at boot)"); }
  netkey::load(key);
  netkey::fingerprint(key, s_keyFp);
  Serial.printf("Network key fingerprint: %s\n", s_keyFp);
  radio_link::Settings rs;
  bool ok = radio_link::begin(rs);
  Serial.printf("Radio: %s  %.1f MHz SF%u BW%.0f  airtime(44B)=%.1f ms (err %d)\n", ok ? "OK" : "FAIL", rs.freqMHz, rs.sf,
                rs.bwKHz, radio_link::airtimeMs(proto::kTelemetryLen), radio_link::lastError());
  if (!ok) ledOn(LED_RED);
  radio_link::startListening();
  beginLog();
  loadLkp();
  ble::begin("base", s_baseId, key, "TrackerBase");
  Serial.printf("[ble] %s passkey %s (also on the STATUS page)\n", ble::name(), ble::pin());
  emitStats();
  for (auto& e : trackers) if (e.used && e.restored) emitJson(e);
  s_dirty = s_urgent = true;
  updateDisplay();
}

void loop() {
  service();
  pollInputs();
  pollConsoles();
  ble::loop();
  static uint32_t lastStatsMs = 0, lastAlertMs = 0;
  if (millis() - lastStatsMs > 10000) { lastStatsMs = millis(); emitStats(); }
  if (millis() - lastAlertMs > 1000) { lastAlertMs = millis(); checkAlerts(); }
  // Batch write: after kLogBatchMs, wait for >= 40 ms of GPS silence (between NMEA bursts); force it when the queue is full.
  if (s_logQn && (s_logQn >= kLogQ - 2 ||
                  (millis() - s_logQSince > kLogBatchMs && millis() - s_gpsLastByteMs > 40 && !Serial1.available())))
    drainLog();
  if (s_lkpDirty && millis() - s_lkpSavedMs > 30000) { s_lkpSavedMs = millis(); s_lkpDirty = false; saveLkp(); }
  if (s_ledOffAt && (int32_t)(millis() - s_ledOffAt) >= 0) { s_ledOffAt = 0; ledOff(LED_GREEN); }
  updateDisplay();
}
