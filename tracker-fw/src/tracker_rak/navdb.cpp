#include "navdb.h"
#include <InternalFileSystem.h>
#include "flash/flash_nrf5x.h"
#include "dbd.h"

extern "C" uint32_t __etext, __data_start__, __data_end__;

namespace navdb {

using ubx::dbd::Header;
static constexpr uint32_t kPage = 4096, kSlotPages = 3, kSlotBytes = kPage * kSlotPages;
static constexpr uint32_t kSlot[2] = {0x78000, 0x7B000};
static constexpr uint32_t kRestoreAckMs = 400;     // per frame: ~170 B take ~180 ms at 9600 baud, then the ACK

static ubx::Port* s_g = nullptr;
static bool s_ok = false;                          // region usable (firmware image ends below it)
static int s_active = -1;                          // slot holding the newest valid image
static Header s_hdr{};                             // its header

static uint8_t s_img[kSlotBytes] __attribute__((aligned(4)));   // capture buffer: header + frames
enum class St : uint8_t { Idle, Capture, Write, Restore };
static St s_st = St::Idle;
static Meta s_meta{};
static uint32_t s_t0 = 0, s_bad0 = 0;
static int s_wrSlot = -1, s_wrPage = -1;
static uint32_t s_rdOff = 0, s_sentAt = 0, s_acks0 = 0;
// diagnostics
static uint32_t s_saves = 0, s_saveFails = 0, s_lastDumpMs = 0, s_lastWriteMs = 0;
static uint32_t s_rsSent = 0, s_rsAcked = 0, s_rsTimeouts = 0, s_rsMs = 0, s_rsFrames = 0;
static uint32_t s_ok0 = 0;
static char s_lastErr[40] = "";
static bool s_endByAck = false;

static bool validSlot(int i, Header& h) { return ubx::dbd::valid((const uint8_t*)kSlot[i], kSlotBytes, h); }

static void pick() {
  Header a{}, b{}; bool va = validSlot(0, a), vb = validSlot(1, b);
  s_active = va && vb ? ((int32_t)(b.seq - a.seq) > 0 ? 1 : 0) : va ? 0 : vb ? 1 : -1;
  if (s_active >= 0) s_hdr = s_active ? b : a;
}

void begin(ubx::Port& gnss) {
  s_g = &gnss;
  { uint8_t b[40]; gnss.cfg(ubx::kIdNavx5, b, ubx::cfgNavx5AckAiding(true, b)); }   // MGA-ACKs: restore flow control + end of dump
  uint32_t imageEnd = (uint32_t)&__etext + ((uint32_t)&__data_end__ - (uint32_t)&__data_start__);
  s_ok = imageEnd < kSlot[0];
  if (!s_ok) { Serial.printf("[navdb] firmware ends at 0x%lX, past 0x%lX: disabled\n", (unsigned long)imageEnd, (unsigned long)kSlot[0]); return; }
  pick();
  if (s_active < 0) Serial.println("[navdb] no saved GNSS database (cold start)");
  else Serial.printf("[navdb] slot %c: %lu frames, %lu B, saved at unix %lu\n", 'A' + s_active,
                     (unsigned long)s_hdr.frames, (unsigned long)s_hdr.len, (unsigned long)s_hdr.unixS);
}

// ---------------- restore ----------------
void startRestore() {
  if (!s_ok || !s_g || s_active < 0 || s_st != St::Idle) return;
  uint8_t b[40];
  if (s_hdr.lat_e7 || s_hdr.lon_e7) {          // last position, 50 km 1-sigma: only narrows the search
    s_g->send(ubx::kClsMga, ubx::kIdMgaIni, b, ubx::mgaIniPosLlh(s_hdr.lat_e7, s_hdr.lon_e7, s_hdr.alt_cm, 5000000, b));
  }
  s_rdOff = 0; s_sentAt = 0; s_rsSent = s_rsAcked = s_rsTimeouts = 0; s_rsFrames = s_hdr.frames;
  s_acks0 = s_g->mgaAcks(); s_ok0 = s_g->mgaAccepted(); s_t0 = millis();
  s_st = St::Restore;
}
bool restoring() { return s_st == St::Restore; }

static void restoreStep() {
  const uint8_t* d = (const uint8_t*)kSlot[s_active] + sizeof(Header);
  // previous frame answered (any MGA-ACK, accepted or not) or timed out -> next
  if (s_sentAt) {
    if (s_g->mgaAcks() > s_acks0) s_rsAcked++;
    else if (millis() - s_sentAt < kRestoreAckMs) return;
    else s_rsTimeouts++;
    s_acks0 = s_g->mgaAcks(); s_sentAt = 0;
  }
  uint16_t n = s_rdOff < s_hdr.len ? ubx::dbd::frameAt(d, s_hdr.len, s_rdOff) : 0;
  if (!n) {
    s_rsMs = millis() - s_t0; s_st = St::Idle;
    Serial.printf("[navdb] restored %lu/%lu frames (%lu accepted, %lu timeouts) in %lu ms\n", (unsigned long)s_rsSent,
                  (unsigned long)s_hdr.frames, (unsigned long)(s_g->mgaAccepted() - s_ok0), (unsigned long)s_rsTimeouts, (unsigned long)s_rsMs);
    return;
  }
  s_g->sendNoWait(d + s_rdOff, n);
  s_rdOff += n; s_rsSent++; s_sentAt = millis();
}

// ---------------- dump + write ----------------
bool startDump(const Meta& m) {
  if (!s_ok || !s_g || s_st != St::Idle) return false;
  s_meta = m;
  s_g->dbdCapture(s_img + sizeof(Header), kSlotBytes - sizeof(Header));
  s_bad0 = s_g->parser().badChecksums();
  s_g->send(ubx::kClsMga, ubx::kIdMgaDbd, nullptr, 0);
  s_t0 = millis(); s_st = St::Capture;
  return true;
}
bool busy() { return s_st == St::Capture || s_st == St::Write; }

static void fail(const char* why) {
  snprintf(s_lastErr, sizeof s_lastErr, "%s", why); s_saveFails++;
  Serial.printf("[navdb] save failed: %s (got %lu frames %lu B, end=%d count %lu, lost %lu, mga_acks %lu, bad ck +%lu)\n", why,
                (unsigned long)s_g->dbdFrames(), (unsigned long)s_g->dbdLen(), s_g->dbdEnded(), (unsigned long)s_g->dbdEndCount(),
                (unsigned long)s_g->dbdLost(), (unsigned long)s_g->mgaAcks(), (unsigned long)(s_g->parser().badChecksums() - s_bad0));
  s_g->dbdStop(); s_st = St::Idle;
}

// Capture finished? Validate and seal the image; returns true when ready to write.
static bool captureDone() {
  // End = MGA-ACK carrying the frame count; fallback = 1.5 s of silence after frames stopped coming.
  bool quiet = s_g->dbdFrames() && millis() - s_g->dbdLastMs() > 1500;
  if (!s_g->dbdEnded() && !quiet) { if (millis() - s_t0 > 15000) fail("no end of dump"); return false; }
  s_endByAck = s_g->dbdEnded();
  s_g->dbdStop();
  s_lastDumpMs = millis() - s_t0;
  if (s_g->dbdLost()) { fail("dump larger than slot"); return false; }
  if (s_endByAck && s_g->dbdFrames() != s_g->dbdEndCount()) { fail("frames lost (UART)"); return false; }
  if (!s_endByAck && s_g->parser().badChecksums() != s_bad0) { fail("corrupt frames during dump"); return false; }
  if (s_g->dbdFrames() == 0) { fail("receiver database empty"); return false; }
  Header h{};
  h.seq = (s_active >= 0 ? s_hdr.seq : 0) + 1;
  h.len = s_g->dbdLen(); h.frames = s_g->dbdFrames();
  h.unixS = s_meta.unixS; h.lat_e7 = s_meta.lat_e7; h.lon_e7 = s_meta.lon_e7; h.alt_cm = s_meta.alt_cm;
  ubx::dbd::seal(h, s_img + sizeof h);
  memcpy(s_img, &h, sizeof h);
  memset(s_img + sizeof h + h.len, 0xFF, kSlotBytes - sizeof h - h.len);
  s_wrSlot = s_active == 0 ? 1 : 0;               // never overwrite the good copy
  s_wrPage = kSlotPages - 1;                      // header page (0) last
  return true;
}

// One page erase+program (~90 ms CPU halt) under the InternalFS lock; flush so the page leaves the shared cache.
static void writePage(int slot, int page) {
  InternalFS._lockFS();
  flash_nrf5x_write(kSlot[slot] + page * kPage, s_img + page * kPage, kPage);
  flash_nrf5x_flush();
  InternalFS._unlockFS();
}

static void writeDone() {
  Header h;
  if (!validSlot(s_wrSlot, h)) { fail("read-back mismatch"); return; }
  s_active = s_wrSlot; s_hdr = h; s_saves++; s_lastWriteMs = millis() - s_t0; s_lastErr[0] = 0;
  Serial.printf("[navdb] saved %lu frames (%lu B) to slot %c, dump %lu ms\n", (unsigned long)h.frames,
                (unsigned long)h.len, 'A' + s_wrSlot, (unsigned long)s_lastDumpMs);
  s_st = St::Idle;
}

void loop(bool gap) {
  if (!s_ok || !s_g) return;
  switch (s_st) {
    case St::Idle: break;
    case St::Restore: restoreStep(); break;
    case St::Capture: if (captureDone()) s_st = St::Write; break;
    case St::Write:
      if (!gap) break;
      writePage(s_wrSlot, s_wrPage);
      if (--s_wrPage < 0) writeDone();
      break;
  }
}

bool saveNow(const Meta& m, uint32_t timeoutMs) {
  if (!s_ok || !s_g) return false;
  if (s_st == St::Restore) s_st = St::Idle;
  if (s_st == St::Idle && !startDump(m)) return false;
  uint32_t t = millis();
  while (s_st == St::Capture && millis() - t < timeoutMs) { s_g->poll(); if (captureDone()) s_st = St::Write; delay(2); }
  if (s_st == St::Capture) { fail("timeout"); return false; }
  if (s_st != St::Write) return false;
  for (; s_wrPage >= 0; s_wrPage--) writePage(s_wrSlot, s_wrPage);
  writeDone();
  return s_st == St::Idle && s_lastErr[0] == 0;
}

void status(Print& out) {
  const char* st[] = {"idle", "dumping", "writing", "restoring"};
  out.printf("{\"type\":\"navdb\",\"ok\":%d,\"state\":\"%s\",\"slot\":\"%c\",\"frames\":%lu,\"bytes\":%lu,\"saved_unix\":%lu,"
             "\"saves\":%lu,\"fails\":%lu,\"last_err\":\"%s\",\"dump_ms\":%lu,\"end_by_ack\":%d,"
             "\"restore\":{\"sent\":%lu,\"of\":%lu,\"acked\":%lu,\"accepted\":%lu,\"timeouts\":%lu,\"ms\":%lu,\"last_info\":%u}}\n",
             s_ok, st[(int)s_st], s_active < 0 ? '-' : 'A' + s_active, (unsigned long)(s_active < 0 ? 0 : s_hdr.frames),
             (unsigned long)(s_active < 0 ? 0 : s_hdr.len), (unsigned long)(s_active < 0 ? 0 : s_hdr.unixS),
             (unsigned long)s_saves, (unsigned long)s_saveFails, s_lastErr, (unsigned long)s_lastDumpMs, s_endByAck,
             (unsigned long)s_rsSent, (unsigned long)s_rsFrames, (unsigned long)s_rsAcked,
             (unsigned long)(s_g ? s_g->mgaAccepted() - s_ok0 : 0), (unsigned long)s_rsTimeouts, (unsigned long)s_rsMs,
             s_g ? s_g->mgaLastInfo() : 0);
}

}  // namespace navdb
