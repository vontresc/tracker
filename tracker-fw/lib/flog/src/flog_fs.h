// LittleFS backend for flog::Ring, plus a streaming HTTP exporter (ESP32 only).
#pragma once
#if !defined(NATIVE_TEST)
#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include "flog.h"
#include "flog_export.h"

namespace flog {

// LittleFS-friendly backend for Ring.
// LittleFS stores files as copy-on-write block lists, so overwriting the *middle* of a file rewrites
// everything after that point — fatal for a ring buffer in one big file (the 32-byte header at offset 0
// was rewritten every 16 records => the whole multi-MB file was copied, stalling the loop for seconds).
// Layout here:   <dir>/hdr        32-byte header file (cheap to rewrite)
//                <dir>/sNNNN      data segments of kSegBytes each
// Slot writes are sequential, so each segment is append-only; when the ring wraps into a segment its
// old contents are dropped (truncate) — those oldest records are skipped by Ring::next() via CRC.
class FsStore : public Store {
 public:
  static constexpr uint32_t kSegBytes = 16 * 1024;
  static constexpr uint32_t kHdr = sizeof(Header);

  bool begin(const char* dir, const char* legacyFile = nullptr) {
    snprintf(dir_, sizeof dir_, "%s", dir);
    if (legacyFile && LittleFS.exists(legacyFile)) { LittleFS.remove(legacyFile); Serial.printf("[log] removed legacy %s\n", legacyFile); }
    if (!LittleFS.exists(dir_)) LittleFS.mkdir(dir_);
    return true;
  }

  bool read(uint32_t off, void* b, size_t n) override {
    uint8_t* p = (uint8_t*)b;
    if (off < kHdr) {                                   // header
      memset(p, 0xFF, n);
      File h = LittleFS.open(path(-1), "r");
      if (h) { h.seek(off); h.read(p, min<size_t>(n, kHdr - off)); h.close(); }
      size_t k = min<size_t>(n, kHdr - off); off += k; p += k; n -= k;
      if (!n) return true;
    }
    while (n) {
      uint32_t a = off - kHdr, seg = a / kSegBytes, so = a % kSegBytes;
      size_t k = min<size_t>(n, kSegBytes - so);
      memset(p, 0xFF, k);
      bool fromW = (wSeg_ == (int32_t)seg && wf_);
      if (!fromW && (rSeg_ != (int32_t)seg || !rf_)) {      // keep one read handle open: export walks segments in order
        if (rf_) rf_.close();
        rSeg_ = seg; rf_ = LittleFS.open(path(seg), "r");
      }
      File& src = fromW ? wf_ : rf_;
      if (src && so < src.size()) {
        uint32_t back = fromW ? src.position() : 0;
        src.seek(so); src.read(p, min<size_t>(k, src.size() - so));
        if (fromW) src.seek(back);
      }
      off += k; p += k; n -= k;
    }
    return true;
  }

  bool write(uint32_t off, const void* b, size_t n) override {
    const uint8_t* p = (const uint8_t*)b;
    if (off < kHdr) {
      size_t k = min<size_t>(n, kHdr - off);
      if (off == 0 && k == kHdr) memcpy(hdr_, p, kHdr); else { readHdrCache(); memcpy(hdr_ + off, p, k); }
      File h = LittleFS.open(path(-1), "w");             // tiny file: full rewrite is cheap
      if (!h) return false;
      h.write(hdr_, kHdr); h.close();
      off += k; p += k; n -= k;
      if (!n) return true;
    }
    while (n) {
      uint32_t a = off - kHdr, seg = a / kSegBytes, so = a % kSegBytes;
      size_t k = min<size_t>(n, kSegBytes - so);
      if (!openWrite(seg, so)) return false;
      if (wf_.position() != so) {
        if (so > wf_.size()) {                           // gap (shouldn't happen with sequential slots): pad
          wf_.seek(wf_.size());
          for (uint32_t g = so - wf_.size(); g; g--) wf_.write((uint8_t)0xFF);
        } else wf_.seek(so);
      }
      if (wf_.write(p, k) != k) return false;
      off += k; p += k; n -= k;
    }
    return true;
  }

  bool flush() override { if (wf_) wf_.flush(); return true; }
  uint32_t size() override { File h = LittleFS.open(path(-1), "r"); uint32_t s = h ? h.size() : 0; if (h) h.close(); return s; }
  bool truncate(uint32_t len) override {
    if (len) return false;                               // Ring only ever truncates to 0 (reformat)
    if (wf_) wf_.close(); wSeg_ = -1;
    if (rf_) rf_.close(); rSeg_ = -1;
    File d = LittleFS.open(dir_);
    if (d) {
      char names[64][20]; int nn = 0;
      for (File e = d.openNextFile(); e && nn < 64; e = d.openNextFile()) { snprintf(names[nn++], 20, "%s", e.name()); e.close(); }
      d.close();
      char fp[48];
      for (int i = 0; i < nn; i++) { snprintf(fp, sizeof fp, "%s/%s", dir_, names[i]); LittleFS.remove(fp); }
    }
    memset(hdr_, 0xFF, kHdr);
    return true;
  }

 private:
  const char* path(int32_t seg) {
    if (seg < 0) snprintf(pbuf_, sizeof pbuf_, "%s/hdr", dir_);
    else snprintf(pbuf_, sizeof pbuf_, "%s/s%04ld", dir_, (long)seg);
    return pbuf_;
  }
  void readHdrCache() { File h = LittleFS.open(path(-1), "r"); memset(hdr_, 0xFF, kHdr); if (h) { h.read(hdr_, kHdr); h.close(); } }
  bool openWrite(uint32_t seg, uint32_t so) {
    if (wSeg_ == (int32_t)seg && wf_) {
      if (so == 0 && wf_.size() > 0) { wf_.close(); wf_ = LittleFS.open(path(seg), "w"); }   // wrapped into this segment
      return (bool)wf_;
    }
    if (wf_) wf_.close();
    if (rSeg_ == (int32_t)seg && rf_) { rf_.close(); rSeg_ = -1; }   // about to rewrite it: drop the stale reader
    wSeg_ = seg;
    bool exists = LittleFS.exists(path(seg));
    // Starting a segment from offset 0 => drop its old contents (ring wrap). Otherwise append/update.
    wf_ = LittleFS.open(path(seg), (so == 0 || !exists) ? "w" : "r+");
    return (bool)wf_;
  }

  char dir_[24] = "/log";
  char pbuf_[40];
  uint8_t hdr_[kHdr];
  File wf_, rf_;
  int32_t wSeg_ = -1, rSeg_ = -1;
};

// Streams a Ring as CSV/KML/GPX into an AsyncWebServer chunked response without buffering the file.
// Usage: auto* ctx = new HttpExport(ring, fmt, idFilter); then use ctx->fill() from a chunked filler.
struct HttpExport {
  Ring& ring;
  Exporter ex;
  uint32_t it = 0;
  int32_t idFilter;                   // -1 = all trackers
  uint8_t stage = 0;                  // 0 header, 1 rows, 2 footer, 3 done
  char pend[320]; size_t pendLen = 0, pendOff = 0;
  HttpExport(Ring& r, Format f, int32_t id, const char* title) : ring(r), ex(f, title), idFilter(id) {}

  // Fill up to maxLen bytes; returns 0 when finished.
  size_t fill(uint8_t* buf, size_t maxLen) {
    size_t w = 0;
    while (w < maxLen) {
      if (pendOff < pendLen) {
        size_t k = min(maxLen - w, pendLen - pendOff);
        memcpy(buf + w, pend + pendOff, k); w += k; pendOff += k; continue;
      }
      pendOff = pendLen = 0;
      if (stage == 0) { pendLen = ex.header(pend, sizeof pend); stage = 1; continue; }
      if (stage == 1) {
        TlmRec r;
        bool got = false;
        while (ring.next(it, &r)) { if (idFilter < 0 || r.trackerId == idFilter) { got = true; break; } }
        if (got) { pendLen = ex.row(r, pend, sizeof pend); continue; }
        stage = 2; continue;
      }
      if (stage == 2) { pendLen = ex.footer(pend, sizeof pend); stage = 3; continue; }
      break;
    }
    return w;
  }
};

}  // namespace flog
#endif
