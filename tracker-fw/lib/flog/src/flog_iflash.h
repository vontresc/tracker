// flog::Store on the nRF52840's own (internal) flash — the RAK4631 has no external flash chip.
// Region: [kBase, kEnd) between the end of the application image and InternalFS (0xED000).
// Application = 0x26000 + firmware size; the region starts at 0x80000 leaving ~360 KB for code (we use ~170 KB).
// The image is checked at boot: if the firmware ever grows past kBase, the log refuses to open rather than
// erase code. Same erase-on-first-touch scheme as a raw NOR store: the 32-byte ring header sits in its own
// 4 KB page, data pages are erased when the (sequential) ring first writes into them on each pass.
// Flash writes go through the Adafruit flash_nrf5x driver, which is SoftDevice-safe and caches ONE page that
// is shared with InternalFS (KvStore settings, network key, Bluetooth bonds). Every operation here therefore
// takes InternalFS's own mutex and leaves the cache flushed: otherwise a bond save from the BLE task can land
// between our cached write and its flush and one side writes the other's page (seen 2026-11-30: network key
// and bonds corrupted while logging at 2 Hz).
#pragma once
#if defined(ARDUINO_ARCH_NRF52)
#include <Arduino.h>
#include <InternalFileSystem.h>
#include "flash/flash_nrf5x.h"
#include "flog.h"

extern "C" uint32_t __etext, __data_start__, __data_end__;

namespace flog {

class IFlashStore : public Store {
  // Outside a batch every call locks InternalFS and flushes the shared page cache on the way out. That costs a
  // full 4 KB page erase+program PER CALL, so appending N records one by one rewrote the same page N times
  // (seen 2026-12-08 on the T-Echo: a 40-record drain blocked the loop 11 s and dropped LoRa packets + NMEA).
  // Inside beginBatch()/endBatch() the lock is held once and the cache is flushed once at the end.
  struct FsLock {
    bool own;
    explicit FsLock(const IFlashStore* s) : own(!s->batch_) { if (own) InternalFS._lockFS(); }
    ~FsLock() { if (own) { flash_nrf5x_flush(); InternalFS._unlockFS(); } }   // never leave our page in the shared cache
  };
 public:
  void beginBatch() { if (ok_ && !batch_) { InternalFS._lockFS(); batch_ = true; } }
  void endBatch()   { if (batch_) { batch_ = false; flash_nrf5x_flush(); InternalFS._unlockFS(); } }
  static constexpr uint32_t kPage = FLASH_NRF52_PAGE_SIZE;   // 4096
  static constexpr uint32_t kBase = 0x80000;                 // ring header page
  static constexpr uint32_t kEnd  = 0xED000;                 // InternalFS starts here (KvStore lives there)
  static constexpr uint32_t kHdr  = sizeof(Header);

  bool begin() {
    InternalFS.begin();                                      // creates the mutex we lock on
    uint32_t imageEnd = (uint32_t)&__etext + ((uint32_t)&__data_end__ - (uint32_t)&__data_start__);
    imageEnd_ = imageEnd;
    ok_ = imageEnd < kBase;
    return ok_;
  }
  uint32_t imageEnd() const { return imageEnd_; }
  uint32_t capacityBytes() const { return kEnd - kBase - kPage; }   // ~424 KB of slot data

  bool read(uint32_t off, void* b, size_t n) override {
    if (!ok_) return false;
    FsLock l(this);
    uint8_t* p = (uint8_t*)b;
    if (off < kHdr) { size_t k = min<size_t>(n, kHdr - off); loadHdr(); memcpy(p, hdr_ + off, k); off += k; p += k; n -= k; }
    if (n) { if (dataAddr(off) + n > kEnd) return false; flash_nrf5x_read(p, dataAddr(off), n); }
    return true;
  }

  bool write(uint32_t off, const void* b, size_t n) override {
    if (!ok_) return false;
    FsLock l(this);
    const uint8_t* p = (const uint8_t*)b;
    if (off < kHdr) {
      // The header is held in RAM and committed by flush(): flash_nrf5x caches ONE page, so writing the
      // header page between record writes would erase+program two pages per record (flash wear).
      size_t k = min<size_t>(n, kHdr - off); loadHdr(); memcpy(hdr_ + off, p, k); hdrDirty_ = true;
      off += k; p += k; n -= k;
      if (!n) return true;
    }
    uint32_t a = dataAddr(off);
    if (a + n > kEnd) return false;
    // First write into a page on this pass of the ring (it covers the page's first byte): erase it, so the
    // cached page-rewrite starts from the new data instead of last pass's records. Skipped when
    // prepareNext() already erased it in an earlier idle gap.
    for (uint32_t pa = (a + kPage - 1) / kPage * kPage; pa < a + n; pa += kPage) {
      flash_nrf5x_flush();
      if (pa == preErased_) { preErased_ = 0; continue; }
      if (!flash_nrf5x_erase(pa)) return false;
    }
    lastEnd_ = a + n;
    return flash_nrf5x_write(a, p, n) >= 0;
  }

  // Commits the header (one page erase+program) and the cached data page. Call every few seconds; on power
  // loss the Ring's recover() walks forward from the last committed head by sequence number.
  bool flush() override {
    if (!ok_) return false;
    FsLock l(this);
    if (hdrDirty_) {
      flash_nrf5x_flush();
      uint8_t cur[kHdr]; flash_nrf5x_read(cur, kBase, kHdr);
      if (memcmp(cur, hdr_, kHdr)) { flash_nrf5x_write(kBase, hdr_, kHdr); }
      hdrDirty_ = false;
    }
    flash_nrf5x_flush();
    return true;
  }
  // Commits only the cached data page and leaves the header dirty in RAM (one page erase+program instead of
  // two). The Ring's recover() rebuilds the newest records from their sequence numbers after a power loss,
  // so the header only needs committing every few tens of seconds (flush()) and on shutdown.
  bool flushData() {
    if (!ok_) return false;
    FsLock l(this);
    flash_nrf5x_flush();
    return true;
  }
  bool headerDirty() const { return hdrDirty_; }

  // Erase the page the ring will write into next, if it is close (within `margin` bytes) and not done yet.
  // Spreads the page-boundary cost out: a later write() then never has to erase AND program in one go.
  // Returns true if it erased (the caller's idle gap is used up).
  bool prepareNext(uint32_t margin) {
    if (!ok_ || !lastEnd_) return false;
    uint32_t next = (lastEnd_ + kPage - 1) / kPage * kPage;           // start of the next page
    if (next >= kEnd) next = kBase + kPage;                           // ring wraps to the first data page
    if (next == preErased_ || (next > lastEnd_ && next - lastEnd_ > margin)) return false;
    if (next < lastEnd_ && kEnd - lastEnd_ > margin) return false;    // wrap point still far away
    FsLock l(this);
    flash_nrf5x_flush();
    if (!flash_nrf5x_erase(next)) return false;
    preErased_ = next;
    return true;
  }
  uint32_t size() override {
    if (!ok_) return 0;
    FsLock l(this);
    loadHdr(); uint32_t m; memcpy(&m, hdr_, 4);
    return m == 0xFFFFFFFF ? 0 : kHdr + capacityBytes();
  }
  bool truncate(uint32_t len) override {
    if (len || !ok_) return false;
    FsLock l(this);
    flash_nrf5x_flush();
    memset(hdr_, 0xFF, kHdr); hdrLoaded_ = true; hdrDirty_ = false;
    return flash_nrf5x_erase(kBase);      // header gone => Ring reformats; data pages erase lazily
  }

 private:
  static uint32_t dataAddr(uint32_t off) { return kBase + kPage + (off - kHdr); }
  void loadHdr() { if (!hdrLoaded_) { flash_nrf5x_read(hdr_, kBase, kHdr); hdrLoaded_ = true; } }
  uint8_t hdr_[kHdr];
  bool hdrLoaded_ = false, hdrDirty_ = false;
  bool ok_ = false, batch_ = false;
  uint32_t lastEnd_ = 0, preErased_ = 0;   // end of the newest data write; page erased ahead of time
  uint32_t imageEnd_ = 0;
};

}  // namespace flog
#endif
