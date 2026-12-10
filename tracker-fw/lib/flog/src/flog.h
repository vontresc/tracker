// Fixed-record ring log over a generic block store (Phase 4: TR-10, BS-09).
// Pure C++ — the storage backend is an interface so the ring logic is host-testable;
// on the ESP32 it is a LittleFS file (flog_fs.h).
//
// File layout:  [Header 32 B][slot 0][slot 1]...[slot N-1]
//   Header: magic, version, record size, capacity, head (next write slot), count, session id.
//   Each slot: [uint32 seqno][payload recSize][uint16 crc16].  seqno is monotonically increasing
//   across the whole log lifetime; a slot whose crc fails or whose seqno is 0 is treated as empty.
// Header is rewritten every `kHeaderEvery` appends (and on flush) — on power loss the reader
// rescans from the last header-known head by following increasing seqnos (up to kRecoverMax slots),
// so records can be "lost" from the count only beyond that, and are never corrupted or misordered.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace flog {

class Store {   // byte-addressed random-access storage
 public:
  virtual ~Store() = default;
  virtual bool read(uint32_t off, void* buf, size_t len) = 0;
  virtual bool write(uint32_t off, const void* buf, size_t len) = 0;
  virtual bool flush() = 0;
  virtual uint32_t size() = 0;          // current size in bytes
  virtual bool truncate(uint32_t len) = 0;
};

struct Header {
  uint32_t magic;       // 'FLOG'
  uint16_t version;     // 1
  uint16_t recSize;     // payload bytes
  uint32_t capacity;    // slots
  uint32_t head;        // next slot to write
  uint32_t count;       // valid records (<= capacity)
  uint32_t nextSeq;     // seqno for the next record (starts at 1)
  uint32_t session;     // increments on every open()
  uint32_t reserved;
};
static_assert(sizeof(Header) == 32, "header must be 32 bytes");

uint16_t crc16(const uint8_t* d, size_t n);

class Ring {
 public:
  static constexpr uint32_t kMagic = 0x474F4C46;   // "FLOG"
  static constexpr uint32_t kHeaderEvery = 16;
  // recover() follows consecutive seqnos past the committed head for at most this many slots, so a store
  // may defer committing its header (IFlashStore::flushData) for up to kRecoverMax records.
  static constexpr uint32_t kRecoverMax = 1024;

  // Opens an existing log (validates header + recovers head) or formats a new one if the
  // header is missing/mismatched (recSize or capacity changed). Returns false on I/O error.
  bool open(Store* st, uint16_t recSize, uint32_t capacity);
  bool append(const void* rec);
  bool flush();
  bool clear();                      // empties the log (keeps the file)

  uint32_t count() const { return h_.count; }
  uint32_t capacity() const { return h_.capacity; }
  uint32_t session() const { return h_.session; }
  uint32_t nextSeq() const { return h_.nextSeq; }
  uint16_t recSize() const { return h_.recSize; }

  // Iterate oldest -> newest. Returns false when done. `it` starts at 0.
  // seqOut receives the record's lifetime sequence number.
  bool next(uint32_t& it, void* rec, uint32_t* seqOut = nullptr);
  // Read the most recent record (no iteration). False if empty.
  bool last(void* rec, uint32_t* seqOut = nullptr);

 private:
  uint32_t slotSize() const { return 4 + h_.recSize + 2; }
  uint32_t slotOff(uint32_t slot) const { return sizeof(Header) + slot * slotSize(); }
  bool readSlot(uint32_t slot, void* rec, uint32_t& seq);
  bool writeHeader();
  void recover();

  Store* st_ = nullptr;
  Header h_{};
  uint32_t sinceHdr_ = 0;
  uint8_t scratch_[256];
};

// ---------------- telemetry record (shared by tracker and base logs) ----------------
#pragma pack(push, 1)
struct TlmRec {
  uint32_t unixS;        // wall-clock seconds (from GPS time), 0 if unknown
  uint32_t uptimeMs;
  uint16_t trackerId;
  uint16_t pktSeq;
  int32_t  lat_e7, lon_e7;
  int32_t  altMsl_cm;
  int16_t  velN_cms, velE_cms, velD_cms;
  uint32_t pressurePa;
  int16_t  temp_c100;
  uint16_t battMv;
  uint8_t  sats;
  uint8_t  flags;        // proto flags byte (fix, vel, baro, att, time, state<<5)
  int8_t   rssi;         // base only (0 on tracker)
  int8_t   snr_q4;       // SNR * 4, base only
};
#pragma pack(pop)
static_assert(sizeof(TlmRec) == 42, "TlmRec layout changed — bump the log version");

}  // namespace flog
