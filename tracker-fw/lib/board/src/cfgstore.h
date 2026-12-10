// Robust settings store for the WisBlock (nRF52840): a fixed-size record in two dedicated 4 KB flash pages,
// written alternately (A/B) with a sequence number and CRC32. Boot loads the newest valid copy, so a power
// cut mid-save leaves the previous one intact.
//
// Why not InternalFS/KvStore: InternalFS shares ONE page cache (flash_nrf5x) with the flight log and the
// Bluetooth bond store. Settings were repeatedly lost (ID reverting to 0001/FFFF) and reads hung the board
// (2026-11-30 .. 12-01). This store bypasses that cache entirely: it erases and programs whole words through
// the SoftDevice (sd_flash_*), the same calls the cache uses when it flushes, and reads flash directly.
//
// Region: 0x7E000-0x7FFFF, just below the flight log (0x80000) and far above the app image (~0x5D000).
// Pure data layout + CRC are host-testable (cfgstore_test); the flash ops are nRF52-only.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace cfgstore {

constexpr uint32_t kMagic = 0x31474643;    // "CFG1"
constexpr uint32_t kPageA = 0x7E000, kPageB = 0x7F000, kPageSize = 4096;
constexpr size_t   kMaxPayload = 240;

#pragma pack(push, 4)
struct Header {
  uint32_t magic;
  uint32_t seq;        // incremented on every save; newest valid copy wins
  uint16_t len;        // payload bytes
  uint16_t version;    // caller's schema version (mismatch => defaults)
  uint32_t crc;        // CRC32 over header (crc field = 0) + payload
};
#pragma pack(pop)
static_assert(sizeof(Header) == 16, "header layout");

inline uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0xFFFFFFFFu) {
  for (size_t i = 0; i < n; i++) { c ^= d[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return c;
}
inline uint32_t recordCrc(const Header& h, const uint8_t* payload) {
  Header z = h; z.crc = 0;
  uint32_t c = crc32((const uint8_t*)&z, sizeof z);
  return ~crc32(payload, h.len, c);
}

// Validate one page image. Returns true and sets seq if it holds a good record of `len`/`version`.
inline bool validate(const uint8_t* page, uint16_t len, uint16_t version, uint32_t& seq) {
  Header h; memcpy(&h, page, sizeof h);
  if (h.magic != kMagic || h.len != len || h.version != version || len > kMaxPayload) return false;
  if (recordCrc(h, page + sizeof h) != h.crc) return false;
  seq = h.seq; return true;
}
// Pick which page to load: 0 = A, 1 = B, -1 = neither valid.
inline int choose(bool okA, uint32_t seqA, bool okB, uint32_t seqB) {
  if (okA && okB) return (int32_t)(seqB - seqA) > 0 ? 1 : 0;   // wrap-safe "newer"
  return okA ? 0 : okB ? 1 : -1;
}
// Build the record image (header + payload, padded to a word multiple) for writing.
inline size_t buildImage(const void* payload, uint16_t len, uint16_t version, uint32_t seq, uint8_t* out) {
  Header h{kMagic, seq, len, version, 0};
  h.crc = recordCrc(h, (const uint8_t*)payload);
  memcpy(out, &h, sizeof h); memcpy(out + sizeof h, payload, len);
  size_t n = sizeof h + len, padded = (n + 3) & ~(size_t)3;
  memset(out + n, 0xFF, padded - n);
  return padded;
}

#if defined(ARDUINO_ARCH_NRF52)
// Load into `out` (len bytes). Returns false (out untouched) if no valid copy exists.
bool load(void* out, uint16_t len, uint16_t version);
// Save to the page not holding the current copy. Returns false on a flash error or read-back mismatch.
bool save(const void* data, uint16_t len, uint16_t version);
// Diagnostics for the console.
struct Info { bool okA, okB; uint32_t seqA, seqB; int active; uint32_t saves, errors; };
Info info(uint16_t len, uint16_t version);
#endif

}  // namespace cfgstore
