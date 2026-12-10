// u-blox navigation database (UBX-MGA-DBD) image kept by the host across GNSS power cycles.
// The receiver dumps its database (ephemeris, almanac, health, ionosphere, last position/time ...) as a
// stream of MGA-DBD frames when polled; sending the same frames back after a power cycle restores it, so
// the first fix needs one satellite's time instead of a full ephemeris download from four or more.
// Image layout: Header (64 B) followed by the complete UBX frames, back to back. Pure C++, host-testable.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ubx {
namespace dbd {

constexpr uint32_t kMagic = 0x31444244;   // "DBD1"

struct Header {
  uint32_t magic;
  uint32_t seq;        // A/B slot generation: newest valid image wins
  uint32_t len;        // bytes of frame data after the header
  uint32_t frames;     // number of MGA-DBD frames
  uint32_t unixS;      // UTC when dumped (0 if unknown)
  int32_t  lat_e7, lon_e7, alt_cm;   // receiver position when dumped (for MGA-INI-POS_LLH)
  uint32_t crc;        // CRC32 over the frame data
  uint32_t hcrc;       // CRC32 over this header up to (not including) hcrc
  uint32_t reserved[6];
};
static_assert(sizeof(Header) == 64, "header layout");

inline uint32_t crc32(const void* p, size_t n, uint32_t c = 0xFFFFFFFFu) {
  const uint8_t* d = (const uint8_t*)p;
  for (size_t i = 0; i < n; i++) { c ^= d[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return c;
}
inline uint32_t headerCrc(const Header& h) { return ~crc32(&h, offsetof(Header, hcrc)); }

// Fill in magic and both CRCs; caller sets seq/len/frames/unixS/position first. data = frames after header.
inline void seal(Header& h, const uint8_t* data) {
  h.magic = kMagic;
  h.crc = ~crc32(data, h.len);
  memset(h.reserved, 0, sizeof h.reserved);
  h.hcrc = headerCrc(h);
}

// Length of the checksum-valid UBX frame at data[off] (0 if none / truncated / corrupt).
inline uint16_t frameAt(const uint8_t* d, uint32_t len, uint32_t off) {
  if (off + 8 > len || d[off] != 0xB5 || d[off + 1] != 0x62) return 0;
  uint32_t n = (uint32_t)d[off + 4] | (uint32_t)d[off + 5] << 8;
  if (off + 8 + n > len) return 0;
  uint8_t a = 0, b = 0;
  for (uint32_t i = off + 2; i < off + 6 + n; i++) { a += d[i]; b += a; }
  if (d[off + 6 + n] != a || d[off + 7 + n] != b) return 0;
  return (uint16_t)(8 + n);
}

// Validate an image of at most cap bytes (header + data). Copies the header out on success.
inline bool valid(const uint8_t* img, uint32_t cap, Header& out) {
  Header h; memcpy(&h, img, sizeof h);
  if (h.magic != kMagic || h.len == 0 || h.len > cap - sizeof h || h.hcrc != headerCrc(h)) return false;
  if (~crc32(img + sizeof h, h.len) != h.crc) return false;
  out = h; return true;
}

}  // namespace dbd
}  // namespace ubx
