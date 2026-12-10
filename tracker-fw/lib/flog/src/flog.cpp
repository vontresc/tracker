#include "flog.h"
#include <string.h>

namespace flog {

uint16_t crc16(const uint8_t* d, size_t n) {    // CRC-16/CCITT-FALSE
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

bool Ring::writeHeader() {
  sinceHdr_ = 0;
  return st_->write(0, &h_, sizeof h_);
}

bool Ring::readSlot(uint32_t slot, void* rec, uint32_t& seq) {
  uint32_t ss = slotSize();
  if (ss > sizeof(scratch_)) return false;
  if (!st_->read(slotOff(slot), scratch_, ss)) return false;
  memcpy(&seq, scratch_, 4);
  uint16_t crc; memcpy(&crc, scratch_ + 4 + h_.recSize, 2);
  if (seq == 0 || seq == 0xFFFFFFFFu || crc != crc16(scratch_, 4 + h_.recSize)) return false;
  if (rec) memcpy(rec, scratch_ + 4, h_.recSize);
  return true;
}

// After a power loss the header may lag behind by < kHeaderEvery records. Walk forward from the
// recorded head while slots contain consecutive seqnos newer than the header's nextSeq.
void Ring::recover() {
  uint32_t seq;
  for (uint32_t i = 0; i < kRecoverMax && i < h_.capacity; i++) {
    if (!readSlot(h_.head, nullptr, seq) || seq != h_.nextSeq) break;
    h_.nextSeq++;
    h_.head = (h_.head + 1) % h_.capacity;
    if (h_.count < h_.capacity) h_.count++;
  }
}

bool Ring::open(Store* st, uint16_t recSize, uint32_t capacity) {
  st_ = st;
  if (!st_ || !capacity || 4u + recSize + 2u > sizeof(scratch_)) return false;
  Header h{};
  bool have = st_->size() >= sizeof(Header) && st_->read(0, &h, sizeof h);
  if (have && h.magic == kMagic && h.version == 1 && h.recSize == recSize && h.capacity == capacity &&
      h.head < capacity && h.count <= capacity && h.nextSeq >= 1) {
    h_ = h;
    recover();
  } else {
    h_ = Header{kMagic, 1, recSize, capacity, 0, 0, 1, h.magic == kMagic ? h.session : 0, 0};
    if (!st_->truncate(0)) return false;
  }
  h_.session++;
  return writeHeader() && st_->flush();
}

bool Ring::append(const void* rec) {
  if (!st_) return false;
  uint32_t ss = slotSize();
  memcpy(scratch_, &h_.nextSeq, 4);
  memcpy(scratch_ + 4, rec, h_.recSize);
  uint16_t crc = crc16(scratch_, 4 + h_.recSize);
  memcpy(scratch_ + 4 + h_.recSize, &crc, 2);
  if (!st_->write(slotOff(h_.head), scratch_, ss)) return false;
  h_.nextSeq++;
  h_.head = (h_.head + 1) % h_.capacity;
  if (h_.count < h_.capacity) h_.count++;
  if (++sinceHdr_ >= kHeaderEvery) return writeHeader();
  return true;
}

bool Ring::flush() { return st_ && writeHeader() && st_->flush(); }

bool Ring::clear() {
  if (!st_) return false;
  h_.head = 0; h_.count = 0;
  // Invalidate slot 0 so recover() can't resurrect old data after the next reopen.
  uint8_t z[4] = {0, 0, 0, 0};
  st_->write(slotOff(0), z, 4);
  return writeHeader() && st_->flush();
}

bool Ring::next(uint32_t& it, void* rec, uint32_t* seqOut) {
  while (it < h_.count) {
    uint32_t slot = (h_.head + h_.capacity - h_.count + it) % h_.capacity;
    it++;
    uint32_t seq;
    if (readSlot(slot, rec, seq)) { if (seqOut) *seqOut = seq; return true; }
  }
  return false;
}

bool Ring::last(void* rec, uint32_t* seqOut) {
  if (!h_.count) return false;
  uint32_t slot = (h_.head + h_.capacity - 1) % h_.capacity, seq;
  if (!readSlot(slot, rec, seq)) return false;
  if (seqOut) *seqOut = seq;
  return true;
}

}  // namespace flog
