#include "keyhex.h"
#include <stdio.h>

namespace keyhex {

static int nib(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool parse(const char* s, uint8_t out[proto::kKeyLen]) {
  if (!s) return false;
  uint8_t tmp[proto::kKeyLen];
  size_t n = 0; int hi = -1;
  for (; *s; s++) {
    if (*s == ' ' || *s == ':' || *s == '-' || *s == '\t') continue;
    int v = nib(*s);
    if (v < 0) return false;
    if (hi < 0) hi = v;
    else { if (n >= proto::kKeyLen) return false; tmp[n++] = (uint8_t)(hi << 4 | v); hi = -1; }
  }
  if (n != proto::kKeyLen || hi >= 0) return false;
  for (size_t i = 0; i < proto::kKeyLen; i++) out[i] = tmp[i];
  return true;
}

void format(const uint8_t key[proto::kKeyLen], char out[2 * proto::kKeyLen + 1]) {
  for (size_t i = 0; i < proto::kKeyLen; i++) snprintf(out + 2 * i, 3, "%02x", key[i]);
}

void fingerprint(const uint8_t key[proto::kKeyLen], char out[9]) {
  // HMAC(key, "fingerprint") reuses the proto SHA-256; it never reveals the key.
  static const uint8_t label[] = {'f','i','n','g','e','r','p','r','i','n','t'};
  uint8_t tag[proto::kTagLen];
  proto::computeTag(key, label, sizeof label, tag);
  snprintf(out, 9, "%02x%02x%02x%02x", tag[0], tag[1], tag[2], tag[3]);
}

}  // namespace keyhex
