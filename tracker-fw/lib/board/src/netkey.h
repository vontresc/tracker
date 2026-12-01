// Network key (PR-10). Stored in NVS (ESP32) / InternalFS (nRF52) namespace "netkey"; on first boot it is seeded from the
// build-time dev key (NETKEY_HEX in secrets.ini) so a freshly flashed tracker and base pair immediately.
// The key can be changed from the web UI or the serial console; it is never sent back in full —
// only an 8-hex-char fingerprint is shown so two devices can be compared.
#pragma once
#include "kvstore.h"
#include <stdint.h>
#include "keyhex.h"
#include "proto.h"

#ifndef NETKEY_HEX
#error "NETKEY_HEX not defined; run tools/gen_netkey.sh (make keys)"
#endif

namespace netkey {

inline void load(uint8_t out[proto::kKeyLen]) {
  KvStore p;
  p.begin("netkey", false);
  size_t n = p.getBytes("k", out, proto::kKeyLen);
  if (n != proto::kKeyLen) {
    keyhex::parse(NETKEY_HEX, out);
    p.putBytes("k", out, proto::kKeyLen);
  }
  p.end();
}

inline bool set(const char* hex, uint8_t live[proto::kKeyLen]) {
  uint8_t k[proto::kKeyLen];
  if (!keyhex::parse(hex, k)) return false;
  KvStore p; p.begin("netkey", false); p.putBytes("k", k, proto::kKeyLen); p.end();
  for (size_t i = 0; i < proto::kKeyLen; i++) live[i] = k[i];
  return true;
}

inline void resetToBuildDefault(uint8_t live[proto::kKeyLen]) { set(NETKEY_HEX, live); }

inline void fingerprint(const uint8_t key[proto::kKeyLen], char out[9]) { keyhex::fingerprint(key, out); }

}  // namespace netkey
