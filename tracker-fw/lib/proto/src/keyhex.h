// Network-key hex helpers (pure C++, host-testable).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "proto.h"

namespace keyhex {

// Parses exactly 32 hex chars (case-insensitive; spaces, ':' and '-' ignored) into a 16-byte key.
bool parse(const char* s, uint8_t out[proto::kKeyLen]);
// Writes 32 lowercase hex chars + NUL. out must hold 33 bytes.
void format(const uint8_t key[proto::kKeyLen], char out[2 * proto::kKeyLen + 1]);
// Short, non-secret fingerprint for display: first 4 bytes of SHA-256(key) as 8 hex chars + NUL.
void fingerprint(const uint8_t key[proto::kKeyLen], char out[9]);

}  // namespace keyhex
