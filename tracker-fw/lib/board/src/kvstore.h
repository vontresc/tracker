// Tiny persistent key/value store with the subset of the ESP32 Preferences API the firmware uses.
// ESP32: wraps Preferences (NVS).  RAK4631/nRF52: one file per key in InternalFS (LittleFS on the
// 28 KB internal flash region), "/kv/<ns>.<key>". Values are raw bytes, so types round-trip exactly.
#pragma once
#include <Arduino.h>

#if defined(ARDUINO_ARCH_NRF52)
#include <InternalFileSystem.h>
using namespace Adafruit_LittleFS_Namespace;

class KvStore {
 public:
  bool begin(const char* ns, bool /*readOnly*/ = false) {
    static bool mounted = false;
    if (!mounted) { mounted = InternalFS.begin(); if (mounted && !InternalFS.exists("/kv")) InternalFS.mkdir("/kv"); }
    snprintf(ns_, sizeof ns_, "%s", ns);
    return mounted;
  }
  void end() {}

  size_t getBytes(const char* k, void* out, size_t n) {
    File f = InternalFS.open(path(k), FILE_O_READ);
    if (!f) return 0;
    size_t got = f.size() == n ? (size_t)f.read(out, n) : 0;
    f.close();
    return got;
  }
  size_t getBytesLength(const char* k) {
    File f = InternalFS.open(path(k), FILE_O_READ);
    if (!f) return 0;
    size_t s = f.size(); f.close(); return s;
  }
  size_t putBytes(const char* k, const void* v, size_t n) {
    const char* p = path(k);
    if (InternalFS.exists(p)) InternalFS.remove(p);      // FILE_O_WRITE appends; start clean
    File f = InternalFS.open(p, FILE_O_WRITE);
    if (!f) return 0;
    size_t w = f.write((const uint8_t*)v, n); f.close(); return w;
  }

  template <typename T> T getT(const char* k, T def) { T v; return getBytes(k, &v, sizeof v) == sizeof v ? v : def; }
  template <typename T> size_t putT(const char* k, T v) { return putBytes(k, &v, sizeof v); }
  uint8_t  getUChar(const char* k, uint8_t d)   { return getT(k, d); }
  int8_t   getChar(const char* k, int8_t d)     { return getT(k, d); }
  uint16_t getUShort(const char* k, uint16_t d) { return getT(k, d); }
  float    getFloat(const char* k, float d)     { return getT(k, d); }
  size_t putUChar(const char* k, uint8_t v)   { return putT(k, v); }
  size_t putChar(const char* k, int8_t v)     { return putT(k, v); }
  size_t putUShort(const char* k, uint16_t v) { return putT(k, v); }
  size_t putFloat(const char* k, float v)     { return putT(k, v); }
  size_t getString(const char* k, char* out, size_t n) {
    size_t l = getBytesLength(k);
    if (!l || l >= n) { if (n) out[0] = 0; return 0; }
    getBytes(k, out, l); out[l] = 0; return l;
  }
  size_t putString(const char* k, const char* v) { return putBytes(k, v, strlen(v)); }
  bool remove(const char* k) { const char* p = path(k); return InternalFS.exists(p) && InternalFS.remove(p); }

 private:
  const char* path(const char* k) { snprintf(p_, sizeof p_, "/kv/%s.%s", ns_, k); return p_; }
  char ns_[16] = "";
  char p_[48];
};

#else
#include <Preferences.h>
using KvStore = Preferences;
#endif
