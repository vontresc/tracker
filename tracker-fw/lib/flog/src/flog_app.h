// Glue shared by tracker and base: build a TlmRec from proto::Telemetry, mount LittleFS + open the ring,
// and register /api/log* HTTP routes (download CSV/KML/GPX, info, clear).
#pragma once
#if !defined(NATIVE_TEST)
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <memory>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include "flog.h"
#include "flog_fs.h"
#include "proto.h"

namespace flog {

inline TlmRec fromTelemetry(const proto::Telemetry& t, uint32_t unixS, float rssi = 0, float snr = 0) {
  TlmRec r{};
  r.unixS = unixS; r.uptimeMs = millis(); r.trackerId = t.trackerId; r.pktSeq = t.seq;
  r.lat_e7 = (int32_t)lround(t.latDeg * 1e7); r.lon_e7 = (int32_t)lround(t.lonDeg * 1e7);
  r.altMsl_cm = (int32_t)lround(t.altMslM * 100.0f);
  r.velN_cms = (int16_t)constrain(lround(t.velN * 100.0f), -32768L, 32767L);
  r.velE_cms = (int16_t)constrain(lround(t.velE * 100.0f), -32768L, 32767L);
  r.velD_cms = (int16_t)constrain(lround(t.velD * 100.0f), -32768L, 32767L);
  r.pressurePa = (uint32_t)max(0.0f, t.pressurePa);
  r.temp_c100 = (int16_t)lround(t.tempC * 100.0f);
  r.battMv = (uint16_t)lround(t.battV * 1000.0f);
  r.sats = t.sats;
  r.flags = (t.fix3d ? 1 : 0) | (t.velValid ? 2 : 0) | (t.baroValid ? 4 : 0) | (t.attValid ? 8 : 0) |
            (t.timeValid ? 16 : 0) | (((uint8_t)t.state & 7) << 5);
  r.rssi = (int8_t)constrain(lround(rssi), -128L, 127L);
  r.snr_q4 = (int8_t)constrain(lround(snr * 4.0f), -128L, 127L);
  return r;
}

class AppLog {
 public:
  // capacity = records. Tracker: ~80k (3.6 MB); base: ~18k (0.8 MB).
  // `dir` holds the segmented log; `legacyFile` (old single-file log) is deleted if present.
  bool begin(const char* dir, uint32_t capacity, const char* legacyFile = nullptr) {
    const char* path = dir;
    // Partition is named "littlefs" in our CSVs (Arduino default label is "spiffs").
    if (!LittleFS.begin(true, "/littlefs", 10, "littlefs")) { Serial.println("[log] LittleFS mount/format FAILED"); return false; }
    uint32_t t0 = millis();
    // Never let the ring exceed ~60% of the partition: LittleFS needs headroom for copy-on-write and
    // metadata, and when it runs out it can crash inside lfs_alloc (divide by zero) instead of
    // returning an error -> boot loop. Clamp the requested capacity to what this partition can hold.
    const uint32_t slot = 4 + sizeof(TlmRec) + 2;
    const uint32_t maxCap = (uint32_t)(LittleFS.totalBytes() * 6 / 10) / slot;
    if (capacity > maxCap) {
      Serial.printf("[log] capacity %lu > %lu fits this partition; clamping\n", (unsigned long)capacity, (unsigned long)maxCap);
      capacity = maxCap;
    }
    // Self-heal: if the filesystem is already nearly full (old oversized log, or anything else), the next
    // write may crash. Reformat before touching the log so the board always boots.
    if (LittleFS.totalBytes() - LittleFS.usedBytes() < LittleFS.totalBytes() / 10) {
      Serial.printf("[log] filesystem nearly full (%u/%u KB) - reformatting to recover\n",
                    (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
      LittleFS.end();
      LittleFS.format();
      if (!LittleFS.begin(true, "/littlefs", 10, "littlefs")) { Serial.println("[log] remount after format FAILED"); return false; }
    }
    if (!mtx_) mtx_ = xSemaphoreCreateMutex();
    if (!q_) {
      // LittleFS writes can block for 1-2 s (block erase / GC when a segment rolls over). Records are queued
      // here and written by a low-priority task, so the radio/TDMA loop never waits on flash.
      q_ = xQueueCreate(kQueueLen, sizeof(TlmRec));
      xTaskCreatePinnedToCore(&AppLog::writerTask, "flog", 4096, this, 1, nullptr, 0);
    }
    if (!store_.begin(dir, legacyFile) || !ring_.open(&store_, sizeof(TlmRec), capacity)) { Serial.println("[log] open FAILED"); return false; }
    ok_ = true;
    Serial.printf("[log] %s: %lu/%lu records, session %lu, fs %u/%u KB, open %lu ms\n", path, (unsigned long)ring_.count(),
                  (unsigned long)ring_.capacity(), (unsigned long)ring_.session(),
                  (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024), (unsigned long)(millis() - t0));
    return true;
  }
  // Non-blocking: queues the record (drops and counts it if the writer is > kQueueLen records behind).
  bool append(const TlmRec& r) {
    if (!ok_) return false;
    if (q_) { if (xQueueSend(q_, &r, 0) == pdTRUE) return true; dropped_++; return false; }
    return appendNow(r);
  }
  uint32_t dropped() const { return dropped_; }
  uint32_t maxWriteUs() const { return maxWriteUs_; }
  void flush() { if (ok_) { Lock l(mtx_); ring_.flush(); } }
  // The ring and its LittleFS store are touched by the main loop (append) and by the async web task
  // (export / clear). Everything goes through this mutex.
  bool appendNow(const TlmRec& r) {
    uint32_t t0 = micros();
    Lock l(mtx_);
    bool w = ring_.append(&r);
    if (millis() - lastFlush_ > 5000) { lastFlush_ = millis(); ring_.flush(); }
    uint32_t dt = micros() - t0; if (dt > maxWriteUs_) maxWriteUs_ = dt;
    return w;
  }
  static void writerTask(void* arg) {
    auto* self = (AppLog*)arg; TlmRec r;
    for (;;) if (xQueueReceive(self->q_, &r, portMAX_DELAY) == pdTRUE) self->appendNow(r);
  }
  struct Lock {
    SemaphoreHandle_t m;
    explicit Lock(SemaphoreHandle_t x) : m(x) { if (m) xSemaphoreTake(m, portMAX_DELAY); }
    ~Lock() { if (m) xSemaphoreGive(m); }
  };
  Ring& ring() { return ring_; }
  // For callers that iterate the ring directly (Bluetooth export): hold this while calling ring().next().
  void lock() { if (mtx_) xSemaphoreTake(mtx_, portMAX_DELAY); }
  void unlock() { if (mtx_) xSemaphoreGive(mtx_); }
  bool clear() { if (!ok_) return false; Lock l(mtx_); return ring_.clear(); }
  bool ok() const { return ok_; }

  // Routes: GET /api/log/info, GET /api/log.{csv,kml,gpx}[?id=XXXX], POST /api/log/clear
  // `auth` gates every route (pass nullptr for open access).
  // `clearAuth` gates only POST /api/log/clear (defaults to `auth`).
  void addRoutes(AsyncWebServer& srv, bool (*auth)(AsyncWebServerRequest*), const char* title,
                 bool (*clearAuth)(AsyncWebServerRequest*) = nullptr) {
    auth_ = auth; title_ = title; clearAuth_ = clearAuth ? clearAuth : auth;
    srv.on("/api/log/info", HTTP_GET, [this](AsyncWebServerRequest* r) {
      if (auth_ && !auth_(r)) return;
      char b[200];
      snprintf(b, sizeof b, "{\"ok\":%s,\"count\":%lu,\"capacity\":%lu,\"session\":%lu,\"fs_used_kb\":%u,\"fs_total_kb\":%u}",
               ok_ ? "true" : "false", (unsigned long)ring_.count(), (unsigned long)ring_.capacity(),
               (unsigned long)ring_.session(), (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
      r->send(200, "application/json", b);
    });
    for (Format f : {Format::Csv, Format::Kml, Format::Gpx}) {
      static char paths[3][20];
      int i = (int)f;
      snprintf(paths[i], sizeof paths[i], "/api/log.%s", extension(f));
      srv.on(paths[i], HTTP_GET, [this, f](AsyncWebServerRequest* r) {
        if (auth_ && !auth_(r)) return;
        if (!ok_) { r->send(503, "text/plain", "log unavailable"); return; }
        { Lock l(mtx_); ring_.flush(); }
        int32_t id = r->hasParam("id") ? strtol(r->getParam("id")->value().c_str(), nullptr, 16) : -1;
        // shared_ptr: freed when the response is destroyed, including when the client disconnects mid-download
        // (the old raw pointer was only deleted on a clean finish, so every aborted download leaked it).
        auto ctx = std::make_shared<HttpExport>(ring_, f, id, title_);
        SemaphoreHandle_t m = mtx_;
        auto* resp = r->beginChunkedResponse(mimeType(f), [ctx, m](uint8_t* buf, size_t max, size_t) -> size_t {
          Lock l(m);
          return ctx->fill(buf, max > 1400 ? 1400 : max);   // bound the time the main loop can be held off
        });
        char cd[80];
        snprintf(cd, sizeof cd, "attachment; filename=\"%s-s%lu.%s\"", title_, (unsigned long)ring_.session(), extension(f));
        resp->addHeader("Content-Disposition", cd);
        r->send(resp);
      });
    }
    srv.on("/api/log/clear", HTTP_POST, [this](AsyncWebServerRequest* r) {
      if (clearAuth_ && !clearAuth_(r)) return;
      bool c; { Lock l(mtx_); c = ring_.clear(); }
      r->send(c ? 200 : 500, "text/plain", c ? "log cleared" : "clear failed");
    });
  }

 private:
  FsStore store_;
  Ring ring_;
  bool ok_ = false;
  uint32_t lastFlush_ = 0;
  SemaphoreHandle_t mtx_ = nullptr;
  QueueHandle_t q_ = nullptr;
  static constexpr int kQueueLen = 64;     // 32 s of records at 2 Hz
  volatile uint32_t dropped_ = 0, maxWriteUs_ = 0;
  bool (*auth_)(AsyncWebServerRequest*) = nullptr;
  bool (*clearAuth_)(AsyncWebServerRequest*) = nullptr;
  const char* title_ = "log";
};

}  // namespace flog
#endif
