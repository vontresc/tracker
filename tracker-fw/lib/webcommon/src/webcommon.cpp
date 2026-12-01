#include "webcommon.h"
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_mac.h>

#ifndef DEFAULT_AP_PASS
#error "DEFAULT_AP_PASS not defined; run tools/gen_netkey.sh (make keys)"
#endif

namespace web {

static AsyncWebServer s_server(80);
static AsyncWebSocket s_ws("/ws");
static Config s_cfg;
static bool s_running = false, s_ota = false;
static uint32_t s_lastStaTry = 0, s_lastCleanup = 0;
static String s_fwName;

static String macSuffix() {
  uint8_t m[6]; esp_read_mac(m, ESP_MAC_WIFI_SOFTAP);
  char b[8]; snprintf(b, sizeof b, "%02X%02X%02X", m[3], m[4], m[5]);
  return b;
}

Config loadConfig(const char* ns, const char* prefix) {
  Preferences p; p.begin(ns, true);
  Config c;
  c.apSsid = p.getString("ap_ssid", "");
  c.apPass = p.getString("ap_pass", DEFAULT_AP_PASS);
  c.staEnabled = p.getBool("sta_en", false);
  c.staSsid = p.getString("sta_ssid", "");
  c.staPass = p.getString("sta_pass", "");
  c.hostname = p.getString("host", "");
  p.end();
  if (!c.apSsid.length()) c.apSsid = String(prefix) + "-" + macSuffix();
  if (c.apPass.length() < 8) c.apPass = DEFAULT_AP_PASS;
  if (!c.hostname.length()) { c.hostname = prefix; c.hostname.toLowerCase(); }
  return c;
}

void saveConfig(const char* ns, const Config& c) {
  Preferences p; p.begin(ns, false);
  p.putString("ap_ssid", c.apSsid);
  p.putString("ap_pass", c.apPass);
  p.putBool("sta_en", c.staEnabled);
  p.putString("sta_ssid", c.staSsid);
  p.putString("sta_pass", c.staPass);
  p.putString("host", c.hostname);
  p.end();
}

bool requireAuth(AsyncWebServerRequest* req) {
  if (req->authenticate(s_cfg.adminUser.c_str(), s_cfg.apPass.c_str())) return true;
  req->requestAuthentication("tracker");
  return false;
}

static void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType t, void*, uint8_t*, size_t) {
  if (t == WS_EVT_CONNECT) Serial.printf("[ws] client %u connected (%u total)\n", c->id(), s_ws.count());
  else if (t == WS_EVT_DISCONNECT) Serial.printf("[ws] client %u gone\n", c->id());
}

static void addOta() {
  s_server.on("/update", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!requireAuth(r)) return;
    r->send(200, "text/html",
            "<!doctype html><meta name=viewport content='width=device-width'><title>Firmware update</title>"
            "<h3>Firmware update</h3><p>Upload a <code>firmware.bin</code> built for this board.</p>"
            "<form method=POST enctype=multipart/form-data><input type=file name=fw accept=.bin> "
            "<input type=submit value=Upload></form>");
  });
  s_server.on(
      "/update", HTTP_POST,
      [](AsyncWebServerRequest* r) {
        if (!requireAuth(r)) return;
        bool ok = !Update.hasError();
        auto* resp = r->beginResponse(ok ? 200 : 500, "text/plain", ok ? "OK, rebooting" : Update.errorString());
        resp->addHeader("Connection", "close");
        r->send(resp);
        if (ok) { delay(300); ESP.restart(); }
        s_ota = false;
      },
      [](AsyncWebServerRequest* r, const String& fn, size_t idx, uint8_t* data, size_t len, bool final) {
        if (!r->authenticate(s_cfg.adminUser.c_str(), s_cfg.apPass.c_str())) return;
        if (!idx) {
          s_ota = true;
          Serial.printf("[ota] start %s\n", fn.c_str());
          if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) Update.printError(Serial);
        }
        if (Update.isRunning() && Update.write(data, len) != len) Update.printError(Serial);
        if (final) {
          if (Update.end(true)) Serial.printf("[ota] done %u bytes\n", (unsigned)(idx + len));
          else Update.printError(Serial);
        }
      });
}

AsyncWebServer& begin(const Config& c, const char* fwName) {
  s_cfg = c; s_fwName = fwName;
  WiFi.persistent(false);
  WiFi.mode(c.staEnabled && c.staSsid.length() ? WIFI_AP_STA : WIFI_AP);
  WiFi.setHostname(c.hostname.c_str());
  bool apOk = WiFi.softAP(c.apSsid.c_str(), c.apPass.c_str(), 6, false, 4);   // ch 6, visible, max 4 clients
  WiFi.setTxPower(WIFI_POWER_11dBm);                                          // plenty at field range, less desense
  if (c.staEnabled && c.staSsid.length()) { WiFi.begin(c.staSsid.c_str(), c.staPass.c_str()); s_lastStaTry = millis(); }
  Serial.printf("[wifi] AP %s ssid=%s ip=%s  sta=%s\n", apOk ? "up" : "FAILED", c.apSsid.c_str(),
                WiFi.softAPIP().toString().c_str(), c.staEnabled ? c.staSsid.c_str() : "off");
  if (MDNS.begin(c.hostname.c_str())) { MDNS.addService("http", "tcp", 80); }

  s_ws.onEvent(onWsEvent);
  // Anything arriving on the STA interface (home Wi-Fi / phone hotspot — and therefore any internet relay
  // such as a Cloudflare tunnel) must authenticate, including the map page and the WebSocket.
  // Clients on the base's own WPA2 AP keep the existing behaviour (map open, settings/OTA need admin).
  s_server.addMiddleware([](AsyncWebServerRequest* r, ArMiddlewareNext next) {
    if (ON_STA_FILTER(r) && !r->authenticate(s_cfg.adminUser.c_str(), s_cfg.apPass.c_str())) {
      r->requestAuthentication("tracker");
      return;
    }
    next();
  });
  s_server.addHandler(&s_ws);
  addOta();
  s_server.on("/api/info", HTTP_GET, [](AsyncWebServerRequest* r) {
    char b[256];
    snprintf(b, sizeof b, "{\"fw\":\"%s\",\"built\":\"%s %s\",\"ap\":\"%s\",\"ap_ip\":\"%s\",\"sta_ip\":\"%s\",\"heap\":%u,\"ws\":%u}",
             s_fwName.c_str(), __DATE__, __TIME__, s_cfg.apSsid.c_str(), apIp().c_str(), staIp().c_str(),
             (unsigned)ESP.getFreeHeap(), (unsigned)s_ws.count());
    r->send(200, "application/json", b);
  });
  s_server.onNotFound([](AsyncWebServerRequest* r) { r->send(404, "text/plain", "not found"); });
  s_server.begin();
  s_running = true;
  return s_server;
}

AsyncWebSocket& ws() { return s_ws; }

void loop() {
  if (!s_running) return;
  uint32_t now = millis();
  if (now - s_lastCleanup > 1000) { s_lastCleanup = now; s_ws.cleanupClients(6); }
  if (s_cfg.staEnabled && s_cfg.staSsid.length() && WiFi.status() != WL_CONNECTED && now - s_lastStaTry > 15000) {
    s_lastStaTry = now;
    WiFi.disconnect(); WiFi.begin(s_cfg.staSsid.c_str(), s_cfg.staPass.c_str());
  }
}

// Per-client delivery: a single stalled client (e.g. a frozen background Chrome tab whose TCP window is
// full) must not block everyone else. Previously `availableForWriteAll()` gated the whole broadcast, so one
// stuck socket silenced every browser. Now: skip (and count) clients that can't take more, and drop clients
// that have been unwritable for too long so their buffers are freed.
static uint32_t s_wsDrops = 0, s_wsKicks = 0;
static uint32_t s_stuckSince[16] = {0};
void broadcast(const char* msg, size_t len) {
  if (!s_running || !s_ws.count()) return;
  // One shared, ref-counted payload for all clients (text(MessageBuffer*) would consume/delete it per client).
  auto buf = std::make_shared<std::vector<uint8_t>>((const uint8_t*)msg, (const uint8_t*)msg + len);
  uint32_t now = millis();
  for (auto& c : s_ws.getClients()) {
    if (c.status() != WS_CONNECTED) continue;
    uint8_t slot = c.id() & 15;
    if (c.canSend()) { c.text(buf); s_stuckSince[slot] = 0; continue; }
    s_wsDrops++;
    if (!s_stuckSince[slot]) s_stuckSince[slot] = now ? now : 1;
    else if (now - s_stuckSince[slot] > 8000) {         // unwritable for 8 s: kick it, browser will reconnect
      Serial.printf("[ws] client %u stalled, closing\n", c.id());
      c.close(); s_stuckSince[slot] = 0; s_wsKicks++;
    }
  }
}
uint32_t wsDrops() { return s_wsDrops; }
uint32_t wsKicks() { return s_wsKicks; }

size_t clientCount() { return s_running ? s_ws.count() : 0; }
String apIp() { return s_running ? WiFi.softAPIP().toString() : String(""); }
String staIp() { return (s_running && WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : String(""); }
const Config& config() { return s_cfg; }
bool otaInProgress() { return s_ota; }

void stop() {
  if (!s_running) return;
  s_ws.closeAll(); s_server.end(); MDNS.end();
  WiFi.softAPdisconnect(true); WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  s_running = false;
  Serial.println("[wifi] off");
}

bool running() { return s_running; }

}  // namespace web
