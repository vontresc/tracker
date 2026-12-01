// Shared WiFi + web plumbing for tracker and base (Phase 3).
//  - WPA2 soft-AP (SSID "<prefix>-<last 3 MAC bytes>", password from NVS or build default)
//  - optional STA to a phone hotspot (AP+STA) so the browser can fetch map tiles (D2 option B)
//  - ESPAsyncWebServer on :80, WebSocket at /ws, OTA firmware upload at /update (TR-11/BS-12)
//  - HTTP Basic auth on config + OTA endpoints (NF-05)
//  - mDNS: http://<hostname>.local
#pragma once
#include <Arduino.h>
#include <ESPAsyncWebServer.h>

namespace web {

struct Config {
  String apSsid;          // empty -> "<prefix>-XXXXXX"
  String apPass;          // >= 8 chars
  bool   staEnabled = false;
  String staSsid, staPass;
  String hostname;        // mDNS name (no ".local")
  String adminUser = "admin";
};

// Load config from NVS namespace `ns`; fills defaults using `prefix`.
Config loadConfig(const char* ns, const char* prefix);
void saveConfig(const char* ns, const Config& c);

// Start WiFi, web server, WebSocket, OTA, mDNS. Returns the server so apps can add routes.
AsyncWebServer& begin(const Config& c, const char* fwName);
AsyncWebSocket& ws();

// Call from loop(): cleans up WS clients, reconnects STA.
void loop();

// Broadcast a text frame to all WS clients (drops if a client's queue is full).
void broadcast(const char* msg, size_t len);
inline void broadcast(const String& s) { broadcast(s.c_str(), s.length()); }
size_t clientCount();
uint32_t wsDrops();      // messages skipped because a client couldn't take them
uint32_t wsKicks();      // stalled clients force-closed

// Auth helper for app routes: returns true if authorised, otherwise sends 401.
bool requireAuth(AsyncWebServerRequest* req);

// Status helpers
String apIp();
String staIp();          // "" if not connected
const Config& config();
bool otaInProgress();

// Turn WiFi fully off (tracker TR-08 auto-off) / back on.
void stop();
bool running();

}  // namespace web
