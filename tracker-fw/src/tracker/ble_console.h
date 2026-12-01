// Bluetooth LE config link for the T-Beam Supreme tracker — same protocol as the WisBlock tracker
// (src/tracker_rak/ble_console.*), so web/tracker_ble/index.html works with both:
//   * Nordic UART Service, advertised as "Tracker-XXXX" (XXXX = tracker ID)
//   * encrypted + MITM link required (static 6-digit passkey = HMAC(netkey, "ble-pin"|id) % 1e6)
//   * advertises while on USB; on battery for kAdvMinutes after boot / "ble on" / base "Wi-Fi on" uplink; never in flight
// Built on NimBLE (smaller than Bluedroid, coexists with the Wi-Fi AP on the ESP32-S3).
#pragma once
#include <Arduino.h>

namespace ble {
constexpr uint16_t kAdvMinutes = 10;

void begin(uint16_t id, const uint8_t netkey[16]);
void loop();
void advertise(bool on);
bool advertising();
bool connected();
const char* name();
const char* pin();
void forget();
void setFlightLock(bool inFlight);
bool readLine(String& line);       // a complete command received over BLE
Print& stream();                   // replies (chunked to the negotiated MTU)
}  // namespace ble
