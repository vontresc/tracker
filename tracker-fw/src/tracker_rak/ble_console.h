// Bluetooth LE config link for the WisBlock tracker (nRF52 has no Wi-Fi).
// Exposes the serial console over the Nordic UART Service, so the same text commands work from the
// Web Bluetooth page (web/tracker_ble/index.html) as from USB.
//
// Security: the UART service requires an encrypted, MITM-authenticated link (LE Secure Connections with a
// static 6-digit passkey). Unpaired centrals can see the advertisement but cannot read or write anything.
// The passkey is derived from the device ID + network key, printed on USB at boot (`ble pin`), and is
// never sent over the air. Bonds are kept, so a phone pairs once.
//
// Advertising: always on while USB-powered; on battery, on for kAdvMinutes after boot, then off to save power and stay quiet in flight. It can be
// turned back on with `ble on` (USB), the base's "Wi-Fi on" uplink command, or a power cycle. It never
// advertises once the flight state machine leaves PAD (see loop()).
#pragma once
#include <Arduino.h>

namespace ble {
constexpr uint16_t kAdvMinutes = 10;

// Advertised name is "<prefix>-<id hex>" (tracker: "Tracker-0002"; T-Echo base: "TrackerBase-XXXX").
void begin(const char* name, uint16_t id, const uint8_t netkey[16], const char* prefix = "Tracker");
void loop();                               // advertising timeout, flight lock-out
void advertise(bool on);
bool advertising();
bool connected();
const char* name();
const char* pin();
void forget();                             // delete every stored pairing (USB only)
void setFlightLock(bool inFlight);         // true = stop advertising and drop the link (BOOST..DESCENT)
// Line-based input: returns true and fills `line` with each complete command received over BLE.
bool readLine(String& buf, String& line);
Print& stream();                           // replies go here (buffered, chunked to the MTU)
}  // namespace ble
