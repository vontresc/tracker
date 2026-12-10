// GNSS navigation-database persistence for the WisBlock tracker (faster first fix after power-off).
// The RAK12500's ZOE-M8Q has no backup battery and no flash of its own, and 3V3_S (its only supply) is
// switched off with the tracker, so every power-up was a cold start (~30 s open sky, minutes under cover).
// Here the receiver's database (UBX-MGA-DBD: ephemeris, almanac, health, iono, ...) is dumped to two
// A/B slots of internal flash and streamed back at boot with MGA-ACK flow control.
//
// Flash: slots A = 0x78000, B = 0x7B000, 12 KB each, between the app image (~0x5E000) and cfgstore (0x7E000).
// Writes go through flash_nrf5x under the InternalFS lock (same rule as flog_iflash.h: that page cache is
// shared with the Bluetooth bond store). Runtime saves write one 4 KB page per NAV-PVT gap so the CPU halt
// of a page erase can't overrun the GNSS UART; the header page goes last, so a cut save leaves the old slot.
#pragma once
#include <Arduino.h>
#include "ubx_port.h"

namespace navdb {

struct Meta { uint32_t unixS; int32_t lat_e7, lon_e7, alt_cm; };

void begin(ubx::Port& gnss);           // find the newest valid slot (call after beginGnss)
// Restore: streams the saved frames back, one at a time, each after the previous one's MGA-ACK.
void startRestore();
bool restoring();
// Dump: polls MGA-DBD and captures the reply in RAM; the image is written to flash afterwards.
bool startDump(const Meta& m);         // false if busy or restoring
bool busy();                           // capture or flash write in progress
// Call every loop. gap = a NAV-PVT frame just arrived (the receiver is silent for ~400 ms: safe for a page op).
void loop(bool gap);
// Blocking dump + write (power-off). Returns true if a new image was stored.
bool saveNow(const Meta& m, uint32_t timeoutMs = 12000);
void status(Print& out);               // one JSON line

}  // namespace navdb
