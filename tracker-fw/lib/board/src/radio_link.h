// Thin RadioLib wrapper: same modem settings on SX1262 (Supreme) and SX1276 (T-Beam 1.1).
#pragma once
#include <Arduino.h>
#include <RadioLib.h>
#include "board_pins.h"

namespace radio_link {

struct Settings {
  float    freqMHz   = LORA_FREQ_MHZ;
  float    bwKHz     = LORA_BW_KHZ;
  uint8_t  sf        = LORA_SF;
  uint8_t  cr        = LORA_CR;
  uint8_t  syncWord  = LORA_SYNC_WORD;
  uint16_t preamble  = LORA_PREAMBLE;
  int8_t   powerDbm  = 17;
};

struct RxPacket {
  uint8_t  data[64];
  size_t   len = 0;
  float    rssi = 0, snr = 0;
  uint32_t atMs = 0;
};

bool begin(const Settings& s);
bool transmit(const uint8_t* data, size_t len);   // blocking; returns to RX afterwards if listening
void startListening();
void standby();                                    // stop listening (tracker: between uplink windows)
bool poll(RxPacket& out);                          // non-blocking; true if a valid-CRC packet arrived
bool restart();                                    // full re-init with the current settings (+ RX if listening)
uint32_t restarts();
float airtimeMs(size_t len);
const Settings& settings();
int16_t lastError();
// Receive diagnostics: every DIO1 interrupt consumed by poll(), and how many of those failed readData (CRC etc.).
void rxStats(uint32_t& irqs, uint32_t& errs);
void rxPathStats(uint32_t& pinHits, uint32_t& spiHits);   // how packets were noticed when the ISR missed them
// Raw chip state for debugging: SX126x status byte and IRQ flags, the DIO1 pin level, and the IRQ latch.
// Debug: blocking receive (RadioLib receive()). Returns the RadioLib error code (0 = packet).
uint32_t rxProbe(uint32_t ms, float& rssiNow);
int16_t receiveBlocking(uint8_t* buf, size_t len, uint32_t timeoutMs);
void chipState(uint32_t& status, uint32_t& irqFlags, int& dio1, bool& latched);

}  // namespace radio_link
