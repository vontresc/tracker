#include "radio_link.h"
#include <SPI.h>

namespace radio_link {

#if defined(BOARD_TBEAM_SUPREME)
static SPIClass s_spi(FSPI);
static SX1262 s_radio = new Module(RADIO_CS, RADIO_DIO1, RADIO_RST, RADIO_BUSY, s_spi);
#elif defined(BOARD_RAK4631)
static SPIClass s_spi(NRF_SPIM2, RADIO_MISO, RADIO_SCLK, RADIO_MOSI);   // SX1262 bus (default SPI = IO slot)
static SX1262 s_radio = new Module(RADIO_CS, RADIO_DIO1, RADIO_RST, RADIO_BUSY, s_spi);
#elif defined(BOARD_TECHO_PLUS)
static SPIClass& s_spi = SPI;                                            // variant SPI = radio; SPI1 = e-paper
static SX1262 s_radio = new Module(RADIO_CS, RADIO_DIO1, RADIO_RST, RADIO_BUSY, s_spi);
#else
static SPIClass s_spi(VSPI);
static SX1276 s_radio = new Module(RADIO_CS, RADIO_DIO0, RADIO_RST, RADIO_DIO1, s_spi);
#endif

static Settings s_set;
static volatile bool s_irq = false;
static bool s_listening = false;
static int16_t s_err = 0;
static uint32_t s_irqN = 0, s_rxErrN = 0;

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
static void IRAM_ATTR onIrq() { s_irq = true; }

bool begin(const Settings& s) {
  s_set = s;
#if defined(ARDUINO_ARCH_NRF52)
  s_spi.begin();
#else
  s_spi.begin(RADIO_SCLK, RADIO_MISO, RADIO_MOSI, RADIO_CS);
#endif
  ConfigLoRa_t cfg;
  cfg.frequency       = RADIOLIB_UNIT_MEGA_FLT(s.freqMHz);
  cfg.bandwidth       = RADIOLIB_UNIT_KILO_FLT(s.bwKHz);
  cfg.spreadingFactor = s.sf;
  cfg.codingRate      = s.cr;
  cfg.syncWord        = s.syncWord;
  cfg.power           = min<int8_t>(s.powerDbm, RADIO_MAX_DBM);
  cfg.preambleLength  = s.preamble;
#if defined(RADIO_IS_SX1262)
  s_radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
#endif
  s_err = s_radio.begin(cfg);
  if (s_err != RADIOLIB_ERR_NONE) return false;
#if defined(RADIO_IS_SX1262)
  s_radio.setDio2AsRfSwitch(true);
  s_radio.setCurrentLimit(140);
  s_radio.setDio1Action(onIrq);
#else
  s_radio.setDio0Action(onIrq, RISING);
#endif
  s_radio.setCRC(true);
  return true;
}

bool transmit(const uint8_t* data, size_t len) {
  s_err = s_radio.transmit(const_cast<uint8_t*>(data), len);
  s_irq = false;
  if (s_listening) s_radio.startReceive();
  return s_err == RADIOLIB_ERR_NONE;
}

void standby() { s_listening = false; s_irq = false; s_radio.standby(); }

void startListening() {
  s_listening = true;
  s_irq = false;
  s_err = s_radio.startReceive();
}

// Packet-ready detection. The DIO1 interrupt is the fast path, but on the Supreme tracker firmware it was
// found never to fire (chip IRQ flags showed RX_DONE, ISR count stayed 0 — the hwtest build with the same
// pins works), so while listening we also check the DIO1 pin and, every 10 ms, the chip's IRQ register.
static uint32_t s_pinHits = 0, s_spiHits = 0, s_lastSpiCheck = 0;
static bool packetReady() {
  if (s_irq) return true;
  if (!s_listening) return false;
  if (digitalRead(RADIO_DIO1)) { s_pinHits++; return true; }
  if (millis() - s_lastSpiCheck >= 10) {
    s_lastSpiCheck = millis();
#if defined(RADIO_IS_SX1262)
    if (s_radio.getIrqFlags() & RADIOLIB_SX126X_IRQ_RX_DONE) { s_spiHits++; return true; }
#endif
  }
  return false;
}

bool poll(RxPacket& out) {
  if (!packetReady()) return false;
  s_irq = false; s_irqN++;
  size_t len = s_radio.getPacketLength();
  if (len > sizeof(out.data)) len = sizeof(out.data);
  s_err = s_radio.readData(out.data, len);
  out.len = len;
  out.rssi = s_radio.getRSSI();
  out.snr = s_radio.getSNR();
  out.atMs = millis();
  s_radio.startReceive();
  if (s_err != RADIOLIB_ERR_NONE) s_rxErrN++;
  return s_err == RADIOLIB_ERR_NONE;
}

static uint32_t s_restarts = 0;
bool restart() {
  bool wasListening = s_listening;
  s_irq = false;
  s_radio.reset();
  bool ok = begin(s_set);
  s_restarts++;
  if (ok && wasListening) startListening();
  return ok;
}
uint32_t restarts() { return s_restarts; }

float airtimeMs(size_t len) { return s_radio.getTimeOnAir(len) / 1000.0f; }
const Settings& settings() { return s_set; }
int16_t lastError() { return s_err; }
void rxStats(uint32_t& i, uint32_t& e) { i = s_irqN; e = s_rxErrN; }
void rxPathStats(uint32_t& pin, uint32_t& spi) { pin = s_pinHits; spi = s_spiHits; }
// Debug: put the chip in RX for ms, then report raw IRQ flags (bit 1 RX_DONE, bit 2 PREAMBLE, bit 3 SYNC/HDR_VALID,
// bit 5 HEADER_ERR, bit 6 CRC_ERR) and the instantaneous RSSI. Bypasses our ISR entirely.
uint32_t rxProbe(uint32_t ms, float& rssiNow) {
  s_irq = false;
  s_radio.startReceive();
  uint32_t t0 = millis(), flags = 0;
  while (millis() - t0 < ms) { flags |= s_radio.getIrqFlags(); delay(5); }
  rssiNow = s_radio.getRSSI(false);
  if (!s_listening) s_radio.standby();
  return flags;
}
void chipState(uint32_t& st, uint32_t& irq, int& dio1, bool& latched) {
  st = 0; irq = s_radio.getIrqFlags();   // getStatus() is protected in RadioLib 8
  dio1 = digitalRead(RADIO_DIO1); latched = s_irq;
}

}  // namespace radio_link
