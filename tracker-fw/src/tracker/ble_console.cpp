#include "ble_console.h"
#include "board.h"
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include "proto.h"

namespace ble {

static const char* kNus = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char* kRx  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";   // central writes commands
static const char* kTx  = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";   // we notify replies

static NimBLEServer* s_srv = nullptr;
static NimBLECharacteristic* s_tx = nullptr;
static char s_name[16] = "Tracker", s_pin[7] = "000000";
static uint32_t s_pinNum = 0;
static volatile bool s_adv = false, s_flightLock = false, s_secure = false;
static volatile uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint32_t s_advUntil = 0;
static StreamBufferHandle_t s_in = nullptr;    // NimBLE host task -> loop(): received bytes
static String s_line;

// ---------------- reply stream: buffer in loop(), notify in MTU-sized chunks ----------------
class TxPrint : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* b, size_t n) override {
    if (!s_tx || s_conn == BLE_HS_CONN_HANDLE_NONE || !s_secure) return n;   // drop: nobody (authorised) listening
    size_t done = 0;
    while (done < n) {
      size_t mtu = s_srv ? s_srv->getPeerMTU(s_conn) : 23;
      size_t chunk = min<size_t>(n - done, (mtu > 23 ? mtu : 23) - 3);
      // notify() can fail while the controller's buffers are full: retry briefly instead of dropping bytes.
      for (int tries = 0; tries < 50; tries++) {
        if (s_tx->notify(b + done, chunk, s_conn)) break;
        delay(4);
      }
      done += chunk;
    }
    return n;
  }
};
static TxPrint s_print;

// ---------------- callbacks (run in the NimBLE host task) ----------------
class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer*, NimBLEConnInfo& ci) override {
    s_conn = ci.getConnHandle(); s_secure = false;
    Serial.println("[ble] connected; waiting for the central to pair");
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    s_conn = BLE_HS_CONN_HANDLE_NONE; s_secure = false;
    Serial.printf("[ble] disconnected (0x%02X)\n", reason & 0xFF);
    if (s_adv && !s_flightLock) NimBLEDevice::startAdvertising();
  }
  uint32_t onPassKeyDisplay() override { return s_pinNum; }
  void onAuthenticationComplete(NimBLEConnInfo& ci) override {
    s_secure = ci.isEncrypted() && ci.isAuthenticated();
    Serial.printf("[ble] pairing %s (encrypted %d, authenticated %d, bonded %d)\n", s_secure ? "OK" : "FAILED",
                  ci.isEncrypted(), ci.isAuthenticated(), ci.isBonded());
    if (!s_secure) s_srv->disconnect(ci);
  }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (s_in && v.size()) xStreamBufferSend(s_in, v.data(), v.size(), 0);
  }
};
static ServerCb s_srvCb;
static RxCb s_rxCb;

// Same derivation as the WisBlock tracker, so the passkey rule is one rule.
static void derivePin(uint16_t id, const uint8_t key[16]) {
  uint8_t msg[9] = {'b', 'l', 'e', '-', 'p', 'i', 'n', (uint8_t)(id >> 8), (uint8_t)id}, tag[proto::kTagLen];
  proto::computeTag(key, msg, sizeof msg, tag);
  uint32_t v = (uint32_t)tag[0] << 24 | (uint32_t)tag[1] << 16 | (uint32_t)tag[2] << 8 | tag[3];
  s_pinNum = v % 1000000UL;
  snprintf(s_pin, sizeof s_pin, "%06lu", (unsigned long)s_pinNum);
}

void begin(uint16_t id, const uint8_t netkey[16]) {
  snprintf(s_name, sizeof s_name, "Tracker-%04X", id);
  derivePin(id, netkey);
  s_in = xStreamBufferCreate(512, 1);
  NimBLEDevice::init(s_name);
  NimBLEDevice::setPower(0);                                        // dBm: short-range config link
  NimBLEDevice::setMTU(247);
  NimBLEDevice::setSecurityAuth(true, true, true);                  // bond, MITM, LE Secure Connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);           // we "display" a fixed passkey
  NimBLEDevice::setSecurityPasskey(s_pinNum);

  s_srv = NimBLEDevice::createServer();
  s_srv->setCallbacks(&s_srvCb);
  s_srv->advertiseOnDisconnect(false);                              // we decide (window + flight lock)
  NimBLEService* svc = s_srv->createService(kNus);
  s_tx = svc->createCharacteristic(kTx, NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::READ_ENC |
                                             NIMBLE_PROPERTY::READ_AUTHEN);
  NimBLECharacteristic* rx = svc->createCharacteristic(kRx, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR |
                                                                NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN);
  rx->setCallbacks(&s_rxCb);
  svc->start();

  // Same layout as the WisBlock: flags + 128-bit NUS UUID in the advertisement (21 of 31 bytes), name in the
  // scan response. Chrome's chooser filters on either, and macOS caches the name from the scan response.
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  ad.addServiceUUID(kNus);
  sr.setName(s_name);
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  adv->enableScanResponse(true);
  advertise(true);
  Serial.printf("[ble] '%s' advertising for %u min  passkey %s  (USB: ble pin)\n", s_name, kAdvMinutes, s_pin);
}

void advertise(bool on) {
  if (!s_srv) return;
  if (on && s_flightLock) { Serial.println("[ble] not advertising: in flight"); return; }
  if (on) {
    s_advUntil = millis() + kAdvMinutes * 60000UL;
    if (!s_adv && s_conn == BLE_HS_CONN_HANDLE_NONE) NimBLEDevice::startAdvertising();
    s_adv = true;
  } else {
    NimBLEDevice::stopAdvertising();
    s_adv = false;
  }
}

void setFlightLock(bool inFlight) {
  if (inFlight == s_flightLock) return;
  s_flightLock = inFlight;
  if (inFlight && s_srv) {
    advertise(false);
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) s_srv->disconnect(s_conn);
    Serial.println("[ble] off for flight");
  }
}

// USB power (bench / pad prep): keep advertising the whole time. On battery: the kAdvMinutes window, which a
// connected page keeps extending. The flight lock-out (setFlightLock) always wins.
void loop() {
  if (!s_srv) return;                         // BLE never started (e.g. NO_BLE build)
  static uint32_t lastChk = 0;
  if (millis() - lastChk < 1000) return;
  lastChk = millis();
  bool usb = board::pmuStatus().vbusMv > 4000;
  bool idle = s_conn == BLE_HS_CONN_HANDLE_NONE;
  if (!idle || usb) s_advUntil = millis() + kAdvMinutes * 60000UL;
  if (usb && !s_adv && !s_flightLock) { advertise(true); Serial.println("[ble] USB power: advertising until unplugged"); }
  if (s_adv && idle && (int32_t)(millis() - s_advUntil) >= 0) {
    advertise(false);
    Serial.println("[ble] advertising window over (USB: ble on)");
  }
}

bool readLine(String& line) {
  if (!s_in) return false;
  char b[64]; size_t n;
  while ((n = xStreamBufferReceive(s_in, b, sizeof b, 0)) > 0) {
    for (size_t i = 0; i < n; i++) {
      char c = b[i];
      if (c == '\n' || c == '\r') { if (s_line.length()) { line = s_line; s_line = ""; return true; } }
      else if (s_line.length() < 120) s_line += c;
    }
  }
  return false;
}

void forget() {
  if (s_srv && s_conn != BLE_HS_CONN_HANDLE_NONE) { s_srv->disconnect(s_conn); delay(200); }
  NimBLEDevice::deleteAllBonds();
  Serial.println("[ble] all bonds cleared");
}

bool advertising() { return s_adv; }
bool connected() { return s_conn != BLE_HS_CONN_HANDLE_NONE; }
const char* name() { return s_name; }
const char* pin() { return s_pin; }
Print& stream() { return s_print; }

}  // namespace ble
