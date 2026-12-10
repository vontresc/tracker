#include "ble_console.h"
#include "board.h"
#include <bluefruit.h>
#include "kvstore.h"
#include "netkey.h"
#include "proto.h"

namespace ble {

static BLEUart s_uart;
static BLEDis s_dis;
static char s_name[24] = "Tracker";
static char s_pin[7] = "000000";
static bool s_adv = false, s_flightLock = false, s_started = false;
static uint32_t s_advUntil = 0;
static uint16_t s_conn = BLE_CONN_HANDLE_INVALID;

// Static passkey from HMAC(netkey, "ble-pin" | id): stable per device, different on every tracker,
// and unknown to anyone without the network key (secrets.ini) or USB access.
static void derivePin(uint16_t id, const uint8_t key[proto::kKeyLen]) {
  uint8_t msg[9] = {'b', 'l', 'e', '-', 'p', 'i', 'n', (uint8_t)(id >> 8), (uint8_t)id}, tag[proto::kTagLen];
  proto::computeTag(key, msg, sizeof msg, tag);
  uint32_t v = (uint32_t)tag[0] << 24 | (uint32_t)tag[1] << 16 | (uint32_t)tag[2] << 8 | tag[3];
  snprintf(s_pin, sizeof s_pin, "%06lu", (unsigned long)(v % 1000000UL));
}

static void onConnect(uint16_t h) {
  s_conn = h;
  // Don't call requestPairing() here: macOS/Chrome start encryption themselves when they touch the
  // protected UART characteristics, and a peripheral-initiated request at the same moment collides
  // (seen as disconnect 0x3D, MIC failure).
  Serial.println("[ble] connected; waiting for the central to pair");
}
static void onDisconnect(uint16_t, uint8_t reason) {
  s_conn = BLE_CONN_HANDLE_INVALID;
  Serial.printf("[ble] disconnected (0x%02X)\n", reason);
}
static void onSecured(uint16_t h) {
  BLEConnection* c = Bluefruit.Connection(h);
  ble_gap_conn_sec_mode_t m = c ? c->getSecureMode() : ble_gap_conn_sec_mode_t{};
  Serial.printf("[ble] link secured (mode %u level %u)\n", m.sm, m.lv);
}
static void onPairComplete(uint16_t h, uint8_t status) {
  Serial.printf("[ble] pairing %s (0x%02X)\n", status == BLE_GAP_SEC_STATUS_SUCCESS ? "OK" : "FAILED", status);
  if (status != BLE_GAP_SEC_STATUS_SUCCESS) { BLEConnection* c = Bluefruit.Connection(h); if (c) c->disconnect(); }
}

void begin(const char* name, uint16_t id, const uint8_t netkey[16], const char* prefix) {
  snprintf(s_name, sizeof s_name, "%s-%04X", prefix, id);
  (void)name;
  derivePin(id, netkey);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);  // larger MTU: fewer packets per reply
  Bluefruit.begin();
  Bluefruit.setTxPower(0);                       // short-range config link only
  Bluefruit.setName(s_name);
  Bluefruit.autoConnLed(false);                  // the LEDs are used for GPS/TX status
  Bluefruit.Security.setIOCaps(true, false, false);   // "display only": we show a fixed passkey
  Bluefruit.Security.setMITM(true);
  Bluefruit.Security.setPIN(s_pin);
  Bluefruit.Security.setSecuredCallback(onSecured);
  Bluefruit.Security.setPairCompleteCallback(onPairComplete);
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  // One-time: drop bonds inherited from the factory Meshtastic firmware. Only if the marker is truly
  // absent; if the settings store can't be read, leave the bonds alone rather than wiping them every boot.
  { KvStore kv;
    if (kv.begin("ble", false) && kv.getBytesLength("bondsv") == 0) {
      Bluefruit.Periph.clearBonds(); kv.putUChar("bondsv", 1); Serial.println("[ble] cleared old bonds (one-time)");
    } }

  s_dis.setManufacturer("tracker-fw");
  s_dis.setModel(BOARD_NAME);
  s_dis.begin();

  s_uart.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
  s_uart.bufferTXD(false);   // see LinkOut: the library's TX FIFO reorders/truncates writes longer than the MTU
  s_uart.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(s_uart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(160, 800);   // 100 ms fast, 500 ms slow (units of 0.625 ms)
  Bluefruit.Advertising.setFastTimeout(30);
  s_started = true;
  advertise(true);
  Serial.printf("[ble] '%s' advertising for %u min  passkey %s  (USB: ble pin)\n", s_name, kAdvMinutes, s_pin);
}

void advertise(bool on) {
  if (!s_started) return;
  if (on && s_flightLock) { Serial.println("[ble] not advertising: in flight"); return; }
  if (on) {
    s_advUntil = millis() + kAdvMinutes * 60000UL;
    if (!s_adv) { Bluefruit.Advertising.restartOnDisconnect(true); Bluefruit.Advertising.start(0); }
    s_adv = true;
  } else {
    Bluefruit.Advertising.restartOnDisconnect(false);
    Bluefruit.Advertising.stop();
    s_adv = false;
  }
}

void setFlightLock(bool inFlight) {
  if (inFlight == s_flightLock) return;
  s_flightLock = inFlight;
  if (inFlight) {
    advertise(false);
    if (s_conn != BLE_CONN_HANDLE_INVALID) { BLEConnection* c = Bluefruit.Connection(s_conn); if (c) c->disconnect(); }
    Serial.println("[ble] off for flight");
  }
}

// USB power (bench / pad prep): keep advertising the whole time. On battery: the kAdvMinutes window, which a
// connected page keeps extending. The flight lock-out (setFlightLock) always wins.
void loop() {
  static uint32_t lastChk = 0;
  if (millis() - lastChk < 1000) return;
  lastChk = millis();
  bool usb = board::pmuStatus().vbusMv > 4000;
  bool idle = s_conn == BLE_CONN_HANDLE_INVALID;
  if (!idle || usb) s_advUntil = millis() + kAdvMinutes * 60000UL;
  if (usb && !s_adv && !s_flightLock) { advertise(true); Serial.println("[ble] USB power: advertising until unplugged"); }
  if (s_adv && idle && (int32_t)(millis() - s_advUntil) >= 0) {
    advertise(false);
    Serial.println("[ble] advertising window over (USB: ble on)");
  }
}

bool advertising() { return s_adv; }
bool connected() { return s_conn != BLE_CONN_HANDLE_INVALID; }
const char* name() { return s_name; }
const char* pin() { return s_pin; }
void forget() {
  if (s_conn != BLE_CONN_HANDLE_INVALID) { BLEConnection* c = Bluefruit.Connection(s_conn); if (c) c->disconnect(); delay(200); }
  Bluefruit.Periph.clearBonds();
  Serial.println("[ble] all bonds cleared");
}

bool readLine(String& buf, String& line) {
  while (s_uart.available()) {
    char c = s_uart.read();
    if (c == '\n' || c == '\r') { if (buf.length()) { line = buf; buf = ""; return true; } }
    else if (buf.length() < 120) buf += c;
  }
  return false;
}

// Replies go out as notifications of at most (MTU - 3) bytes, in order. BLEUart's own buffered write is not
// safe for our 150-400 byte JSON lines: it fills its 247-byte FIFO, notifies one MTU's worth from the FIFO,
// then notifies the rest of the call's data directly, ahead of whatever was still queued in the FIFO, and
// notify() silently cuts anything past 247 bytes. Lines arrived scrambled and the web page's JSON.parse
// dropped them (2026-12-08: "gps" 324 B and "stats" 394 B never showed up on the T-Echo page).
class LinkOut : public Print {
 public:
  size_t write(uint8_t b) override { return write(&b, 1); }
  size_t write(const uint8_t* p, size_t n) override {
    if (s_conn == BLE_CONN_HANDLE_INVALID) return 0;
    BLEConnection* c = Bluefruit.Connection(s_conn);
    if (!c) return 0;
    size_t chunk = c->getMtu() > 3 ? c->getMtu() - 3 : 20, done = 0;
    while (done < n) {
      size_t k = min(chunk, n - done);
      if (!s_uart.write(s_conn, p + done, k)) break;    // no TX buffer within the library timeout: drop the rest
      done += k;
    }
    return done;
  }
};
static LinkOut s_out;
Print& stream() { return s_out; }

}  // namespace ble
