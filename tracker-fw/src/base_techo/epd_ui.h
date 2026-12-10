// E-paper UI for the T-Echo Plus handheld base: a simplified version of the base web UI on the 200x200
// 1.54" panel (GDEY0154D67). The renderer only sees a plain Model snapshot filled in by main.cpp, so the
// busy-wait callback (which services the radio while the panel refreshes) can change live state freely.
//
// Pages (BUTTON1 hold = next page):
//   NAV    north-up radar + bearing/compass point/elevation + distance; turn hint from GPS course when walking
//   LIST   every tracker: bearing, distance, packet age
//   CMD    uplink commands to the selected tracker (BUTTON1 = next option, touch = send)
//   STATUS base position, battery, Bluetooth name/passkey, key fingerprint, log, error counters
#pragma once
#include <stdint.h>
#include "nav.h"

namespace ui {

enum class Page : uint8_t { Nav = 0, List, Cmd, Status, Count };
constexpr uint8_t kMaxTrk = 4;
constexpr uint32_t kStaleMs = 10000;
constexpr uint8_t kCmdOptions = 3;

struct Trk {
  uint16_t id = 0;
  bool look = false;                 // az/el/range valid (tracker fix + base position)
  float az = 0, el = 0, slantM = 0, groundM = 0, upM = 0;
  bool fix = false, restored = false;
  uint8_t sats = 0, state = 7;
  uint32_t ageMs = 0;
  float rssi = 0, battV = 0, climb = 0;
};

struct Model {
  Page page = Page::Nav;
  nav::Units units = nav::Units::Imperial;
  uint8_t n = 0, sel = 0;
  Trk trk[kMaxTrk];
  nav::PosSource src = nav::PosSource::None;
  nav::PosMode mode = nav::PosMode::Auto;
  double lat = 0, lon = 0, alt = 0;
  uint8_t sats = 0;
  bool moving = false;               // walking fast enough for the GPS course to be meaningful
  float courseDeg = 0;
  float battV = 0;
  bool usb = false;
  const char* bleName = "";
  const char* blePin = "";
  bool bleAdv = false, bleConn = false;
  const char* keyFp = "";
  uint32_t logN = 0, logCap = 0, badTag = 0, replay = 0;
  uint8_t cmdOpt = 0;
  bool cmdConfirm = false;
  char cmdStatus[40] = "";
};

void begin(void (*busyCb)(const void*), uint8_t rotation);
void setRotation(uint8_t r);
void splash(const char* line1, const char* line2);
void draw(const Model& m, bool full);
void drawOff();                      // last image before System OFF (e-paper keeps it with no power)
const char* cmdLabel(uint8_t opt);

}  // namespace ui
