#include "epd_ui.h"
#include <Arduino.h>
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <math.h>
#include "board_pins.h"
#include "geo.h"

namespace ui {

// The panel is on SPI1 (P0.31 SCK / P0.29 MOSI); SPI is the SX1262.
static GxEPD2_BW<GxEPD2_154_D67, GxEPD2_154_D67::HEIGHT> s_epd(GxEPD2_154_D67(EPD_CS, EPD_DC, EPD_RST, EPD_BUSY));
static constexpr int W = 200, H = 200;
static const char* kStates[] = {"PAD", "BOOST", "COAST", "DESC", "LANDED", "?", "?", "--"};
static const char* kCmd[kCmdOptions] = {"Wi-Fi / BLE on", "Re-arm", "Power off"};
const char* cmdLabel(uint8_t o) { return o < kCmdOptions ? kCmd[o] : "?"; }

void begin(void (*busyCb)(const void*), uint8_t rotation) {
  s_epd.epd2.selectSPI(SPI1, SPISettings(4000000, MSBFIRST, SPI_MODE0));
  s_epd.init(0, true, 10, false);
  s_epd.epd2.setBusyCallback(busyCb);
  s_epd.setRotation(rotation);
  s_epd.setTextColor(GxEPD_BLACK);
  s_epd.setTextWrap(false);
}
void setRotation(uint8_t r) { s_epd.setRotation(r); }

// ---------- text helpers ----------
static void txt(int x, int y, const char* s, const GFXfont* f = nullptr) {
  s_epd.setFont(f); s_epd.setCursor(x, f ? y : y - 7); s_epd.print(s);   // y = baseline for both font kinds
}
static int txtW(const char* s, const GFXfont* f) {
  int16_t x1, y1; uint16_t w, h; s_epd.setFont(f); s_epd.getTextBounds(s, 0, 0, &x1, &y1, &w, &h); return w;
}
static void txtR(int xr, int y, const char* s, const GFXfont* f = nullptr) { txt(xr - txtW(s, f), y, s, f); }
static void txtC(int xc, int y, const char* s, const GFXfont* f = nullptr) { txt(xc - txtW(s, f) / 2, y, s, f); }
static void inv(int x, int y, int w, int h) { s_epd.fillRect(x, y, w, h, GxEPD_BLACK); s_epd.setTextColor(GxEPD_WHITE); }
static void norm() { s_epd.setTextColor(GxEPD_BLACK); }

static void fmtAge(uint32_t ms, char* o, size_t n) {
  if (ms < 120000) snprintf(o, n, "%lus", (unsigned long)(ms / 1000));
  else if (ms < 7200000) snprintf(o, n, "%lum", (unsigned long)(ms / 60000));
  else snprintf(o, n, "%.1fh", ms / 3600000.0f);
}

static void header(const Model& m, const char* title) {
  inv(0, 0, W, 16);
  txt(3, 12, title);
  char r[24];
  const char* s = m.src == nav::PosSource::GpsLive ? "GPS" : m.src == nav::PosSource::Fixed ? "FIX"
                : m.src == nav::PosSource::GpsStale ? "GPS?" : "NOPOS";
  int bat = constrain((int)lround((m.battV - 3.3f) / 0.9f * 100.0f), 0, 100);
  snprintf(r, sizeof r, "%s %s%d%%", s, m.usb ? "+" : "", bat);
  txtR(W - 3, 12, r);
  norm();
}

// Filled triangle arrow at (cx,cy) pointing toward angle a (deg, 0 = up), length len.
static void arrow(int cx, int cy, float a, int len, int half) {
  float r = a * (float)M_PI / 180.0f, s = sinf(r), c = cosf(r);
  int tx = cx + (int)(s * len), ty = cy - (int)(c * len);
  int bx = cx - (int)(s * len * 0.35f), by = cy + (int)(c * len * 0.35f);
  int lx = bx + (int)(c * half), ly = by + (int)(s * half), rx = bx - (int)(c * half), ry = by - (int)(s * half);
  s_epd.fillTriangle(tx, ty, lx, ly, cx, cy, GxEPD_BLACK);
  s_epd.fillTriangle(tx, ty, rx, ry, cx, cy, GxEPD_BLACK);
}

// ---------- NAV ----------
static void drawNav(const Model& m) {
  char l[40], d[20];
  if (!m.n) { header(m, "NAV"); txtC(W / 2, 100, "waiting for tracker", &FreeSansBold9pt7b); return; }
  const Trk& t = m.trk[m.sel];
  snprintf(l, sizeof l, "NAV %04X  %u/%u", t.id, m.sel + 1, m.n);
  header(m, l);

  // Radar (left): north-up, rings at 1/3, 2/3, 1 of the scale.
  const int cx = 56, cy = 72, R = 50;
  double maxR = 0;
  for (uint8_t i = 0; i < m.n; i++) if (m.trk[i].look) maxR = max(maxR, (double)m.trk[i].groundM);
  double scale = nav::radarScale(maxR);
  for (int k = 1; k <= 3; k++) s_epd.drawCircle(cx, cy, R * k / 3, GxEPD_BLACK);
  s_epd.drawFastHLine(cx - R, cy, 2 * R + 1, GxEPD_BLACK); s_epd.drawFastVLine(cx, cy - R, 2 * R + 1, GxEPD_BLACK);
  s_epd.fillRect(cx - 4, cy - R - 10, 9, 9, GxEPD_WHITE); txtC(cx, cy - R - 2, "N");
  nav::fmtDistance(scale, m.units, d, sizeof d); txt(0, cy + R + 9, d);
  for (uint8_t i = 0; i < m.n; i++) {
    const Trk& o = m.trk[i];
    if (!o.look) continue;
    float r = min(1.0, o.groundM / scale) * R, a = o.az * (float)M_PI / 180.0f;
    int x = cx + (int)(r * sinf(a)), y = cy - (int)(r * cosf(a));
    bool stale = o.ageMs > kStaleMs;
    if (i == m.sel) {
      s_epd.drawLine(cx, cy, x, y, GxEPD_BLACK);
      if (stale) s_epd.drawCircle(x, y, 5, GxEPD_BLACK); else s_epd.fillCircle(x, y, 5, GxEPD_BLACK);
    } else if (stale) s_epd.drawRect(x - 2, y - 2, 5, 5, GxEPD_BLACK);
    else s_epd.fillRect(x - 2, y - 2, 5, 5, GxEPD_BLACK);
  }
  s_epd.fillCircle(cx, cy, 2, GxEPD_BLACK);
  // walking: course-over-ground tick on the radar edge
  if (m.moving) {
    float a = m.courseDeg * (float)M_PI / 180.0f;
    s_epd.drawLine(cx + (int)(R * 0.8f * sinf(a)), cy - (int)(R * 0.8f * cosf(a)),
                   cx + (int)((R + 5) * sinf(a)), cy - (int)((R + 5) * cosf(a)), GxEPD_BLACK);
  }

  // Readout (right)
  const int xr = W - 2;
  if (t.look) {
    snprintf(l, sizeof l, "%03.0f", t.az); txtR(xr, 52, l, &FreeSansBold18pt7b);
    txtR(xr, 68, geo::compassPoint(t.az), &FreeSansBold9pt7b);
    snprintf(l, sizeof l, "el %+.0f deg", t.el); txtR(xr, 80, l);
    nav::fmtDistance(t.slantM, m.units, d, sizeof d); txtR(xr, 100, d, &FreeSansBold9pt7b);
    nav::fmtHeight(t.upM, m.units, d, sizeof d); snprintf(l, sizeof l, "hgt %s", d); txtR(xr, 113, l);
    nav::fmtDistance(t.groundM, m.units, d, sizeof d); snprintf(l, sizeof l, "gnd %s", d); txtR(xr, 125, l);
  } else {
    txtR(xr, 44, t.fix ? "BASE" : "TRACKER", &FreeSansBold9pt7b);
    txtR(xr, 62, t.fix ? "NO POS" : "NO FIX", &FreeSansBold9pt7b);
    snprintf(l, sizeof l, "trk sats %u", t.sats); txtR(xr, 80, l);
  }

  // Guidance strip: turn hint when walking (GPS course), otherwise a reminder that north is up.
  s_epd.drawFastHLine(0, 134, W, GxEPD_BLACK);
  if (t.look && m.moving) {
    double rel = nav::relativeBearing(t.az, m.courseDeg);
    arrow(24, 158, (float)rel, 20, 9);
    if (fabs(rel) < 10) snprintf(l, sizeof l, "AHEAD");
    else if (fabs(rel) > 170) snprintf(l, sizeof l, "BEHIND");
    else snprintf(l, sizeof l, "%s %.0f", rel > 0 ? "RIGHT" : "LEFT", fabs(rel));
    txt(52, strlen(l) > 6 ? 156 : 162, l, strlen(l) > 6 ? &FreeSansBold9pt7b : &FreeSansBold18pt7b);
    txt(52, 176, "from your walking course");
  } else if (t.look) {
    txt(4, 152, "North is up (no compass).");
    txt(4, 166, "Walk to get a turn arrow.");
  }

  // Footer: state, age, RSSI, tracker battery
  s_epd.drawFastHLine(0, 182, W, GxEPD_BLACK);
  char age[12]; fmtAge(t.ageMs, age, sizeof age);
  if (t.ageMs > kStaleMs) { inv(0, 183, W, 17); snprintf(l, sizeof l, "LOST %s  %.0fdBm%s", age, t.rssi, t.restored ? " (saved)" : ""); }
  else snprintf(l, sizeof l, "%s %s %.0fdBm %.2fV", kStates[t.state & 7], age, t.rssi, t.battV);
  txt(3, 195, l);
  norm();
}

// ---------- LIST ----------
static void drawList(const Model& m) {
  char l[40], d[20], age[12];
  header(m, "TRACKERS");
  if (!m.n) { txtC(W / 2, 100, "none received yet", &FreeSansBold9pt7b); return; }
  for (uint8_t i = 0; i < m.n; i++) {
    const Trk& t = m.trk[i];
    int y = 20 + i * 40;
    if (i == m.sel) { inv(0, y - 1, W, 38); }
    snprintf(l, sizeof l, "%04X", t.id); txt(4, y + 16, l, &FreeSansBold9pt7b);
    if (t.look) { snprintf(l, sizeof l, "%03.0f %s", t.az, geo::compassPoint(t.az)); nav::fmtDistance(t.slantM, m.units, d, sizeof d); }
    else { snprintf(l, sizeof l, "%s", t.fix ? "--" : "no fix"); d[0] = 0; }
    txt(56, y + 16, l, &FreeSansBold9pt7b);
    txtR(W - 4, y + 16, d, &FreeSansBold9pt7b);
    fmtAge(t.ageMs, age, sizeof age);
    snprintf(l, sizeof l, "%s  %s  %.0fdBm  %.2fV", t.ageMs > kStaleMs ? "LOST" : kStates[t.state & 7], age, t.rssi, t.battV);
    txt(4, y + 31, l);
    norm();
  }
  txt(4, 195, "BTN1: next tracker  hold: page");
}

// ---------- CMD ----------
static void drawCmd(const Model& m) {
  char l[40];
  header(m, "COMMAND");
  if (!m.n) { txtC(W / 2, 100, "no tracker", &FreeSansBold9pt7b); return; }
  snprintf(l, sizeof l, "to tracker %04X", m.trk[m.sel].id); txt(4, 36, l, &FreeSansBold9pt7b);
  for (uint8_t i = 0; i < kCmdOptions; i++) {
    int y = 48 + i * 28;
    if (i == m.cmdOpt) inv(0, y, W, 26);
    txt(8, y + 18, kCmd[i], &FreeSansBold9pt7b);
    norm();
  }
  if (m.cmdConfirm) { inv(0, 136, W, 22); txtC(W / 2, 152, "touch again to SEND", &FreeSansBold9pt7b); norm(); }
  else txt(4, 152, "BTN1: next   touch: select");
  txt(4, 176, m.cmdStatus[0] ? m.cmdStatus : "");
  txt(4, 195, "hold BTN1: next page");
}

// ---------- STATUS ----------
static void drawStatus(const Model& m) {
  char l[48], d[20];
  header(m, "BASE");
  int y = 32;
  snprintf(l, sizeof l, "pos %s (%s)", nav::toString(m.src), nav::toString(m.mode)); txt(4, y, l); y += 13;
  if (m.src != nav::PosSource::None) {
    snprintf(l, sizeof l, "%.5f %.5f", m.lat, m.lon); txt(4, y, l); y += 13;
    nav::fmtAltitude(m.alt, m.units, d, sizeof d); snprintf(l, sizeof l, "alt %s  sats %u", d, m.sats); txt(4, y, l); y += 13;
  } else { snprintf(l, sizeof l, "no GPS fix (sats %u)", m.sats); txt(4, y, l); y += 26; }
  snprintf(l, sizeof l, "bat %.2fV %s  %s", m.battV, m.usb ? "USB" : "", nav::toString(m.units)); txt(4, y, l); y += 18;
  txt(4, y, "Bluetooth", &FreeSansBold9pt7b); y += 15;
  snprintf(l, sizeof l, "%s %s", m.bleName, m.bleConn ? "connected" : m.bleAdv ? "advertising" : "off"); txt(4, y, l); y += 13;
  snprintf(l, sizeof l, "passkey %s", m.blePin); txt(4, y, l); y += 18;
  snprintf(l, sizeof l, "key %s", m.keyFp); txt(4, y, l); y += 13;
  snprintf(l, sizeof l, "log %lu/%lu", (unsigned long)m.logN, (unsigned long)m.logCap); txt(4, y, l); y += 13;
  snprintf(l, sizeof l, "badtag %lu replay %lu", (unsigned long)m.badTag, (unsigned long)m.replay); txt(4, y, l);
  txt(4, 195, "touch: Bluetooth on  hold: page");
}

void splash(const char* a, const char* b) {
  s_epd.setFullWindow();
  s_epd.firstPage();
  do {
    s_epd.fillScreen(GxEPD_WHITE);
    txtC(W / 2, 90, a, &FreeSansBold9pt7b);
    txtC(W / 2, 112, b);
  } while (s_epd.nextPage());
}

void draw(const Model& m, bool full) {
  if (full) s_epd.setFullWindow(); else s_epd.setPartialWindow(0, 0, W, H);
  s_epd.firstPage();
  do {
    s_epd.fillScreen(GxEPD_WHITE);
    norm();
    switch (m.page) {
      case Page::Nav: drawNav(m); break;
      case Page::List: drawList(m); break;
      case Page::Cmd: drawCmd(m); break;
      default: drawStatus(m); break;
    }
  } while (s_epd.nextPage());
}

void drawOff() {
  s_epd.setFullWindow();
  s_epd.firstPage();
  do {
    s_epd.fillScreen(GxEPD_WHITE);
    txtC(W / 2, 92, "OFF", &FreeSansBold18pt7b);
    txtC(W / 2, 118, "press BTN1 to wake");
  } while (s_epd.nextPage());
  s_epd.hibernate();
}

}  // namespace ui
