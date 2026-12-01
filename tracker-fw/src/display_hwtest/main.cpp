// LilyGO TTGO T5S e-paper hwtest (BS-15 remote display) with panel auto-detect.
// Board: ESP32-D0WDQ6, CP2104. Pins from SoftRF SkyView Platform_ESP32.h (T5S):
//   EPD SPI MOSI 23, SCK 18, CS 5, (MISO 12) ; DC 17, RST 16, BUSY 4
//   Buttons MODE 37, UP 38, DOWN 39 (input-only GPIOs, external pull-ups) ; green LED 22
//
// Panel detection: read controller OTP register 0x2D (SoftRF method) -> W3 vs T91.
// Serial: 'p' = auto-detect, '0' = force W3, '1' = force T91, 'f' = full refresh, 'n' = next page.
#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <GxEPD2_BW.h>
#include <Fonts/FreeMonoBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <math.h>
#include "geo.h"
#include "nav.h"

// T5 V2.x (incl. T5_V2.7_2.7 / V2.4 layout): GPIO12 = EPD_PWR_EN (panel HV supply). MISO unused (-1).
static constexpr int kMosi = 23, kSck = 18, kMiso = -1, kCs = 5, kDc = 17, kRst = 16, kBusy = 4, kEpdPwr = 12;
static constexpr uint32_t kSpiHz = 1000000;   // 1 MHz: slow + robust for the ribbon test
static constexpr int kBtnMode = 37, kBtnUp = 38, kBtnDown = 39, kLed = 26;   // V2.4 LED on 26

// ---- candidate panels (all 2.13"/2.7"/2.9" monochrome variants LilyGO has shipped on T5/T5S) ----
GxEPD2_BW<GxEPD2_270, GxEPD2_270::HEIGHT>                         d270(GxEPD2_270(kCs, kDc, kRst, kBusy));
GxEPD2_BW<GxEPD2_270_GDEY027T91, GxEPD2_270_GDEY027T91::HEIGHT>   d270t91(GxEPD2_270_GDEY027T91(kCs, kDc, kRst, kBusy));
GxEPD2_BW<GxEPD2_213_BN, GxEPD2_213_BN::HEIGHT>                   d213bn(GxEPD2_213_BN(kCs, kDc, kRst, kBusy));
GxEPD2_BW<GxEPD2_213_B74, GxEPD2_213_B74::HEIGHT>                 d213b74(GxEPD2_213_B74(kCs, kDc, kRst, kBusy));
GxEPD2_BW<GxEPD2_290_T94_V2, GxEPD2_290_T94_V2::HEIGHT>           d290t94(GxEPD2_290_T94_V2(kCs, kDc, kRst, kBusy));

struct Candidate {
  const char* name;
  Adafruit_GFX* gfx;
  GxEPD2_EPD* epd;
  int busyActive;          // level that means "busy"
  uint16_t nominalMs;      // driver's full_refresh_time
  void (*init)();
  void (*clear)();
  void (*refresh)(bool partial);
  void (*fillWhite)();
  void (*setPartial)(int16_t x, int16_t y, int16_t w, int16_t h);
  void (*setFull)();
  bool (*nextPage)();
  void (*firstPage)();
};

#define CAND(obj, label, busyLvl, T) {                                                         \
  label, &obj, &obj.epd2, busyLvl, T::full_refresh_time,                                      \
  [] { obj.epd2.selectSPI(SPI, SPISettings(kSpiHz, MSBFIRST, SPI_MODE0)); obj.init(115200, true, 10, false); }, \
  [] { obj.clearScreen(); },                                                                  \
  [](bool p) { obj.display(p); },                                                             \
  [] { obj.fillScreen(GxEPD_WHITE); },                                                        \
  [](int16_t x, int16_t y, int16_t w, int16_t h) { obj.setPartialWindow(x, y, w, h); },       \
  [] { obj.setFullWindow(); },                                                                \
  [] { return obj.nextPage(); },                                                              \
  [] { obj.firstPage(); } }

static Candidate kCands[] = {
  CAND(d270,    "GDEW027W3 2.7\" 176x264 (T5S std)",  LOW,  GxEPD2_270),
  CAND(d270t91, "GDEY027T91 2.7\" 176x264 (T5S new)", HIGH, GxEPD2_270_GDEY027T91),
  CAND(d213bn,  "DEPG0213BN 2.13\" 128x250",          HIGH, GxEPD2_213_BN),
  CAND(d213b74, "GDEM0213B74 2.13\" 128x250",         HIGH, GxEPD2_213_B74),
  CAND(d290t94, "GDEM029T94 2.9\" 128x296",           HIGH, GxEPD2_290_T94_V2),
};
static constexpr int kNumCands = sizeof(kCands) / sizeof(kCands[0]);

static Preferences prefs;
static int panel = -1;
static int page = 0;
static uint32_t lastDraw = 0, partials = 0;
static nav::Units units = nav::Units::Imperial;
static uint32_t btnCount[3] = {0, 0, 0};

// Panel identification, same method as SoftRF SkyView (Platform_ESP32.cpp ESP32_EPD_ident):
// read 11 bytes of controller register 0x2D over bit-banged 3-wire SPI (MOSI turned around as input).
//   W3  (IL91874 class): all 0xFF (or all 0x00)      -> GxEPD2_270
//   T91 (SSD1680 class): e.g. 00 00 40 20 10 00 40 01 -> GxEPD2_270_GDEY027T91
static void bbOut(uint8_t v) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(kMosi, (v >> i) & 1); delayMicroseconds(2);
    digitalWrite(kSck, HIGH); delayMicroseconds(2); digitalWrite(kSck, LOW);
  }
}
static uint8_t bbIn() {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(kSck, HIGH); delayMicroseconds(2);
    v = (v << 1) | digitalRead(kMosi);
    digitalWrite(kSck, LOW); delayMicroseconds(2);
  }
  return v;
}
static void readReg(uint8_t reg, uint8_t* buf, size_t n) {
  pinMode(kMosi, OUTPUT); pinMode(kSck, OUTPUT); digitalWrite(kSck, LOW);
  digitalWrite(kDc, LOW); digitalWrite(kCs, LOW);
  bbOut(reg);
  pinMode(kMosi, INPUT);
  digitalWrite(kDc, HIGH);
  for (size_t i = 0; i < n; i++) buf[i] = bbIn();
  digitalWrite(kSck, LOW); digitalWrite(kDc, LOW); digitalWrite(kCs, HIGH);
  pinMode(kMosi, OUTPUT);
}

static int detectPanel() {
  SPI.end();                                     // release pins for bit-banging
  digitalWrite(kCs, HIGH); pinMode(kCs, OUTPUT);
  digitalWrite(kDc, HIGH); pinMode(kDc, OUTPUT);
  digitalWrite(kRst, LOW); pinMode(kRst, OUTPUT); delay(20);
  pinMode(kRst, INPUT_PULLUP); delay(200);
  pinMode(kBusy, INPUT);
  uint8_t r2d[11], r2e[10];
  noInterrupts(); readReg(0x2D, r2d, sizeof r2d); interrupts();
  delay(1);
  noInterrupts(); readReg(0x2E, r2e, sizeof r2e); interrupts();
  Serial.print("EPD reg 0x2D:"); for (auto v : r2d) Serial.printf(" %02X", v); Serial.println();
  Serial.print("EPD reg 0x2E:"); for (auto v : r2e) Serial.printf(" %02X", v); Serial.println();
  bool allFF = true, all00 = true;
  for (auto v : r2d) { allFF &= (v == 0xFF); all00 &= (v == 0x00); }
  SPI.begin(kSck, kMiso, kMosi, kCs);
  int idx = (allFF || all00) ? 0 /* GDEW027W3 */ : 1 /* GDEY027T91 */;
  Serial.printf("EPD ident: %s -> %s\n", (allFF || all00) ? "OTP blank (W3)" : "OTP present (T91)", kCands[idx].name);
  return idx;
}

// ---------------- drawing ----------------
static const geo::Lla kBase = {43.09070, -89.35066, 262.0};

static void drawArrow(Adafruit_GFX& g, int cx, int cy, int r, float azDeg) {
  float a = azDeg * M_PI / 180.0f, sx = sinf(a), cy_ = -cosf(a);
  int tx = cx + sx * r, ty = cy + cy_ * r, bx = cx - sx * r * 0.45f, by = cy - cy_ * r * 0.45f;
  int lx = cx + cosf(a) * r * 0.42f - sx * r * 0.2f, ly = cy + sinf(a) * r * 0.42f - cy_ * r * 0.2f;
  int rx = cx - cosf(a) * r * 0.42f - sx * r * 0.2f, ry = cy - sinf(a) * r * 0.42f - cy_ * r * 0.2f;
  g.fillTriangle(tx, ty, lx, ly, bx, by, GxEPD_BLACK);
  g.fillTriangle(tx, ty, rx, ry, bx, by, GxEPD_BLACK);
}

static void drawNavMock(Adafruit_GFX& g, uint32_t ms) {
  // simulated tracker circling 600 m out
  double t = ms / 1000.0, ang = fmod(t * 6.0, 360.0) * M_PI / 180.0;
  geo::Lla trk = {kBase.latDeg + 600 * cos(ang) / 111132.0,
                  kBase.lonDeg + 600 * sin(ang) / (111320.0 * cos(kBase.latDeg * M_PI / 180)),
                  kBase.altM + 600 + 600 * sin(t / 8)};
  geo::Look lk = geo::look(kBase, trk);
  char b[32], d[20];
  int W = g.width(), H = g.height();
  g.fillScreen(GxEPD_WHITE);
  g.setTextColor(GxEPD_BLACK);
  g.setFont(&FreeMonoBold9pt7b);
  g.setCursor(2, 14); g.print("TRK 0001 (sim)");
  g.drawFastHLine(0, 18, W, GxEPD_BLACK);
  int r = min(W / 4, (H - 22) / 2) - 2, cx = r + 4, cy = 20 + r + 2;
  g.drawCircle(cx, cy, r, GxEPD_BLACK); g.drawCircle(cx, cy, r - 1, GxEPD_BLACK);
  g.setCursor(cx - 5, cy - r + 14); g.print("N");
  drawArrow(g, cx, cy, r - 14, lk.azimuthDeg);
  int x = cx + r + 8;
  g.setFont(&FreeSansBold24pt7b);
  snprintf(b, sizeof b, "%03.0f", lk.azimuthDeg); g.setCursor(x, 58); g.print(b);
  g.setFont(&FreeMonoBold9pt7b);
  g.setCursor(x, 74); g.printf("AZ %s", geo::compassPoint(lk.azimuthDeg));
  g.setFont(&FreeSansBold12pt7b);
  snprintf(b, sizeof b, "EL %+.0f", lk.elevationDeg); g.setCursor(x, 100); g.print(b);
  g.setFont(&FreeMonoBold9pt7b);
  nav::fmtDistance(lk.slantM, units, d, sizeof d); g.setCursor(x, 120); g.printf("R %s", d);
  nav::fmtHeight(lk.enu.u, units, d, sizeof d);   g.setCursor(x, 138); g.printf("H %s", d);
  g.setCursor(2, H - 4); g.printf("age 0.4s -72dBm  p%lu", (unsigned long)partials);
}

static void drawHwPage(Adafruit_GFX& g) {
  int W = g.width(), H = g.height();
  g.fillScreen(GxEPD_WHITE);
  g.setTextColor(GxEPD_BLACK);
  g.setFont(&FreeMonoBold9pt7b);
  g.setCursor(2, 14); g.print("T5S HWTEST");
  g.drawFastHLine(0, 18, W, GxEPD_BLACK);
  g.setCursor(2, 36); g.print(kCands[panel].name);
  g.setCursor(2, 56); g.printf("%dx%d  units %s", W, H, nav::toString(units));
  g.setCursor(2, 76); g.printf("MODE %lu UP %lu DN %lu", (unsigned long)btnCount[0], (unsigned long)btnCount[1], (unsigned long)btnCount[2]);
  g.setCursor(2, 96); g.printf("partials %lu", (unsigned long)partials);
  for (int i = 0; i < 8; i++)   // checkerboard / ghosting test strip
    g.fillRect(i * (W / 8), H - 30, W / 16, 26, GxEPD_BLACK);
  g.drawRect(0, H - 32, W, 30, GxEPD_BLACK);
}


static void drawTestPattern(Adafruit_GFX& g) {
  int W = g.width(), H = g.height();
  g.fillScreen(GxEPD_WHITE);
  for (int i = 0; i < 6; i++) g.drawRect(i, i, W - 2 * i, H - 2 * i, GxEPD_BLACK);   // 6 px border
  g.fillRect(0, 0, W / 2, 24, GxEPD_BLACK);                                          // solid block top-left
  g.drawLine(6, 6, W - 7, H - 7, GxEPD_BLACK); g.drawLine(W - 7, 6, 6, H - 7, GxEPD_BLACK);
  g.setTextColor(GxEPD_BLACK);
  g.setFont(&FreeSansBold24pt7b);
  g.setCursor(14, H / 2 + 6); g.print("TEST");
  g.setFont(&FreeMonoBold9pt7b);
  g.setCursor(14, H / 2 + 30); g.printf("%s", kCands[panel].name);
  g.setCursor(14, H / 2 + 48); g.printf("%dx%d @1MHz", W, H);
}

static bool s_testMode = true;   // hold one full-refresh test pattern

static void render(bool full) {
  Candidate& c = kCands[panel];
  if (full) c.setFull(); else c.setPartial(0, 0, c.gfx->width(), c.gfx->height());
  c.firstPage();
  do {
    if (s_testMode) drawTestPattern(*c.gfx);
    else if (page == 0) drawNavMock(*c.gfx, millis()); else drawHwPage(*c.gfx);
  } while (c.nextPage());
  if (!full) partials++;
}

static void pollButtons() {
  static bool prev[3] = {true, true, true};
  const int pins[3] = {kBtnMode, kBtnUp, kBtnDown};
  for (int i = 0; i < 3; i++) {
    bool cur = digitalRead(pins[i]);
    if (!cur && prev[i]) {
      btnCount[i]++;
      digitalWrite(kLed, HIGH);
      if (i == 0) { page = (page + 1) % 2; render(true); }
      if (i == 1 || i == 2) units = units == nav::Units::Imperial ? nav::Units::Metric : nav::Units::Imperial;
      Serial.printf("[btn] %s count=%lu\n", i == 0 ? "MODE" : i == 1 ? "UP" : "DOWN", (unsigned long)btnCount[i]);
    }
    prev[i] = cur;
  }
  digitalWrite(kLed, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n### T5S e-paper hwtest (BS-15) ###");
  pinMode(kBtnMode, INPUT); pinMode(kBtnUp, INPUT); pinMode(kBtnDown, INPUT);
  pinMode(kLed, OUTPUT); digitalWrite(kLed, LOW);
  // EPD_PWR_EN polarity is board-revision dependent; NVS key "pwrlvl" (serial 'h'/'l') selects it.
  int pwrLvl = prefs.begin("t5s", true) ? prefs.getInt("pwrlvl", LOW) : LOW; prefs.end();
  pinMode(kEpdPwr, OUTPUT); digitalWrite(kEpdPwr, pwrLvl);
  delay(100);
  Serial.printf("[epd] EPD_PWR_EN (GPIO12) = %s\n", pwrLvl ? "HIGH" : "LOW");
  // Battery: ADC GPIO35 via 100k/100k divider (T5 V2.x)
  analogSetPinAttenuation(35, ADC_11db);
  uint32_t mv = 0; for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(35);
  mv = mv / 16 * 2;
  Serial.printf("[bat] GPIO35 VBAT = %lu mV (%s)\n", (unsigned long)mv,
                mv > 4500 ? "USB rail / no battery?" : mv > 4150 ? "full/charging-top" : mv > 3300 ? "battery" : mv > 500 ? "LOW" : "no battery");
  SPI.begin(kSck, kMiso, kMosi, kCs);

  prefs.begin("t5s", false);
  prefs.remove("panel");                       // old BUSY-timing result was unreliable
  int forced = prefs.getInt("force", -1);      // serial '0'/'1' overrides detection
  panel = (forced >= 0 && forced < kNumCands) ? forced : detectPanel();
  if (forced >= 0) Serial.printf("EPD: using forced panel %d\n", forced);
  Serial.printf("Using panel %d: %s\n", panel, kCands[panel].name);
  kCands[panel].init();
  uint32_t t0 = millis();
  kCands[panel].clear();          // full white refresh (wipes the old SkyView image)
  Serial.printf("[epd] clearScreen took %lu ms\n", (unsigned long)(millis() - t0));
  t0 = millis();
  render(true);                   // single full refresh with the test pattern
  Serial.printf("[epd] test pattern full refresh took %lu ms  (SPI %lu Hz)\n", (unsigned long)(millis() - t0), (unsigned long)kSpiHz);
  Serial.printf("[epd] BUSY now=%d (W3 busy=LOW)\n", digitalRead(kBusy));
  lastDraw = millis();
}

void loop() {
  pollButtons();
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') { prefs.remove("force"); Serial.println("auto-detect; rebooting"); delay(100); ESP.restart(); }
    if (c == '0' || c == '1') { prefs.putInt("force", c - '0'); Serial.printf("forcing panel %c; rebooting\n", c); delay(100); ESP.restart(); }
    if (c == 'f') { render(true); Serial.println("full refresh"); }
    if (c == 'n') { page = (page + 1) % 2; render(true); }
    if (c == 'h' || c == 'l') { prefs.putInt("pwrlvl", c == 'h' ? HIGH : LOW); Serial.printf("EPD_PWR_EN -> %c; rebooting\n", c); delay(100); ESP.restart(); }
    if (c == 'b') { uint32_t mv = 0; for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(35); Serial.printf("[bat] VBAT=%lu mV\n", (unsigned long)(mv / 16 * 2)); }
    if (c == 't') { s_testMode = !s_testMode; Serial.printf("test mode %d\n", s_testMode); render(true); }
  }
  // ~1 Hz partial updates on the nav page; full refresh every 60 partials to clear ghosting
  if (!s_testMode && page == 0 && millis() - lastDraw > 1000) {
    lastDraw = millis();
    bool full = (partials % 60) == 59;
    uint32_t t0 = millis();
    render(full);
    if (partials % 10 == 0) Serial.printf("[epd] %s refresh %lu ms, partials=%lu\n", full ? "full" : "partial",
                                          (unsigned long)(millis() - t0), (unsigned long)partials);
  }
}
