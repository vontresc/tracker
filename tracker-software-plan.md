# T-Beam Tracker & Base Station — Requirements and Build Plan

**Status:** v0.7 (2026-11-30). Phases 0–1 ✅. Phase 2 built (walk test pending). Phases 3–4 ✅ (browser checked). Phase 5 built and bench-verified (elevator/rotation tests pending). Phase 6 built (range test pending). Phase 7 (field tests) next — checklist in `tracker-fw/docs/field-session-checklist.md`. **New in v0.7:** second tracker on WisBlock (RAK4631, §3.3), Bluetooth config for both trackers (§5 Phase 8), PWR-button power-off on the Supreme. Decisions D1–D10 settled (see §7).
**Source:** `tracker-requirements.md` (original wording kept there; this doc refines it)
**Targets:**

| Role | Board | MCU / flash | Radio | GNSS | Sensors | Power | Notes |
|---|---|---|---|---|---|---|---|
| **Tracker** | **LilyGO T-Beam Supreme**, MAC `34:b7:da:57:4a:1c` | ESP32-S3 (native USB), 8 MB flash | **SX1262** (≤ +22 dBm) | **u-blox MAX-M10S** (multi-GNSS, 80 km / 500 m/s in Airborne <4g) | **BME280** baro (confirmed working); QMI8658 IMU + QMC6310 mag (to confirm in Phase 0) | AXP2101 | SoftRF 1.8 now (8 MB backup `supreme-34b7da574a1c-full.bin`). Download mode: BOOT + RST |
| **Base station** | **Board 2**, T-Beam v1.1, MAC `94:b5:55:c7:ec:ec` | ESP32-D0WDQ6, 4 MB flash | **SX1276** (≤ +20 dBm) | u-blox 6 (NEO-6M class) | none | AXP192 | SoftRF 1.3 now (backup `tbeam-94b555c7ecec-full.bin`). ⚠️ Last boot detected as "rev. 5" with no GPS (Risk R1) |
| **Tracker 2** | **WisBlock**: RAK4631 core (nRF52840) on RAK19007 base, ID **0002** slot 1 | nRF52840, 1 MB flash (no external flash) | **SX1262** (≤ +22 dBm) | **u-blox ZOE-M8Q** (RAK12500; M8: 50 km / 500 m/s in Airborne <4g) | RAK1902 LPS22HB baro, RAK12033 IIM-42652 IMU (±16 g). No magnetometer | RAK19007 charger, no PMU | Flight-size candidate (§3.3). Factory Meshtastic 2.7.15 replaced. No Wi-Fi: config over USB serial or Bluetooth |
| *Retired* | Board 1 (`…370c`): AXP192 burnt out. Board 3 (`…3778`): GPS antenna connector broken | | | | | | Backups kept |

The Supreme tracker is **ID 0001, slot 0**; the WisBlock is **ID 0002, slot 1**. Both run the same air protocol, so the base needs no changes to receive either.

The tracker and base use **different LoRa chips** (SX1262 vs SX1276). They can work together on matching LoRa settings (SF, BW, CR, sync word, preamble, CRC and explicit header), which Phase 0 confirms (Risk R9).

---

## 1. Scope

This is a scratch build of two firmware images from one shared codebase:

1. **Tracker firmware** reads GPS, the barometer and the IMU, and broadcasts compact telemetry packets over LoRa. Two builds share `lib/`:
   - `tracker` (ESP32-S3 / T-Beam Supreme): configuration web page on its own Wi-Fi access point, plus Bluetooth config.
   - `tracker_rak` (nRF52840 / WisBlock RAK4631): no Wi-Fi; configuration over USB serial or Bluetooth.
2. **Base station firmware** (ESP32 / T-Beam v1.1) receives telemetry from one or more trackers. It shows azimuth, elevation and distance to the selected tracker on its OLED, and serves a live web page with a map, tracker list and logs.

**Out of scope (for now):** pyro or deployment control (the tracker will **never** control recovery hardware), LoRaWAN or Meshtastic interoperability, encryption, licensed or ham-band operation.

---

## 2. Refined requirements

Priority: **M** = Must (MVP), **S** = Should, **C** = Could (later).
Every requirement has a test in the acceptance column.

### 2.1 Radio link and protocol (PR)

| ID | Pri | Requirement | Acceptance |
|---|---|---|---|
| PR-01 | M | Operate in the US 902–928 MHz ISM band in compliance with **FCC Part 15.247**, using LoRa at **500 kHz bandwidth** as a digital-modulation (DTS) system. This avoids the frequency-hopping and dwell-time rules that apply to 125 kHz LoRa (see §4.1). | Frequency, BW and power settings documented. Conducted power ≤ +22 dBm on the SX1262 tracker and ≤ +20 dBm on the SX1276 base, both well below the 30 dBm limit |
| PR-02 | M | Default channel **923.0 MHz** (D1), selectable from a fixed channel plan of 919.0–926.0 MHz in 1 MHz steps. Never use 902.1 MHz | Channel selectable on both units; both must match to link |
| PR-03 | M | Point-to-point and point-to-multipoint broadcast. No LoRaWAN, gateway or mesh. **SX1262 and SX1276 must work together**: same SF/BW/CR, sync word (SX1276 `0x12` = SX1262 `0x1424`, private network), preamble of 8 symbols, explicit header, CRC on, IQ normal | SX1262 → SX1276 and SX1276 → SX1262 packets both decode |
| PR-04 | M | Each packet carries a **tracker ID** (16-bit), a **sequence number**, and a **4-byte truncated HMAC-SHA256 tag** computed with a shared network key (D6). The tag is on **every** packet type. Packets are checked with LoRa's hardware CRC plus a protocol version byte. Packets are **authenticated, not encrypted** | Base rejects bad CRC, unknown version, or a bad HMAC (counted separately as "foreign"), and counts dropped packets from sequence gaps |
| PR-05 | M | Default modem settings: **SF9 / BW 500 kHz / CR 4/5**, about 75 ms airtime for the 44-byte packet. Configurable profiles: *Fast* SF7 (~20 ms), *Normal* SF9, *Long* SF10 (~135 ms; only valid at ≤1 Hz). Config UI rejects profile/rate combinations that don't fit the slot | Airtime measured, and RSSI/SNR shown on the base |
| PR-06 | M | **Up to 4 trackers** (D3). TDMA aligned to GPS time: a **500 ms frame** (matching the 2 Hz rate) split into **4 tracker slots of 110 ms plus one 60 ms uplink slot** for base commands. Slot = configured slot number 0–3 (unique per tracker, set in the config UI). If a tracker has no GPS time it falls back to random-jitter ALOHA | Two trackers at 2 Hz show <5 % collisions over 10 min |
| PR-07 | M | Rates (D4/D8): **2 Hz default** (PAD through DESCENT). **LANDED: 0.2 Hz beacon**, dropping to **1 packet/min when battery < 3.3 V**. Slower rates still use the tracker's own slot | Rate visibly changes with state and battery voltage |
| PR-08 | S | **Uplink (two-way):** the base can send commands in a reserved slot (change rate or power, request status, buzzer on/off, enter landed mode). The tracker sends an acknowledgement | Command round-trip shown on the web UI |
| PR-09 | C | Optional FHSS mode (≥50 channels, 125 kHz) for longer range under Part 15 hopping rules | — |
| PR-10 | M | Network key (D6) configured on both units (web UI, stored in NVS, never shown back in full). A default key is generated on first boot. Base shows "foreign packets" count. Allow-list toggle: show only configured tracker IDs | A tracker with the wrong key is rejected and counted |

### 2.2 Tracker (TR)

| ID | Pri | Requirement | Acceptance |
|---|---|---|---|
| TR-01 | M | Transmit **GPS position** (lat, lon, MSL altitude), fix type, satellite count and horizontal accuracy | Base map position within the GPS error of a phone reference |
| TR-02 | M | Transmit the **velocity vector** (North/East/Down) from the GPS. **Ground speed, 3D speed, course and climb rate** are derived from it on the base, so they aren't sent separately | Speed matches the phone's GPS speed during a drive test |
| TR-03 | M | Configure the **MAX-M10S** for the **Airborne <4g** dynamic model and a 2–5 Hz navigation rate, using the M10 configuration interface (UBX-CFG-VALSET: `CFG-NAVSPG-DYNMODEL=8`, `CFG-RATE-MEAS`). Read position and velocity from **UBX-NAV-PVT**. Limits are 80 km and 500 m/s | Read back with UBX-CFG-VALGET after boot |
| TR-04 | M | Transmit **battery voltage** (from the AXP2101) and tracker state. **Default TX power +17 dBm** (D4), configurable 2–20 dBm | Shown on the base |
| TR-05 | M | Transmit **barometric pressure, baro altitude and temperature** from the Supreme's **built-in BME280**. Capture a pad reference pressure, so the base can show altitude relative to the pad | Baro altitude tracks GPS altitude within ±10 m on a stair or elevator test |
| TR-06 | S | Transmit **attitude** (roll, pitch, heading) from the Supreme's **QMI8658** 6-axis IMU, with the **QMC6310** magnetometer for heading. Use a Madgwick/Mahony filter. The fields are flagged invalid if the IMU isn't detected. Note: the QMI8658 accelerometer tops out at ±16 g, which is enough for the T-Beam phase but not for real boost | Values change correctly when the board is rotated |
| TR-07 | M | **Configuration web UI** on the tracker's own WiFi AP: ID, name, channel, modem profile, TX power, TX rate, GPS dynamic model, WiFi timeout, sensor enable/disable. Settings stored in NVS and kept across reboots | Change each setting, reboot, and confirm it was kept |
| TR-08 | M | WiFi **turns off automatically** N minutes after boot (default 10) or when the state machine leaves PAD, to save power and reduce RF noise near the GPS. Holding the user button (Supreme **IO0/BOOT**, as read by the app) at boot forces WiFi on | WiFi AP disappears after the timeout |
| TR-09 | S | **Flight state machine**: PAD → BOOST → COAST → DESCENT → LANDED. It combines **baro vertical speed** (main input), **IMU acceleration** (to detect launch) and **GPS** (as a check), with hysteresis | Simulated with recorded data on the host, and in a car or elevator test |
| TR-10 | S | **Onboard log** of every telemetry sample, plus raw baro and IMU at a higher rate (10–25 Hz), to LittleFS on the 8 MB flash (ring buffer, about 4 MB), downloadable as CSV from the config UI | Log survives a power cycle and can be downloaded |
| TR-11 | M | **OTA firmware update** from the config UI, so USB flashing isn't needed after the first install | Update completes and the version shown changes |
| TR-12 | S | OLED status page (Supreme SH1106 1.3"): fix, satellite count, TX count, battery, state, baro altitude, WiFi on/off | Visual check |
| TR-13 | C | Buzzer output for recovery (GPIO TBD), controlled by uplink command and by LANDED state | — |

### 2.3 Base station (BS)

| ID | Pri | Requirement | Acceptance |
|---|---|---|---|
| BS-01 | M | Receive and decode telemetry from **up to 4 trackers** at the same time. Keep a table of each tracker's last packet, RSSI, SNR, packet loss and age | Two trackers show in the table with live counters |
| BS-02 | M | Use the base's own GPS as the observer position. Allow a **manual or fixed base position** (entered or saved) for when there's no fix | Az/El/Dist correct against a known point |
| BS-03 | M | **OLED** shows, for the selected tracker: **azimuth (° true + compass point), elevation (°), slant distance and ground distance**, tracker ID, data age, RSSI | Matches a hand calculation within 1° and 1 % |
| BS-04 | M | The user button (IO38) cycles the selected tracker. A long press shows the base status page (base fix, battery, WiFi clients) | Visual check |
| BS-05 | M | **Web UI on WiFi** with a live tracker list, telemetry values, az/el/dist, a **map** with the base and tracker positions plus track history, and a "last known position" clearly marked when data goes stale | Phone and laptop browsers both work |
| BS-06 | M | **Map works with no internet at the field** (D2). Always available: the built-in "radar" (polar) view plus coordinates, plus tap-to-open in Google/Apple Maps (`geo:` link). **Plus** browser tile pre-cache (option A) **and** an optional AP+STA mode where the base joins the phone's hotspot (option B) | Map works in airplane mode after the pre-cache step |
| BS-07 | M | Live updates pushed to the browser via **WebSocket** (≤1 s latency) | Position moves smoothly |
| BS-08 | M | **Persist the last known position** of each tracker to flash, so it survives a base reboot or battery swap | Reboot the base and the last position is still shown |
| BS-09 | S | Log all received packets to LittleFS. Export as **CSV** and **KML/GPX** (one track per tracker) from the web UI | File opens in Google Earth |
| BS-10 | S | Send uplink commands (PR-08) from the web UI | Command acknowledged |
| BS-11 | S | Alerts in the web UI: signal lost (>10 s), landed, low tracker battery | Simulate by switching the tracker off |
| BS-12 | M | OTA firmware update from the web UI | As TR-11 |
| BS-13 | C | Bluetooth LE or USB serial output of NMEA or JSON for third-party apps | — |
| BS-14 | M | **Units** (D7): switchable in the web UI and on the OLED. Default: **altitude ft, speed mph, distance ft/mi** (switch to mi above 0.5 mi). Metric selectable. Packets and logs always store SI units | Toggle units and check that all values convert consistently |

### 2.4 Non-functional (NF)

| ID | Pri | Requirement |
|---|---|---|
| NF-01 | M | One PlatformIO repo with build environments `tracker` (esp32-s3), `base` (esp32) and `native` (host tests), plus a shared `lib/` for the protocol, geodesy and drivers |
| NF-02 | M | Protocol encode/decode and geodesy math **unit-tested on the host** (`pio test -e native`) before touching hardware |
| NF-03 | M | Custom partition tables. **Base (4 MB):** 2 × 1.5 MB OTA app slots plus about 900 KB LittleFS. **Tracker (8 MB):** 2 × 2 MB OTA app slots plus about 3.9 MB LittleFS |
| NF-04 | M | Tracker runtime **≥ 8 h** on a 3000 mAh 18650 at 1 Hz with WiFi off (target: average ≤ 120 mA) |
| NF-05 | M | WiFi APs are WPA2-protected with a configurable password. The config pages are not open |
| NF-06 | S | Boot-to-first-packet ≤ 5 s (without waiting for a GPS fix; packets are flagged "no fix") |
| NF-07 | S | Reproducible builds: pinned library versions in `platformio.ini`. Firmware version and git hash shown in the UI |

---

## 3. Hardware configuration

Pin maps come from LilyGO's official `LoRa-Series/examples/*/utilities.h` and `LoRaBoards.cpp` (Nov 2026). Phase 0 checks each one on the actual boards.

### 3.1 Tracker: T-Beam Supreme (ESP32-S3, SX1262)

| Function | Pins | Power rail (AXP2101) | Notes |
|---|---|---|---|
| SX1262 LoRa (SPI) | SCK 12, MISO 13, MOSI 11, CS 10, RST 5, **DIO1 1**, **BUSY 4** | **ALDO3** 3.3 V | TCXO controlled through DIO3 (RadioLib `tcxoVoltage` 1.8 V. Check this) |
| MAX-M10S GNSS (UART1) | ESP32 RX ← **9**, ESP32 TX → **8**, EN 7, PPS 6 | **ALDO4** 3.3 V | 9600 baud by default. Switch to 115200 with CFG-VALSET. PPS used for slot timing |
| I2C bus 0 (sensors, OLED) | SDA **17**, SCL **18** | ALDO1/ALDO2 3.3 V | BME280 (0x76/0x77), QMC6310 mag (0x1C/0x3C, depending on variant), SH1106 OLED (0x3C/0x3D), PCF8563 RTC (0x51) |
| I2C bus 1 (PMU) | SDA **42**, SCL **41**, PMU IRQ **40** | — | AXP2101 at 0x34 on `Wire1` |
| QMI8658 IMU (SPI) | SPI bus MOSI 35, SCK 36, MISO 37, **IMU CS 34**, IMU INT 33 | ALDO1/ALDO2 | Shares the SPI bus with the SD card (CS 47) |
| SD card (optional) | SPI CS **47** | **BLDO1** | Optional microSD for long logs |
| Button | **IO0** (BOOT) | — | Also the download-mode strap |
| RTC interrupt | 14 | — | |
| USB | Native USB CDC (ESP32-S3) | — | The port is renamed on reset (`usbmodem34B7…` when running, `usbmodem2040x` in the ROM bootloader) |

**PMU power-on order (as LilyGO's code does it):** power-cycle ALDO1, ALDO2 and BLDO1 for 250 ms on a cold boot (this clears the I2C/SD bus), then enable **ALDO1–4 and BLDO1–2** at 3.3 V. Disable DCDC2, DLDO1/2 and VBACKUP.

### 3.2 Base station: T-Beam v1.1 (ESP32, SX1276)

| Function | Pins | Power rail (AXP192) | Notes |
|---|---|---|---|
| SX1276 LoRa (SPI) | SCK 5, MISO 19, MOSI 27, CS 18, RST 23, **DIO0 26**, DIO1 33, DIO2 32 | **LDO2** | PA_BOOST, maximum +20 dBm |
| GPS (UART) | ESP32 RX ← **34**, ESP32 TX → **12**, 9600 baud | **LDO3** | u-blox 6: NAV-POSLLH / NAV-VELNED / NAV-SOL, or NMEA |
| I2C (PMU, OLED) | SDA **21**, SCL **22**, PMU IRQ 35 | — | AXP192 0x34, SSD1306 0x3C |
| Button | **38** | — | Cycle trackers / long-press status |
| LED | 4 (active LOW) | — | |

### 3.3 Tracker 2: WisBlock RAK4631 on RAK19007 (nRF52840, SX1262)

| Position | Module | Bus / pins | Notes |
|---|---|---|---|
| Core | RAK4631 (US915) | SX1262 on its own SPI (SCK 43, MISO 45, MOSI 44, CS 42, RST 38, DIO1 47, BUSY 46, power-enable 37), TCXO 1.8 V | Default `SPI` is the IO-slot bus, so the radio needs `SPIClass(NRF_SPIM2, …)` |
| Slot A (+ covers B) | RAK12500 ZOE-M8Q GNSS | **UART1 at 9600**, pin 10 = WB_IO2 (reset), pin 12 = WB_IO1 (PPS) | Only slot D is rated for 23 mm modules; the GPS overhangs slot B. Also visible on I2C 0x42, but its I2C output stays muted |
| Slot C | RAK1902 LPS22HB baro | I2C 0x5C | 260–1260 hPa (≈10 km ceiling) |
| Slot D | RAK12033 IIM-42652 IMU | I2C 0x69, INT1 WB_IO5 | ±16 g / ±2000 dps. Reseat if not detected (happened once) |
| IO slot | free | | Reserved for RAK1920 → Qwiic → ADXL375 (±200 g), not fitted |
| I2C | unknown device at **0x7E** | | Harmless so far; not identified |

**Rules learned in bring-up (2026-11-30):**
- **WB_IO2** switches the 3V3_S sensor rail *and* is the GPS reset line in slot A. Set it HIGH once at boot and never pulse it.
- **Never baud-scan the M8.** More than 100 framing errors latch "UART RX disabled" until a power cycle. Talk only at 9600.
- The M8 (ROM CORE 3.01) ignores CFG-VALGET, so **SparkFun GNSS v3 cannot connect**. `lib/ubx` uses the legacy CFG-PRT/NAV5/RATE/MSG messages and parses NAV-PVT.
- The RAK4631 has **no external QSPI flash** (the RAK variant file says it does). The flight log uses internal flash 0x80000–0xED000: 9,216 records, about 75 min at 2 Hz.
- The log and InternalFS (settings, network key, Bluetooth bonds) share one flash page cache. **Every log operation takes InternalFS's lock and flushes before releasing it.** Without that, the network key was corrupted (seen 2026-11-30).
- The nRF52 core's `printf` uses a 256-byte buffer. Build long console lines with `snprintf`.
- Battery: ADC on PIN_A0 through the RAK19007 divider. USB detect from `NRF_POWER->USBREGSTATUS`.

**Avoid** using strapping pins for anything else. Base: GPIO 0, 2, 5, 12, 15 (we already lost download mode once to GPIO2). Tracker (S3): GPIO 0, 3, 45, 46.

## 4. Design decisions and rationale

### 4.1 Legal frequency plan (US, Part 15, no licence)

- **Option chosen: LoRa at 500 kHz BW as a digital transmission system (§15.247(a)(2)).** This requires a 6 dB bandwidth ≥ 500 kHz, ≤ 1 W conducted, and power spectral density ≤ 8 dBm/3 kHz. At +20 dBm spread over 500 kHz, the PSD is about −2 dBm/3 kHz, which complies. It runs on a single fixed channel with no hopping or 400 ms dwell limit, and suits short telemetry bursts. *Verify the measured 6 dB bandwidth if you ever want to argue compliance formally. Semtech's LoRa FCC application notes cover this mode.*
- **Rejected for MVP:** 125 kHz single-channel LoRa. That is a hopping system under Part 15, so it would need ≥50 channels with ≤0.4 s dwell per 20 s, plus frequency synchronisation. It's kept as option PR-09.
- **Timing budget (D3/D4):** at 2 Hz × 4 trackers, the 500 ms frame has 4 × 110 ms tracker slots plus a 60 ms uplink slot. SF9 airtime for 44 bytes is ~75 ms, leaving ~35 ms of guard for GPS-time jitter and radio turnaround. SF10 (~135 ms) does not fit at 2 Hz, so the *Long* profile forces the rate down to 1 Hz (1 s frame, slots doubled).
- **Cost of 500 kHz:** about 6 dB less sensitivity than 125 kHz at the same SF. Raising SF (SF9–SF11) recovers most of it. The link budget at SF9/500 kHz is roughly +20 dBm TX, about −122 dBm RX sensitivity, and ~2 dBi antennas, around 145 dB in total. That's ample for line-of-sight to a rocket at several km.
- **Check the antenna and board variant:** the T-Beam's matching network is built for either 868 or 915 MHz. Confirm the board labels say **915 MHz** and use a 915 MHz antenna. Never transmit without an antenna connected.

### 4.2 Packet format v1 (little-endian, 40-byte body + 4-byte HMAC = 44 bytes)

| Offset | Size | Field | Units / encoding |
|---|---|---|---|
| 0 | 1 | `ver_type` | high nibble = protocol version (1), low nibble = type (0 = telemetry, 1 = status, 2 = cmd, 3 = ack) |
| 1 | 2 | `tracker_id` | uint16 |
| 3 | 2 | `seq` | uint16, wraps |
| 5 | 1 | `flags` | bit0 fix3D, bit1 vel valid, bit2 baro valid, bit3 att valid, bit4 time valid, bits5-7 state |
| 6 | 4 | `itow_ms` | GPS time of week (ms) |
| 10 | 4 | `lat` | int32, 1e-7 ° |
| 14 | 4 | `lon` | int32, 1e-7 ° |
| 18 | 3 | `alt_msl` | int24, decimetres (±838 km) |
| 21 | 2 | `vel_n` | int16, dm/s (±3276 m/s) |
| 23 | 2 | `vel_e` | int16, dm/s |
| 25 | 2 | `vel_d` | int16, dm/s |
| 27 | 1 | `sats` | uint8 |
| 28 | 1 | `hacc` | uint8, metres (capped at 255) |
| 29 | 3 | `baro_pa` | uint24, Pa |
| 32 | 1 | `temp_c` | int8, °C |
| 33 | 2 | `roll` | int16, 0.01° |
| 35 | 2 | `pitch` | int16, 0.01° |
| 37 | 2 | `heading` | uint16, 0.01° |
| 39 | 1 | `batt` | uint8, (mV − 2500) / 10 → 2.5–5.05 V |
| 40 | 4 | `hmac` | first 4 bytes of HMAC-SHA256(network_key, bytes 0–39). Uses the ESP32 hardware SHA |

- The LoRa header carries length and hardware CRC (enabled). Fields that aren't valid are still sent, with their flag cleared, so the packet length stays fixed.
- **Replay protection:** the base rejects a packet whose `seq` is not newer than the last one accepted for that ID (with a wrap window). It also rejects a stale `itow_ms` (more than 5 s off from base GPS time, when both have time).
- A 4-byte tag means a forger has to guess ~2³² values, which is plenty to keep other groups' trackers and casual spoofing out. It is not meant to resist a determined attacker.
- **Licence note:** the HMAC authenticates the packet; nothing is encrypted, and the payload stays readable. That keeps the protocol usable on the 33 cm amateur band later, which allows authentication but bans hiding the meaning of a message.
- Speed, course and climb are derived on the base: speed = |v|, course = atan2(vE, vN), climb = −vD.
- The base uplink `cmd` packet (type 2) holds target ID, command, argument and seq. The tracker answers with `ack` (type 3) in its next slot.

### 4.3 Maps without internet at the launch site (decision needed, see §7)

The base station's WiFi AP has no internet, so online map tiles won't load by default. Options:

| Option | How | Pros | Cons |
|---|---|---|---|
| **A. Browser pre-cache (recommended)** | Leaflet page with a Service Worker. Before leaving home (or using phone data at the field), tap "Cache this area" and the phone downloads OSM tiles for a radius around the launch site at zoom 10–17 | No extra hardware, real map at the field, works in airplane mode | Must remember to pre-cache. OSM tile usage policy limits bulk downloads, so keep the area small |
| B. Base joins the phone's hotspot (STA mode) | Base connects to the phone's hotspot. The phone keeps cellular data and loads tiles live | Always current maps | Needs cell coverage at the launch site. The phone must stay on hotspot |
| C. Tiles stored on the base | A small tile set in LittleFS | Self-contained | Only about 900 KB fits, so a few tiles at low zoom. Not practical without an SD card |
| Always on | Radar/polar view plus coordinates, `geo:` link and a copy button | Works anywhere | Not a map |

**Plan:** implement the radar view first (MVP), then **A**, and **B** as a config toggle (AP+STA).

### 4.4 Azimuth, elevation and distance math

- Convert both positions to ECEF (WGS-84), then rotate the difference into the base's local ENU frame. That gives azimuth = atan2(E, N), elevation = atan2(U, √(E²+N²)), and slant range = |ENU|. Ground distance uses Vincenty or haversine.
- **Altitude for elevation:** use GPS MSL altitude by default. Offer an option to use tracker baro altitude corrected by a reference pressure captured at the base when the tracker is on the pad (relative-altitude mode). This matters because GPS vertical error is 2–3× its horizontal error.
- Host unit tests use published test vectors and hand-checked cases (same point, due north 1 km, straight overhead).

### 4.5 Software stack

| Layer | Choice |
|---|---|
| Build | **PlatformIO** (install with `brew install platformio`; avoid pip because of the company mirror problem) with Arduino-ESP32 2.x |
| Radio | **RadioLib** (SX1276 driver, interrupt RX, airtime calculation) |
| Power | **XPowersLib** (AXP192: LDO2/LDO3 enable, battery voltage, charge status, button IRQ) |
| GPS | Small custom **UBX parser**: u-blox 6 has no NAV-PVT, so use NAV-POSLLH, NAV-VELNED, NAV-SOL and NAV-TIMEGPS, plus CFG-NAV5, CFG-RATE and CFG-PRT. TinyGPS++ (NMEA) as fallback |
| Display | U8g2 (SSD1306 128×64) |
| Web | ESPAsyncWebServer + AsyncWebSocket. Static assets (Leaflet, HTML/JS) gzipped in LittleFS. ArduinoJson. OTA via the Update library |
| Storage | Preferences (NVS) for config, LittleFS for logs, web assets and last-known positions |
| Sensors (later) | Adafruit BMP280/BME280, an IMU library (MPU6050 or LSM6DSO32), Madgwick/Mahony filter for attitude |

### 4.6 Repository layout

Actual layout as of v0.7 (the original sketch below it is kept for history):

```text
tracker-fw/
├── platformio.ini          # envs: tracker, base, tracker_rak, hwtest*, native
├── boards/, variants/      # RAK4631 board json + variant, vendored from RAKWireless/WisBlock
├── lib/
│   ├── proto/ geo/ nav/ flight/   # pure C++, host-tested
│   ├── flog/               # ring log + CSV/KML/GPX export; LittleFS (ESP32) and internal-flash (nRF52) stores
│   ├── ubx/                # minimal u-blox M8 UBX driver (host-tested)
│   ├── board/              # pins, power/PMU, power key, radio_link, kvstore (NVS or InternalFS), netkey
│   └── webcommon/          # Wi-Fi AP/STA, OTA, auth (ESP32 only)
├── src/
│   ├── tracker/            # Supreme tracker (+ ble_console on NimBLE)
│   ├── tracker_rak/        # WisBlock tracker (+ ble_console on Bluefruit, sensors_rak)
│   ├── base/               # base station
│   └── hwtest*/            # bring-up tests (hwtest_rak for the WisBlock)
├── web/                    # base/, tracker/ (embedded), tracker_ble/ (served locally for Web Bluetooth)
├── docs/                   # walk test, field-session checklist, logins
└── test/                   # Unity host tests (67)
```

Original sketch:

```text
tracker-fw/
├── platformio.ini          # envs: tracker, base, native (tests)
├── partitions_ota_lfs.csv  # 2×1.5 MB app + ~900 KB LittleFS
├── lib/
│   ├── proto/              # packet encode/decode, HMAC tag, replay window, versioning (host-testable)
│   ├── geo/                # ECEF/ENU, az/el/range, haversine (host-testable)
│   ├── board_tbeam/        # pins, AXP192 init, OLED, button
│   ├── gnss_ubx/           # u-blox 6 UBX driver
│   ├── radio_link/         # RadioLib wrapper, slot scheduler, airtime
│   └── webcommon/          # WiFi AP/STA, OTA, auth
├── src/
│   ├── tracker/            # tracker main, state machine, config UI, logger
│   └── base/               # base main, tracker table, OLED nav screen, web UI
├── data/
│   ├── tracker/            # config UI (HTML/JS), gzipped at build
│   └── base/               # map UI (Leaflet, radar view, service worker)
└── test/                   # Unity tests for proto/ and geo/
```

---

## 5. Build plan (phases with exit criteria)

Each phase ends with a working, flashable state. Flash board 3 at **≤460800 baud**.

### Phase 0: Toolchain and hardware bring-up — ✅ DONE 2026-11-22
- ✅ PlatformIO 6.2 + espressif32 6.13 installed. TLS works through the corporate bundle plus the Zscaler intermediate (`~/.zshrc`).
- Scaffold the repo with `tracker` (esp32-s3, 8 MB), `base` (esp32, 4 MB) and `native` envs, plus custom partition tables.
- **`hwtest` firmware for each board**, a diagnostic build that is replaced in Phase 1:
  - PMU init (AXP2101 or AXP192) and rail report; I2C scan of every bus; OLED "hello"
  - GNSS raw UART passthrough and model detection (Supreme: UBX-MON-VER; base: NMEA)
  - Supreme: BME280 read, QMI8658 WHO_AM_I over SPI, QMC6310 detect
  - Radio: RadioLib init and **ping-pong at 923.0 MHz SF9/BW500/CR4-5**. The tracker sends, the base receives and replies, and both print RSSI/SNR (Risk R9)
- **Board 2 diagnosis (Risk R1):** does the I2C scan see the AXP192 (0x34)? Does GPS come up once LDO3 is enabled?
- **Exit:** both boards report PMU, OLED and GNSS working, the Supreme reports BME280 and IMU, and ping-pong works in both directions.
- **Results:**
  - Supreme: AXP2101 OK (6 rails at 3.3 V). I2C bus 0 found 0x1C QMC6310, 0x3C SH1106, 0x77 BME280; bus 1 found 0x34 AXP2101, 0x51 PCF8563. QMI8658 WHO_AM_I = 0x05. M10 sends multi-GNSS NMEA.
  - Base: AXP192 OK (LDO2/LDO3/DCDC1 on). I2C found 0x34 and 0x3C. GNSS outputs NMEA at **9600** with a 10–11 satellite fix. R1 is resolved: the "no GPS" report was a bug in the test's status timing, not a fault.
  - SX1262 ↔ SX1276 ping-pong at 923.0 MHz SF9/BW500/CR4-5, sync word 0x12: **100 %** delivered both ways, −52 to −73 dBm on the bench. R9 is closed.

### Phase 1: Protocol library and link (MVP core) — ✅ DONE (30-min soak: 0.19 % loss)
- `lib/proto` encode/decode with host unit tests: round-trip, limits, bad version, truncated packet, **bad HMAC, replayed seq**.
- Tracker: M10 UBX driver (CFG-VALSET Airborne <4g, 2 Hz, UART 115200, NAV-PVT), BME280 at 10 Hz, fill the packet, transmit at **2 Hz** in its TDMA slot (PPS-disciplined).
- Base: RX interrupt, decode, tracker table, serial JSON dump.
- **Exit:** base prints decoded telemetry from the tracker for 30 min with <2 % loss at close range.
- **Status:**
  - ✅ `lib/proto` (44-byte packet, HMAC-SHA256/4 tag, replay guard) and `lib/geo` (ECEF/ENU az/el/range, haversine, baro alt). **17/17 host tests pass**, including a Python-generated HMAC vector.
  - ✅ Tracker: M10 found by UBX, switched to 115200, Airborne <4g, 2 Hz NAV-PVT, BME280 at 10 Hz. TDMA from PPS plus iTOW. **Measured airtime of a 44-byte packet at SF9/BW500: 79 ms** (the 110 ms slot leaves 31 ms of guard).
  - ✅ Base: authenticate, decode, tracker table, replay/loss counters, base GPS (TinyGPS++), az/el/range in JSON, OLED nav screen.
  - 🔄 30-min soak test running.
  - The network key is a random 128-bit dev key in `secrets.ini` (gitignored). It moves to NVS and the web UI in Phase 3.

### Phase 2: Base station navigation display — 🔄 built; walk test pending (`tracker-fw/docs/phase2-walk-test.md`)
- `lib/geo` with host tests. Base GPS plus manual position fallback.
- OLED nav screen (az/el/dist/age/RSSI). Button to select the tracker. Status page.
- **Exit:** walk the tracker around a known course, and the azimuth and distance agree with a phone compass and map within ~5° and 5 %.

### Phase 3: Web interfaces — ✅ DONE (browser checked 2026-11-23)
- Shared WiFi, OTA and auth. Base AP (plus optional STA to the phone hotspot).
- Base web UI: live tracker list, telemetry panel, radar view, Leaflet map with track trail, last-known marker, `geo:` links, WebSocket push.
- Tracker config UI: all TR-07 settings, NVS persistence, WiFi auto-off, OTA.
- Service Worker tile pre-cache (map option A).
- **Exit:** phone in airplane mode shows the live map, and every tracker setting round-trips through a reboot.

### Phase 4: Logging, persistence and alerts — 🔄 built; power-cycle survival verified on bench
- Tracker ring-buffer log with CSV download. Base packet log, CSV and KML/GPX export, last-known position persisted.
- Alerts: signal lost, landed, low battery.
- **Exit:** power-cycle both units mid-session, and the logs and last-known position survive.
- **Status:**
  - `lib/flog`: fixed-record ring log with CRC16 slots and power-loss recovery (the header is rewritten every 16 records, and reopening walks forward on sequence numbers), plus streaming CSV/KML/GPX exporters. **10 new host tests, 39 in total.**
  - Tracker: logs every transmitted sample to `/trk.log` (80k records, 3.84 MB, ~11 h at 2 Hz). Download from the config UI.
  - Base: logs every authenticated packet with RSSI/SNR to `/base.log` (18k records). Downloads are open on the AP; clearing needs admin. Last-known position goes to NVS (≤1 write per 30 s per tracker) and is restored on boot, flagged `restored`.
  - Alerts are pushed over the WebSocket: `lost` (>10 s), `landed`, `lowbat` (<3.5 V), each with active/clear transitions. The UI shows banners, a beep and vibration.
  - Bench: the base log survived a reset (184 records, session 4). Last-known position restored after the reset. A `lost` alert fired 10 s after the tracker stopped and cleared when it resumed.

### Phase 5: Sensors, attitude and flight logic — 🔄 built; on-device tests pending
- Baro pad-reference capture and relative altitude. QMI8658 + QMC6310 Madgwick attitude (roll, pitch, heading).
- Baro + IMU + GPS state machine, plus landed beacon (0.2 Hz) and low-battery (1/min below 3.3 V) behaviour, tested on the host with recorded or synthetic flight profiles.
- **Exit:** a simulated flight profile drives the correct state transitions, an elevator or stair test shows baro altitude changing, and rotating the board moves the attitude correctly.
- **Status:**
  - `lib/flight`: Madgwick MARG/IMU fusion, hard-iron/diagonal soft-iron mag calibration, a dt-adaptive alpha-beta baro filter (gap re-seed, outlier rejection) and the flight state machine with independent debounce timers. **14 new host tests (53 in total)**: full flights with and without IMU, GPS-only, a 10-min noisy pad, a door-slam step, an elevator, jittery dt with 3 s stalls, NaN/spike handling, plus Madgwick level/tilt/gyro and mag-cal.
  - The tracker sensor task (FreeRTOS, core 1, priority 3) runs IMU at **~240 Hz** and baro at **24 Hz**, with gyro auto-zero after 2 s of stillness (measured bias −8.4/+2.3/−0.4 dps → residual < 0.25 dps) and an I2C mutex shared with the OLED.
  - D8 beacon rates: 0.2 Hz when LANDED, 1/min below 3.3 V on battery. Web UI: attitude, state, pad reference, magcal start/finish, re-arm, declination. Base: attitude and state in JSON, the web telemetry table and the OLED.
  - **Field bugs found and fixed:**
    1. The fixed-gain baro filter diverged with jittery dt, giving a false BOOST on a desk (reproduced: the old filter reached 367 m/s and then inf).
    2. A single-file LittleFS ring rewrote the whole multi-MB file every 16 records because of copy-on-write. The main loop stalled ~5.8 s, so TX fell to ~0.2 Hz and the tracker looked lost. Fix: segmented log (16 KB segments + separate header file).
    3. GNSS getters were blocking on fresh UBX data. Now non-blocking.
  - After the fixes: base RX **1.93–1.97 pkt/s** (2 Hz target), no gaps > 1.5 s, 2/235 lost; worst main-loop gap 210 ms.

### Phase 6: Two-way link — 🔄 built; range test pending
- Uplink slot, command and ACK, web UI controls, retries.
- **Exit:** rate-change and status-request commands are acknowledged at range.
- **Status:** uplink window after the 4 tracker slots, `WifiOn` and `Rearm` commands with ACKs in the tracker's own slot, duplicate-seq re-ACK. Built in both trackers. On the WisBlock, `WifiOn` turns on Bluetooth advertising instead. Rate-change and status-request commands are **not built**.

### Phase 7: Field tests — next (checklist: `tracker-fw/docs/field-session-checklist.md`)
- **First attempt, 2026-11-29, Devil's Lake bluffs:** link lost at ~250 m ground range / +21 m, RSSI −111 dBm. The signal was already ~20 dB weak at 3 m because the base was inside the car. The base log also restarted twice (14:03, 15:44), so "no packets" and "base off" could not be told apart. **Lessons:** base outside the car with a clear view of the slope; log a base heartbeat. Decoder: `tools/flog_dump.py`.
- Range walk or drive test at each modem profile (record RSSI and SNR against distance). **Blocker:** the base has SF9 fixed at build time; profile tests need a selectable SF on the base first.
- Multi-tracker test (a third board, or a simulated second tracker ID sent from the same board on alternate slots).
- Power test: measure average current and confirm NF-04.
- **Exit:** a field-test report with range, packet loss and runtime, and go/no-go for rocket hardware.

### Phase 8: Second tracker and Bluetooth config — 🔄 built 2026-11-30; partly verified
- **WisBlock tracker (`tracker_rak`)** — same protocol, TDMA, uplink and flight state machine as the Supreme. Verified on the bench: all sensors, GPS fix in Airborne <4g at 2 Hz, TDMA lock, the base decodes it at full rate alongside the Supreme, and settings/key/log persist over reboots. Not verified: the uplink from the base, log power-loss recovery, anything in flight.
- **Bluetooth config, both trackers** — Nordic UART Service carrying the serial console, so one page (`web/tracker_ble/index.html`, Chrome/Edge Web Bluetooth) configures either board. The link must be encrypted and MITM-authenticated, using a static passkey = HMAC(netkey, "ble-pin"‖id) mod 10⁶ (0001 → 614287, 0002 → 158892; `ble pin` over USB). Advertising: always while on USB; on battery for 10 min after boot / `ble on` / the base's "Wi-Fi on" command; never during BOOST–DESCENT. Paged log export (`logx`). WisBlock: pairing and page verified. Supreme: pairing and commands verified from macOS; the browser page is not yet confirmed.
- **Supreme power button** — PWR held 2 s = clean shutdown (log flushed, "POWER OFF" on the OLED). Held 6 s = hardware cut by the AXP2101. Ignored in flight except the 6 s hold. ✅ Verified by the user.
- **Exit:** both trackers configured end to end from the Bluetooth page, the WisBlock log survives a battery pull, and the uplink reaches the WisBlock.

---

## 6. Risks

| ID | Risk | Impact | Mitigation |
|---|---|---|---|
| R1 | **Board 2's AXP192 not detected and GPS missing after the sensor was removed** ("rev. 5" detection) | Base has no GPS for az/el | Phase 0 I2C scan and pad inspection. Fallback: fixed or manual base position (BS-02) |
| R2 | Supreme native USB drops or renames the port on reset. A full flash read is slow (~92 kbit/s) | Flaky flashing | Use BOOT + RST for download mode, detect the port automatically in the Makefile, use OTA after the first flash |
| R3 | GNSS loses lock during boost (the M10 limit is 500 m/s) | Gaps during boost | Airborne <4g, baro altitude fallback, last-known position, fast reacquisition (M10 hot start) |
| R4 | GPS vertical error skews elevation | Wrong pointing | Baro relative-altitude mode (§4.4) |
| R5 | 500 kHz BW reduces sensitivity | Shorter range | SF9–SF11 profiles, a better base antenna (Yagi) |
| R6 | ESP32 WiFi and LoRa share power and RF on a small board | Desense or brownouts | WiFi auto-off on the tracker, adequate battery, decoupling. Measure RSSI with WiFi on and off |
| R7 | 4 MB flash limits logs and map tiles | Less history | Ring buffers. Tiles live in the phone browser cache, not on the device |
| R8 | The Supreme (18650) is too big for most rockets, and the QMI8658 tops out at ±16 g | Not flight-ready | The Supreme is the dev/test tracker. Port `lib/` to XIAO or WisBlock nRF52 + SX1262 + ADXL375 later (RadioLib supports both) |
| R9 | **SX1262 (tracker) ↔ SX1276 (base) don't work together** | No link | Match SF/BW/CR/preamble, map the sync word (0x12 ↔ 0x1424), explicit header, CRC on, LDRO off at SF9/500k. A Phase 0 ping-pong test runs before any other radio work |
| R11 | WisBlock log and settings share internal flash (one page cache) | Corrupted network key or Bluetooth bonds; pairing fails | Fixed: log ops take InternalFS's lock and flush. Keep it that way; watch `key_fp` after firmware changes |
| R12 | WisBlock log is short (~75 min at 2 Hz) | Long pad waits overwrite the flight | Clear the log before a flight; `rearm` on the pad. Optional: RAK15002 microSD in the IO slot (conflicts with the ADXL375 plan) |
| R13 | ZOE-M8Q UART RX latch-up after framing errors | GPS stops accepting config until power-cycled | Fixed baud 9600, no scanning. A 3V3_S power cycle clears it (also resets the sensors) |
| R14 | Bluetooth reachable by strangers at the field | Unauthorised config changes | Encrypted + MITM link required; passkey derived from the network key; advertising time-limited on battery and off in flight |
| R10 | The AXP2101 power-up order is wrong, so sensors or the SD card hang the I2C/SPI bus | Sensors not found | Copy LilyGO's sequence (§3.1) exactly, including the 250 ms ALDO/BLDO power-cycle |

---

## 7. Decisions (settled 2026-11-22)

| # | Question | Decision |
|---|---|---|
| D1 | Region and band | **US 923.0 MHz, LoRa 500 kHz BW** (FCC §15.247 digital modulation). Check the board labels say 915 MHz |
| D2 | Map strategy | **Radar view + browser tile pre-cache + optional phone-hotspot (AP+STA) mode** |
| D3 | Max simultaneous trackers | **4** (500 ms TDMA frame, 4 × 110 ms slots + 60 ms uplink slot) |
| D4 | Default TX rate and power | **2 Hz, +17 dBm** (configurable 2–20 dBm. SF10 *Long* profile forces 1 Hz) |
| D5 | Sensors | **Revised 2026-11-22: use the Supreme's built-in BME280 (Must) and QMI8658 + QMC6310 for attitude (Should).** The base has no sensors |
| D6 | Packet filtering | **Network key, 4-byte truncated HMAC-SHA256** (authenticated, not encrypted), plus an optional ID allow-list |
| D6a | HMAC scope | **All packet types** (telemetry, status, command, ack) |
| D7 | Units | **Switchable. Default: altitude ft, speed mph, distance ft/mi.** Metric selectable. Stored as SI |
| D8 | Landed / low battery | **0.2 Hz beacon after landing. 1 packet/min below 3.3 V** until the battery is flat |
| D9 | Flight-size tracker (2026-11-30) | **WisBlock RAK4631 + RAK19007** (no-solder). Supreme stays as the dev tracker. High-g ADXL375 via RAK1920 later |
| D10 | Config link without Wi-Fi (2026-11-30) | **Bluetooth LE UART + Web Bluetooth page**, on both trackers. Static passkey from the network key. Always on while USB-powered, 10 min on battery, off in flight |
