# Field session checklist — walk test, range test, two trackers

One outing that covers the remaining field items in the plan:
- **Phase 2:** base azimuth and distance agree with phone and map (≤5°, ≤5 %)
- **Phase 4:** logs and last-known position survive a mid-session power cycle
- **Phase 5:** baro altitude and attitude respond correctly
- **Phase 6:** an uplink command is acknowledged at range
- **Phase 7:** range walk, two trackers at once, battery runtime
- **Phase 8:** WisBlock uplink and Bluetooth config in the field

Plan for **3–4 hours**. Pick a site with a long clear line of sight **and** a slope or bluff, so you can test both range and elevation. Last time at Devil's Lake the link died at ~250 m because the base was inside the car. **The base goes outside this time.**

---

## 1. The night before (at the desk, on USB)

### Charge
- [ ] Supreme 18650 full (≥4.15 V on `status` / OLED)
- [ ] WisBlock LiPo full (≥4.15 V on `status`)
- [ ] Base T-Beam 18650 full
- [ ] Phone and laptop charged; laptop has Chrome

### Clear the tracker logs (both are full of old data)
Save anything you want first, then:
- [ ] Supreme: Wi-Fi page → **Flight log → CSV** (keeps a copy), then **Clear log**. Or serial `log clear`.
- [ ] WisBlock: serial `log clear`, or the Bluetooth page → **Clear log**
- [ ] Base: base web page → log → download, then clear (needs admin)

### Check identity and keys (serial `cfg` on each)
| Unit | ID | Slot | key_fp | BLE passkey |
|---|---|---|---|---|
| Supreme | 0001 | 0 | `0ea5cecb` | 614287 |
| WisBlock | 0002 | 1 | `0ea5cecb` | 158892 |
| Base | — | — | `0ea5cecb` | — |

- [ ] All three `key_fp` match. If one doesn't, nothing from that tracker will decode.
- [ ] Both trackers: profile `normal`, rate 2 Hz, dyn 8 (airborne <4g), power 17 dBm

### Bluetooth dry run (so you're not debugging pairing in a field)
- [ ] `cd tracker-fw && make serve`, then open `http://localhost:8765/tracker_ble/index.html` in Chrome (see `docs/web-console.md`)
- [ ] Connect to **Tracker-0001**: status loads, change `name` and save, change it back
- [ ] Connect to **Tracker-0002**: same
- [ ] Optional: save the page to the phone (Android Chrome) for use without a laptop

### Base settings
- [ ] `units imperial` (or metric, your choice)
- [ ] `mode auto` (live GPS; you'll lock it on site)

### Pack
- [ ] Base T-Beam, its antenna, **something to raise it**: tripod, pole, or the car roof on a box. At least 1.5 m up, outside the car.
- [ ] Supreme tracker, WisBlock tracker (both antennas fitted: LoRa and GPS)
- [ ] USB cables, small power bank (for a dead unit or a USB re-flash)
- [ ] Phone with a compass app set to **true north**, plus a map app with "measure distance"
- [ ] Notebook or this checklist printed; tape measure (optional)
- [ ] Laptop logging the base serial (recommended; see §2)

---

## 2. Base setup on site

- [ ] Place the base **outside the car**, raised, with a clear view of the area you'll walk, including the slope.
- [ ] Power on, wait for GPS (OLED shows `GPS`), then lock its position: serial `pos here` (or a surveyed point, `pos <lat> <lon> <alt>`). This removes the base's own GPS wander.
- [ ] **Start a serial log on the laptop.** This is the base heartbeat that was missing last time:
  ```
  pio device monitor -p /dev/cu.usbserial-* -b 115200 | tee base-$(date +%Y%m%d-%H%M).log
  ```
  Every received packet is a JSON line with `rssi`, `snr`, `az`, `el`, `rng`, `gnd`. Type `stats` every so often; it also proves the base is alive.
- [ ] Write down: base location, height above ground, antenna orientation, weather.

## 3. Tracker check at the base (0 m)

With both trackers beside the base:
- [ ] Both power on, GPS fix (Supreme OLED `3D`; WisBlock green LED steady, blinking = searching)
- [ ] Base receives **0001 and 0002**: OLED LIST page shows both; ~2 packets/s each in the serial log
- [ ] Note RSSI at 1 m for each: should be about **−40 to −60 dBm** with the base outside. If it reads −75 like last time, something is still blocking.
- [ ] `rearm` both (Bluetooth page or serial) and keep them still for 2 s: state PAD, gyro zeroed

### Phase 5 quick checks (5 min)
- [ ] **Attitude:** hold each tracker nose-up, then tilt about 45°. The base telemetry `pitch` follows (≈90 → ≈45).
- [ ] **Baro:** raise a tracker about 2 m (arm's length overhead, or a step ladder). Relative altitude (`rel` on `status`) moves about +2 m and returns.
- [ ] Supreme only: compass calibration (Wi-Fi page → **Calibrate compass**, figure-8s, Finish).

## 4. Walk test — Phase 2 (azimuth and distance accuracy)

Carry **one** tracker (the Supreme, since it has a screen). At each point, wait for `age` < 1 s on the base OLED, then record:

| # | Target | Base AZ | Phone bearing (true) | Base gnd range | Map distance | ΔAz | ΔDist % |
|---|---|---|---|---|---|---|---|
| 1 | ~50 m N | | | | | | |
| 2 | ~100 m E | | | | | | |
| 3 | ~200 m S/W | | | | | | |
| 4 | ~400 m | | | | | | |
| 5 | top of the slope (EL check) | | | | | EL: | |

**Pass:** |ΔAz| ≤ 5° and |ΔDist| ≤ 5 % at every point ≥100 m. Elevation only needs the right sign and rough size.

## 5. Range walk — Phase 7

Carry **both** trackers together, so you get two radios and two antennas over the same path. Walk out along the clearest line, then up the slope.

- [ ] Every ~100 m (or at landmarks), stop for 30 s and note the time. The base log has everything else.

| Time | Place / landmark | Ground range | Height vs base | 0001 RSSI / SNR | 0002 RSSI / SNR | Notes (trees, ridge…) |
|---|---|---|---|---|---|---|
| | | | | | | |
| | | | | | | |
| | | | | | | |

- [ ] **Keep going after packets stop** (base OLED `LOST`). Note where the link drops and where it comes back.
- [ ] At the farthest point, with signal: **test the uplink (Phase 6)**. From the base serial:
  ```
  cmd 0002 rearm
  cmd 0001 rearm
  ```
  The base prints the ACK. The tracker's state returns to PAD. Record the range.
- [ ] **Don't change the tracker profile in the field.** The base is fixed at SF9 (`normal`) in firmware. A tracker on `fast` or `long` will go silent at the base. Profile comparisons need a base build with a selectable SF (not built yet).

SF9 / 500 kHz decodes down to about **SNR −10 dB**. If SNR is still positive where packets stop, suspect a blocked path or a base fault, not range.

## 6. Two-tracker check — Phase 7

Already running if you carried both. Confirm in the base log:
- [ ] Both IDs at ~2 Hz each while together; no `replay` or `full` count growth in `stats`
- [ ] Both stay in TDMA (`status` → `"tdma":1`), slots 0 and 1, with no collisions (loss similar for both)

## 7. Power-cycle survival — Phase 4

At the end, back near the base:
- [ ] Note the log counts (`log` on each tracker, `stats` on the base)
- [ ] **Supreme:** hold PWR 2 s → "POWER OFF". Press PWR to turn on. The log count is ≥ the noted value.
- [ ] **WisBlock:** unplug the battery for 5 s (no USB connected), reconnect. `log` count ≥ the noted value, `cfg` unchanged, `key_fp` still `0ea5cecb`. **This is the untested power-loss path.**
- [ ] **Base:** power-cycle. The last-known positions come back (`restored: true`) and the log survives.

## 8. Bluetooth in the field — Phase 8

- [ ] With trackers on battery, connect from the phone or laptop within 10 min of power-on: status loads
- [ ] After 10 min unconnected, a tracker stops advertising. `cmd 0002 wifi` from the base turns WisBlock Bluetooth back on (it has no Wi-Fi); `cmd 0001 wifi` turns on Supreme Wi-Fi + Bluetooth.

## 9. Battery runtime — Phase 7 (NF-04)

- [ ] Note the time and battery voltage of each tracker at power-on and at the end (`status` → `bat`)
- [ ] If time allows, leave both transmitting near the base until the end of the session

| Unit | Start time / V | End time / V | ΔV / hour |
|---|---|---|---|
| Supreme | | | |
| WisBlock | | | |

---

## 10. After the session (at the desk)

- [ ] Download all three logs:
  - Supreme: Wi-Fi page → CSV / KML
  - WisBlock: Bluetooth page → CSV / KML, or serial `log csv`
  - Base: base web page → CSV / KML
- [ ] Keep the laptop serial log (`base-*.log`)
- [ ] If any log is missing, dump the flash directly: `tools/flog_dump.py` decodes T-Beam LittleFS dumps
- [ ] Write the field-test report: range per tracker (first loss, last good, RSSI/SNR vs distance), walk-test table, uplink range, runtime, issues. Go / no-go for rocket hardware.

## Quick reference

| Need | Command |
|---|---|
| Base position lock | `pos here` · `mode fixed` · `pos clear` |
| Base status | `stats` · `page nav|list|status|wifi` · `next` |
| Uplink | `cmd <id> rearm` · `cmd <id> wifi` |
| Tracker status | `status` · `cfg` · `log` |
| Tracker settings | `set power 17` · `rearm` (keep `profile normal`: the base is fixed at SF9) |
| Bluetooth | `ble` · `ble on` · `ble pin` (USB only) |
| Supreme power | hold PWR 2 s = off, 6 s = hard off, press = on |
