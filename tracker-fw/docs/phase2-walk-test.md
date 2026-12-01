# Phase 2 walk test — base navigation display

**Goal (exit criterion):** the azimuth and distance on the base OLED agree with a phone compass and map within about **5°** and **5 %**.

## Setup
1. Take both units outside with a clear sky and let each get a GPS fix. Watch the OLED header: it reads `GPS` once the base has a live fix.
2. Put the base on a fixed spot. If you have a known surveyed point, enter it over serial with `pos <lat> <lon> <alt_m>` and `mode fixed`. Otherwise use `pos here` to lock the current GPS fix.
   - Locking the position removes the base's own GPS wander (±3–5 m), which matters at short range.
3. Units: `units imperial` (default) or `units metric`. The setting is saved in NVS.
4. On your phone, open a compass app set to **true north** (not magnetic). Near Madison, WI, declination is about 2–3° W.

## Procedure
Carry the tracker to each spot below. At each one, wait for `age` < 1 s on the base, then record:

| # | Target | Base OLED AZ | Phone bearing (true) | Base Rng/Gnd | Map/phone distance | ΔAz | ΔDist % |
|---|---|---|---|---|---|---|---|
| 1 | ~50 m due N | | | | | | |
| 2 | ~100 m E | | | | | | |
| 3 | ~200 m SW | | | | | | |
| 4 | ~400 m any | | | | | | |
| 5 | Upstairs or on a hill (EL check) | | | | | | |

- **Phone bearing:** stand at the base and point the phone at the tracker. Or drop pins for both spots on Google/Apple Maps and use "measure distance" for the distance and the bearing.
- **Pass:** |ΔAz| ≤ 5° and |ΔDist| ≤ 5 % at every point ≥ 100 m away. Under 50 m, GPS error (±2–5 m on each unit) dominates, so expect up to ~10°.
- **Elevation:** only the sign and rough size are meaningful at walking range. GPS vertical error is 2–3× horizontal, and that's why Phase 5 adds baro-relative altitude.

## Button and pages
- **Short press (IO38):** next tracker
- **Long press (>0.8 s):** next page, cycling NAV → LIST → STATUS
- **NAV page:** large azimuth with compass point, large elevation, slant range, ground range, height difference, and data age / RSSI / SNR. Shows `LOST Ns` once no packet has arrived for 10 s.

## Serial console (115200 baud, newline-terminated)
```
help
pos 43.0909 -89.3508 260     # fixed base position (lat lon alt_m)
pos here                     # copy the current GPS fix to the fixed position
pos clear
mode auto | gps | fixed      # auto = live GPS, else fixed, else stale GPS
units imperial | metric
page nav | list | status
next
stats
```
Every received telemetry line includes `az`, `el`, `rng`, `gnd` and `bsrc` (base position source) whenever both positions are known. Logging that output gives you the test record automatically.
