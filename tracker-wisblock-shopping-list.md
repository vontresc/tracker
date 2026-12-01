# WisBlock Rocket Tracker — Shopping List (No-Solder Build)

A rocket tracker you can put together without soldering. It is built on RAKwireless WisBlock and has an **optional ADXL375 ±200 g accelerometer**. Every part either plugs into the WisBlock base board or connects with a Qwiic/STEMMA QT cable or a JST battery cable.

Prices are in USD as of **Nov 2026** and do not include tax or shipping. Items marked *(est.)* are estimates. Check every price before ordering.

---

## Where to buy

| Vendor | Notes |
|---|---|
| [RAKwireless Store](https://store.rakwireless.com/collections/all) | Lowest list prices. Ships from China, and US orders add shipping plus roughly 25–28% import tariff. |
| [Rokland](https://store.rokland.com/collections/rakwireless-products) | US distributor for RAK. Prices are higher, but they include tariffs and ship from inside the US. |
| [Adafruit](https://www.adafruit.com) | ADXL375 breakout, STEMMA QT cables, LiPo batteries, switch cable. |

**Tip:** buy everything from Rokland plus Adafruit and you only pay two domestic shipping charges with no tariff surprises. Buying from RAK direct is only worth it for a larger order of several trackers.

---

## A. Core tracker (required)

| ✔ | # | Item | Part / SKU | Purpose | Qty | RAK list | Rokland | Notes |
|---|---|------|-----------|---------|-----|----------|---------|-------|
| ☐ | 1 | WisBlock Core | **RAK4631** — **US915** variant | nRF52840 MCU + SX1262 LoRa (up to 22 dBm) + BLE | 1 | $17.99–23.99 | $17.97–19.97 | Choose the 915 MHz version. |
| ☐ | 2 | Base board | **RAK19007** WisBlock Base Board 2nd Gen | Holds the core, sensor slots A–D, and the IO slot (the IO slot is needed for the ADXL375 adapter). Also has USB-C and a LiPo charger. | 1 | $9.99 | ~$12 *(est.)* | Use this one, not the RAK19003 mini, which has only 2 slots and no IO slot. |
| ☐ | 3 | GNSS | **RAK12500** (u-blox ZOE-M8Q) | GPS / GLONASS / BeiDou. Set it to the Airborne <4g dynamic model. | 1 | $19.00 | $26.97 | Check whether a GNSS antenna is included. |
| ☐ | 4 | Barometer | **RAK1902** (ST LPS22HB) | Altitude and apogee | 1 | $4.30 | ~$6–8 *(est.)*, sold as a 2-pack | Rated 260–1260 hPa, which is roughly a 10 km ceiling. |
| ☐ | 5 | IMU | **RAK12033** (TDK IIM-42652, 6-axis) | Acceleration and rotation, ±16 g | 1 | $9.90 | ~$13 *(est.)* | |
| ☐ | 6 | Flash logging | **RAK15001** (GD25Q16, 2 MB SPI NOR) | Onboard flight log | 1 | $5.00 | ~$7 *(est.)* | Fits any slot A–D. |
| ☐ | 7 | LoRa antenna | 915 MHz antenna, **IPEX/u.FL** connector | Radio | 1 | ~$3–6 *(est.)* | ~$5–8 *(est.)* | Skip this if your RAK4631 listing says an antenna is included. |
| ☐ | 8 | GNSS antenna | Active or passive GPS patch, **IPEX/u.FL** connector | GPS | 1 | ~$4–8 *(est.)* | ~$6–10 *(est.)* | Skip this if one comes with the RAK12500. |
| ☐ | 9 | Battery | 1S LiPo **500 mAh**, **JST-PH 2.0** connector, e.g. [Adafruit #1578](https://www.adafruit.com/product/1578) | Power | 1 | — | — | ~$8 *(est.)* at Adafruit. **Check polarity first; see warning below.** |
| ☐ | 10 | Power switch | [Adafruit #3064 JST-PH extension cable with on/off switch](https://www.adafruit.com/product/3064) | Arming switch that plugs in, no soldering | 1 | — | — | ~$3 *(est.)*. The cable is about 20 in long, so coil it and tie it down. |
| ☐ | 11 | USB-C cable | USB-C data cable | Programming and charging | 1 | — | — | Probably already on hand. |

**Core tracker subtotal (Rokland + Adafruit): about $105–125.**

---

## B. Optional: ADXL375 high-g accelerometer (no-solder add-on)

The parts connect like this:

```
RAK19007 IO slot ──▶ RAK1920 Sensor Adapter ──Qwiic/STEMMA QT cable──▶ Adafruit ADXL375 breakout
```

| ✔ | # | Item | Part / SKU | Purpose | Qty | Price | Notes |
|---|---|------|-----------|---------|-----|-------|-------|
| ☐ | 12 | Sensor adapter | **RAK1920** WisBlock Sensor Adapter (Qwiic / Grove / mikroBUS) | Provides a Qwiic port from the IO slot | 1 | $5.30 (RAK) / $9.97 (Rokland) | Firmware must switch on 3V3_S (set `WB_IO2` HIGH) or the adapter gets no power. |
| ☐ | 13 | High-g accelerometer | [**Adafruit ADXL375** (#5374), STEMMA QT](https://www.adafruit.com/product/5374) | ±200 g, 3-axis, I2C address 0x53 | 1 | ~$25 *(est.)* | The included header pins are optional; you don't need them with the Qwiic cable. |
| ☐ | 14 | Cable | STEMMA QT / Qwiic JST-SH 4-pin cable, **50 mm or 100 mm** (Adafruit #4210 / #4399) | Connects the adapter to the ADXL375 | 1 | ~$1 *(est.)* | Keep the cable short to reduce flex and vibration. |
| ☐ | 15 | Mounting hardware | M2.5 nylon standoffs and screws (Adafruit or similar) | Holds the ADXL375 rigidly to the sled | 1 set | ~$3–5 *(est.)* | A loosely mounted accelerometer gives bad data. |

**ADXL375 add-on subtotal: about $35–40.**

---

## C. Mounting and assembly supplies (no soldering)

| ✔ | Item | Purpose | Est. cost |
|---|------|---------|-----------|
| ☐ | 3D-printed avionics sled (or plywood sled cut to size) | Holds the board stack inside the airframe | ~$5 |
| ☐ | Kapton tape | Holds modules and connectors in place against vibration | ~$5 |
| ☐ | Removable RTV silicone or hot glue | Holds IPEX/u.FL antenna connectors and the Qwiic plug in place | ~$5 |
| ☐ | Small zip ties / velcro strap | Battery and cable management | ~$3 |
| ☐ | M1.2 screws (spares) | WisBlock modules come with them, but they are easy to lose | ~$3 |

**Supplies subtotal: about $15–20** (enough for several builds).

---

## Totals

| Configuration | Estimated cost |
|---|---|
| Core tracker (A) + supplies (C) | **~$120–145** |
| Core tracker + ADXL375 add-on (A + B + C) | **~$155–185** |
| Each additional tracker (supplies already on hand) | ~$105–125, or ~$140–165 with the ADXL375 |

---

## Slot assignment plan (RAK19007)

| Slot | Module | Why |
|---|---|---|
| Core | RAK4631 | |
| **Slot C** | RAK12500 GNSS | Pin 10 connects to `WB_IO4`. In slot A, pin 10 would be `WB_IO2`, which also switches the 3V3_S sensor rail, so resetting the GPS would power-cycle every sensor ([MeshCore #2222](https://github.com/meshcore-dev/MeshCore/issues/2222)). Slot C has no UART, so the GPS has to run over I2C. |
| Slot A | RAK1902 barometer | I2C |
| Slot B | RAK12033 IMU | I2C. Check which IO pin its interrupt line maps to in this slot. |
| Slot D | RAK15001 flash | SPI. Works in any slot. |
| IO slot | RAK1920 adapter → ADXL375 | Qwiic connection |

> ⚠️ **Before ordering, run this layout through the [WisBlock Pin Mapper](https://docs.rakwireless.com/product-categories/wisblock/)** to check for pin conflicts. That matters most for SPI chip-selects (RAK15001) and for the RAK1920, which shares the I2C and UART lines.

**I2C addresses (none conflict):** ZOE-M8Q 0x42 · LPS22HB 0x5C/0x5D · IIM-42652 0x68/0x69 · ADXL375 0x53

---

## ⚠️ Pre-purchase / pre-flight checks

1. **Battery polarity.** Small LiPo makers don't all wire JST-PH connectors the same way. Before you plug a battery in, compare its red and black wires with the **+/− markings next to the RAK19007 battery connector**. Reversed polarity can damage the board. If they don't match, use a polarity-matched battery (RAK sells some) or buy a reversing adapter cable. Do not cut and resolder the battery leads.
2. **Do not connect a solar panel** to the battery. The RAK19007 supports only 3.7–4.2 V rechargeable LiPo/Li-ion on its battery input.
3. **Frequency band.** Order the **US915** RAK4631, and make sure your T-Beams are 915 MHz units.
4. **T-Beam radio chip.** Check whether your ground station uses an SX1276 or an SX1262. They can talk to each other if spreading factor, bandwidth, coding rate, sync word, and preamble all match, but test that on the bench first.
5. **GPS mode.** Set the ZOE-M8Q to the **Airborne <4g** dynamic model. The usable limits are roughly **50 km altitude and 500 m/s**.
6. **Barometer ceiling.** The RAK1902 is good to about 10 km. Any higher-altitude barometer you can plug in without soldering would also need the RAK1920's Qwiic port. You can daisy-chain Qwiic devices, for example a STEMMA QT MS5611 breakout if you can find one, or the Adafruit BMP390 (300–1250 hPa, which is a similar ceiling).
7. **Arming switch.** The Adafruit #3064 inline switch is fine for bench work and low-power flights. For high-power flights, look for a rocketry screw switch with **screw terminals**: it is rated for flight vibration and you can operate it from outside the airframe, still without soldering.
8. **Antenna placement.** Both antennas need an RF-transparent section, such as a fiberglass or cardboard nose cone or coupler. They will not work through carbon fiber or metal.

---

## Software (free)

- **PlatformIO** or **Arduino IDE** with the [RAK nRF52 BSP](https://github.com/RAKWireless/WisBlock)
- **RadioLib** (SX1262 LoRa)
- **SparkFun u-blox GNSS Arduino Library**: v3 supports the M8 and lets you set the Airborne dynamic model
- **Adafruit ADXL375 / ADXL343** library and the **Adafruit Unified Sensor** library
- An LPS22HB library (STM32duino LPS22HB or RAK example) and an IIM-42652 driver (see the RAK examples)
- Per-module example code: [RAKWireless/WisBlock examples](https://github.com/RAKWireless/WisBlock)

---

## Sources
- RAK store pricing: [all products](https://store.rakwireless.com/collections/all), [sensors](https://store.rakwireless.com/collections/wisblock-sensor), [storage](https://store.rakwireless.com/products/wisblock-storage), [interface modules](https://store.rakwireless.com/collections/wisblock-interface)
- Rokland: [RAKwireless collection](https://store.rokland.com/collections/rakwireless-products), [RAK1920](https://store.rokland.com/products/rakwireless-rak1920-sensor-adapter-for-click-qwiic-and-grove-modules-100002), [RAK12500](https://store.rokland.com/products/rak-wireless-rak12500-gnss-gps-location-module-u-blox-zoe-m8q)
- RAK docs: [RAK19007 datasheet](https://docs.rakwireless.com/product-categories/wisblock/rak19007/datasheet/), [RAK12500](https://docs.rakwireless.com/product-categories/wisblock/rak12500/overview/), [RAK1920 quick start](https://docs.rakwireless.com/product-categories/wisblock/rak1920/quickstart/), [RAK15001 datasheet](https://docs.rakwireless.com/product-categories/wisblock/rak15001/datasheet/)
- Slot / reset issue: [MeshCore #2222](https://github.com/meshcore-dev/MeshCore/issues/2222)
- Adafruit: [ADXL375 #5374](https://www.adafruit.com/product/5374), [JST switch cable #3064](https://www.adafruit.com/product/3064)
