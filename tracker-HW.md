I wish to build a gps tracker with the potential of adding additional telemetry. This wil be installed in a model rocket for tracking purposes.

I would like to have recommendations for hardware that will not require special radio licensing. I was thinking LoRa networking would be appropriate in this case.

I am looking for small footprint hardware that will have the following features.
    Small in physical size
    Built in GPS
        Good performance.
        Can handle high speeds
        Deals ok with ITAR cut outs
    potential to add additional sensors
        Baro
        Imu
    on board power (if available)
    Good LoRa Transmit power and Range.

For the ground station I plan to use a LilyGo T-beam (as I already have a few)

I would like to leave open the possibility of two way communcation.


---

## Hardware Selection — Option 1: Compact Low-Power Build (selected)

Small, low-power build based on the nRF52840 + SX1262 + u-blox M10. Picked for its small size, low current draw, and an SX1262 radio that can talk to the T-Beam ground station.

### GPS limit notes (u-blox MAX-M10S)
- The datasheet limits are **80,000 m altitude and 500 m/s**, and they assume the "Airborne <4g" dynamic model is selected.
- u-blox does not say whether these limits apply together (AND) or separately (OR). Users report the output becoming invalid above 500 m/s, so treat **500 m/s (~Mach 1.4) as a hard ceiling**. For faster flights, expect the GPS to drop out during boost and come back during coast or descent.
- Set the module to **Airborne <4g** at 5–10 Hz navigation rate. The default model filters out rocket motion and will lose the fix.

### Bill of Materials

Prices are USD as of Nov 2026, before shipping and tax. Items marked *(est.)* are estimates that I haven't checked against a live listing.

| # | Function | Part | Key specs | Qty | Unit cost | Ext. |
|---|----------|------|-----------|-----|-----------|------|
| 1 | MCU + LoRa radio | [Seeed XIAO nRF52840 & Wio-SX1262 Kit](https://www.seeedstudio.com/XIAO-nRF52840-Wio-SX1262-Kit-for-Meshtastic-p-6400.html) (SKU 102010710) | nRF52840 (BLE 5), SX1262 862–930 MHz, up to 22 dBm, LiPo charger, ~22×23×8 mm, includes LoRa antenna | 1 | $13.49 (Seeed list) – $30 (resellers) | $14–30 |
| 2 | GPS | [SparkFun GNSS Breakout MAX-M10S (Qwiic)](https://www.sparkfun.com/sparkfun-gnss-receiver-breakout-max-m10s-qwiic.html) (GPS-18037) | u-blox M10, GPS/GLONASS/Galileo/BeiDou, <25 mW, I2C (0x42)/UART, backup cell for ~1 s hot start, SMA antenna connector | 1 | $45.95 | $45.95 |
| 3 | GPS antenna | Small active GNSS patch antenna, SMA (or u.FL + SMA pigtail) | Low-profile, ~25×25 mm or smaller | 1 | ~$8–15 *(est.)* | ~$12 |
| 4 | Barometer | [Adafruit BMP390 (STEMMA QT)](https://www.adafruit.com/product/4816) — *alt:* MS5611 breakout | ~0.1 m noise, I2C/SPI | 1 | ~$11 *(est.)* | ~$11 |
| 5 | IMU | [Adafruit LSM6DSO32 (STEMMA QT)](https://www.adafruit.com/product/4692) | Accel ±4/8/16/32 g, gyro to ±2000 dps, up to 6.7 kHz | 1 | $12.50 | $12.50 |
| 6 | High-g accel *(optional)* | [Adafruit ADXL375 (STEMMA QT)](https://www.adafruit.com/product/5374) | Fixed ±200 g, I2C/SPI. Only needed if boost exceeds 32 g | 0–1 | ~$25 *(est.)* | $0–25 |
| 7 | Battery | 1S LiPo, 400–600 mAh, with protection circuit | Size it for pad time + flight + several hours of recovery beaconing | 1 | ~$8–12 *(est.)* | ~$10 |
| 8 | Arming switch | Screw switch or magnetic reed switch (rocketry type) | Must be reachable from outside the airframe | 1 | ~$5–10 *(est.)* | ~$7 |
| 9 | Interconnect | Qwiic/STEMMA QT cables (50–100 mm) + a Qwiic breakout or hand-soldered pigtail to the XIAO I2C pins | Locking JST-SH. Secure with Kapton/epoxy against vibration | 1 set | ~$5–10 *(est.)* | ~$8 |
| 10 | Mounting | Avionics sled (3D-printed), standoffs, foam | | 1 | ~$5 *(est.)* | ~$5 |

**Estimated total:** **~$125–165** per tracker without the ADXL375, and **~$150–190** with it.

### Integration notes
- **I2C bus.** All the sensors share one I2C bus (MAX-M10S 0x42, BMP390 0x77, LSM6DSO32 0x6A, ADXL375 0x53), and none of these addresses conflict. The XIAO has no Qwiic connector, so use a Qwiic adapter or solder a pigtail to its SDA/SCL pads. Running the GPS over UART instead keeps its higher-rate traffic off the bus that carries the IMU.
- **Logging.** The nRF52840 has 1 MB of flash. For full-rate IMU logging, add an SPI NOR flash chip (e.g. W25Q128, 16 MB) or a microSD breakout. Treat the onboard log as the primary flight record and the radio link as best-effort.
- **Radio power.** The SX1262 tops out at 22 dBm. Add range on the ground side first, with a handheld 915 MHz Yagi on the T-Beam (+6–10 dBi). Only move to an Ebyte E22-900M30S (30 dBm, ~700 mA when transmitting) if range tests show it's needed.
- **Regulatory (US).** Under FCC Part 15.247, use either frequency hopping (≥50 channels, ≤400 ms dwell per channel) or a 500 kHz bandwidth. Avoid 902.1 MHz and keep in mind that ham TV repeaters use 906–918 MHz. The upper part of the band, ~919–927 MHz, is usually the better choice.
- **Ground station compatibility.** Check whether each T-Beam has an SX1276 or an SX1262. The two can interoperate if spreading factor, bandwidth, coding rate, sync word and preamble all match. Test this on the bench before flying.
- **Antennas.** Mount the antennas in an RF-transparent section, such as a fiberglass or cardboard nose cone, not inside carbon fiber or metal. A vertical whip has a null straight up its axis, so a tilted or shortened dipole may give better coverage during ascent.
- **Firmware stack.** Arduino or PlatformIO with the Seeed nRF52 core, using RadioLib (SX1262), the SparkFun u-blox GNSS v3 library, and the Adafruit BMP3XX and LSM6DS libraries. Use custom firmware rather than Meshtastic so you control packet rate and frequency hopping.

### Next steps
1. Order parts for 1–2 units, including a spare GPS breakout.
2. Bring up each part on the bench: GPS fix in Airborne <4g, sensor reads, a LoRa link to the T-Beam.
3. Run a current-draw test to confirm battery sizing.
4. Do ground range tests with the stock antenna, then with a Yagi.
5. Fly first in a low-risk rocket alongside a known-good tracker.

### Sources
- MAX-M10S limits discussion: [GitHub issue](https://github.com/nrdptel/fusionspace-eridanus/issues/716), [u-blox community – COCOM](https://portal.u-blox.com/s/topic/0TO2p000000HrM8GAK/cocom), [BigRedBee – High altitude GPS](https://shop.bigredbee.com/blogs/news/high-altitude-gps-operation)
- XIAO kit specs/price: [Seeed product page](https://www.seeedstudio.com/XIAO-nRF52840-Wio-SX1262-Kit-for-Meshtastic-p-6400.html), [Seeed datasheet](https://files.seeedstudio.com/Bazaar/product_pdf/102010710.pdf), [mesh-sn.de](https://mesh-sn.de/en/devices/details/seeed-xiao-nrf52840-wio-sx1262-kit)
- Reference build: [cat-tracker](https://github.com/dgreco-debug/cat-tracker)
- Frequency guidance: [Rocketry Organization of California](https://rocstock.org/rocket-tracking/)

---

## Hardware Selection — Option 3: RAK WisBlock Modular Build (quote)

A no-solder build from snap-together modules. It uses the same nRF52840 + SX1262 radio as Option 1, but the GPS is the older **u-blox ZOE-M8Q** (M8 generation).

### Important differences from Option 1
- **GPS generation.** The ZOE-M8Q is the generation before the M10. It still supports the Airborne <4g model, but older M8 firmware typically has a **50 km altitude** limit instead of 80 km. The 500 m/s speed ceiling still applies. Check the limits in the ZOE-M8Q datasheet.
- **Base board choice.** The RAK19003 Mini base (30×35 mm) has only **Slot C (10 mm) and Slot D (23 mm)**, both on the underside. The GNSS module takes Slot C, which leaves room for just **one** more sensor. To fit baro + IMU + flash you need the **RAK19007** (Slots A–D + IO slot, about 30×60 mm). That makes it longer than Option 1, though it still fits a 38 mm airframe lengthwise.
- **Barometer range.** The RAK1902 (LPS22HB) is rated 260–1260 hPa, roughly a **10 km altitude ceiling**. For higher flights, add an MS5611 (10–1200 hPa) on the I2C header.
- **No high-g module.** WisBlock doesn't offer a high-g accelerometer. If you need more than ±16 g, wire an ADXL375 breakout to the I2C pins on the 2.54 mm header.
- **Vibration.** Each module is held by one M1.2 screw on a board-to-board connector. Add a dab of RTV or hot glue, or a Kapton strap, before flight.
- Check every module's slot placement with the [WisBlock Pin Mapper](https://docs.rakwireless.com/product-categories/wisblock/) before ordering.

### Bill of Materials

Prices are USD list prices from the [RAKwireless store](https://store.rakwireless.com/collections/all), Nov 2026. RAK store prices **exclude US shipping and the ~28% import tariff**. [Rokland](https://store.rokland.com/collections/rakwireless-products) ships from the US with tariffs included but charges more (e.g. RAK12500 $26.97 there vs $19.00 at RAK). *(est.)* = estimate, not checked against a live listing.

| # | Function | Part | Key specs | Qty | Unit cost | Ext. |
|---|----------|------|-----------|-----|-----------|------|
| 1 | Core (MCU + LoRa) | RAK4631 (order the US915 variant) | nRF52840 + SX1262, up to 22 dBm, BLE 5 | 1 | $17.99–23.99 | ~$20 |
| 2 | Base board | RAK19007 Base Board | Core + Slots A–D + IO slot, USB-C, LiPo charger, switchable 3V3_S sensor rail | 1 | $9.99 | $9.99 |
| 3 | GPS | [RAK12500](https://docs.rakwireless.com/product-categories/wisblock/rak12500/overview/) (u-blox ZOE-M8Q) | GPS/GLONASS/BeiDou/QZSS, I2C/UART, Slot A or C | 1 | $19.00 | $19.00 |
| 4 | Barometer | RAK1902 (ST LPS22HB) | 260–1260 hPa (~10 km ceiling) | 1 | $4.30 | $4.30 |
| 5 | IMU | RAK12033 (TDK IIM-42652, 6-axis) | Industrial temperature range; ±16 g accel / ±2000 dps gyro *(verify)* | 1 | $9.90 | $9.90 |
| 6 | Logging | RAK15001 (GD25Q16 SPI NOR, 16 Mbit = 2 MB) | Enough for GPS + baro at moderate rates. For full-rate IMU logging use RAK15002 microSD ($4.00, check slot requirements) | 1 | $5.00 | $5.00 |
| 7 | GPS antenna | IPEX/u.FL passive or active GNSS patch | | 1 | ~$5–10 *(est.)* | ~$8 |
| 8 | LoRa antenna | 915 MHz IPEX antenna (often not included with the bare RAK4631) | | 1 | ~$5 *(est.)* | ~$5 |
| 9 | Battery | 1S LiPo 400–600 mAh, JST-PH 2.0 (**check polarity** against the RAK base) | | 1 | ~$8–12 *(est.)* | ~$10 |
| 10 | Arming switch | Screw switch or magnetic switch | | 1 | ~$5–10 *(est.)* | ~$7 |
| 11 | Mounting | Sled, M1.2 screws (included with modules), RTV/Kapton | | 1 | ~$5 *(est.)* | ~$5 |

**Estimated total:**
- RAK parts (items 1–6): **~$68** at list price, about **$85–95** once shipping and tariffs are added, or buying the same parts at Rokland.
- **Complete tracker: ~$120–135.**
- Optional add-ons: an ADXL375 breakout (~$25) for high-g, and/or an MS5611 breakout (~$10–15) for baro above 10 km.

### Option 1 vs Option 3 at a glance
| | Option 1 (XIAO + breakouts) | Option 3 (WisBlock) |
|---|---|---|
| Cost / unit | ~$125–165 | ~$120–135 |
| GPS | MAX-M10S (80 km) | ZOE-M8Q (M8, typically 50 km) |
| Size | Smallest (depends on how it's wired) | ~30×60 mm stack |
| Assembly | Solder / Qwiic cables | Snap-in modules, no soldering |
| High-g / high-alt baro | Breakouts on the same Qwiic bus | Needs hand-wired breakouts on the header |

---

## Additional Sensor Options

These apply to both builds. For WisBlock, a native module is listed where one exists. Everything else connects over I2C (the Qwiic bus on Option 1, the 2.54 mm header on Option 3).

### Motion / attitude
| Sensor | Why | Option 1 part | WisBlock part |
|---|---|---|---|
| High-g accelerometer | Boost acceleration above 16–32 g, motor characterization | ADXL375 (±200 g), H3LIS331DL (±100/200/400 g) | — (use a breakout) |
| 9-axis IMU / magnetometer | Attitude, roll rate, heading during descent | LSM6DSO32 + LIS3MDL, or BNO085 (on-chip sensor fusion) | RAK12034 (BMX160), RAK1905 (MPU-9250) |
| Low-power accelerometer | Wake-on-motion, landing detection | LIS3DH | RAK1904 (LIS3DH), RAK12032 (ADXL313) |

### Altitude / atmosphere
| Sensor | Why | Option 1 part | WisBlock part |
|---|---|---|---|
| High-range barometer | Apogee and altitude above 10 km | MS5611 (10–1200 hPa), MS5607 | — (use a breakout) |
| Waterproof barometer | Landing in water or wet grass | LPS33HW | RAK12011 (LPS33HW) |
| Temperature / humidity / gas | Payload environment, battery temperature | BME280, BME680, SHTC3 | RAK1906 (BME680), RAK1901 (SHTC3) |

### System health and recovery
| Sensor / device | Why |
|---|---|
| Battery voltage monitor | Downlink battery state, warn before it runs out during recovery. The nRF52840 ADC through a resistor divider costs nothing extra (the RAK base already has a divider on the battery). |
| Fuel gauge (MAX17048) | More accurate battery percentage than a voltage reading |
| Piezo buzzer | Audible beacon for the final ground search |
| Light sensor (VEML7700 / RAK12010) | Detects separation or ejection when a dark airframe opens up |
| RTC with backup (RAK12002, RV-3028) | Keeps time when GPS has no fix. Usually not needed since the GPS supplies time. |
| Pyro continuity sense (read-only, optically isolated) | Reports altimeter e-match continuity over the downlink. **Read-only; the tracker never fires pyro.** |

### Payload / science (optional)
- UV or light intensity (VEML6075, LTR390) for altitude profiles
- Camera trigger output (GPIO) to start an onboard action camera at liftoff
- Strain gauge / load cell (HX711) for fin or structure loads (advanced)

### Recommended starter set
For the first flights: GPS + barometer + 6-axis IMU + battery voltage + buzzer. Add the high-g accelerometer once you know your motor's peak g, and the magnetometer if you want roll and attitude data.

### Sources (Option 3 and sensors)
- RAK store pricing: [store.rakwireless.com](https://store.rakwireless.com/collections/all), [WisBlock sensors](https://store.rakwireless.com/collections/wisblock-sensor), [WisBlock storage](https://store.rakwireless.com/products/wisblock-storage), [Rokland RAK collection](https://store.rokland.com/collections/rakwireless-products)
- Base boards: [RAK19003 datasheet](https://docs.rakwireless.com/product-categories/wisblock/rak19003/datasheet/), [RAK19001 datasheet](https://docs.rakwireless.com/product-categories/wisblock/rak19001/datasheet/), [Kilo Electronics WisBlock overview](https://kiloelectronics.com/en/what-is-wisblock/)
- Module list and examples: [WisBlock docs](https://docs.rakwireless.com/product-categories/wisblock/), [RAKWireless/WisBlock GitHub](https://github.com/RAKWireless/Wisblock), [beegee-tokyo sensor firmware](https://github.com/beegee-tokyo/WisBlock-Sensor-For-LoRaWAN/blob/main/README.md), [Meshtastic WisBlock peripherals](https://meshtastic.org/docs/hardware/devices/rak-wireless/wisblock/peripherals/)
