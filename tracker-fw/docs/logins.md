# Logins and access

All passwords come from `secrets.ini`, which `tools/gen_netkey.sh` (`make keys`) generates once per checkout. That file is **gitignored**. Don't commit it, and don't paste its contents anywhere public.

## Default credentials (until you change them)

| What | Name / user | Password |
|---|---|---|
| Base Wi-Fi AP | `TrackerBase-XXXXXX` (last 3 bytes of the MAC) | `DEFAULT_AP_PASS` in `secrets.ini` |
| Tracker Wi-Fi AP | `Tracker-XXXXXX` | same as above |
| Web admin login (tracker page, base `/settings`, both `/update`) | `admin` | **the device's current AP password** |
| LoRa network key | — | `NETKEY_HEX` in `secrets.ini` (seeded into NVS on first boot) |

To see the current default password without opening the file in an editor:

```sh
grep ap_pass_flag tracker-fw/secrets.ini
```

## Seeing credentials on the device
- **Tracker (Supreme OLED):** the SSID, password and URL show for **10 s after power-on**. Press **BOOT** while Wi-Fi is on to show them again for 10 s.
- **Base (T-Beam OLED):** shown for 10 s after power-on, and always on the **WIFI** page. Long-press IO38 to cycle NAV → LIST → STATUS → WIFI.
- **Serial:** the base prints the AP name at boot. On either unit, `cfg` (tracker) or `stats` (base) prints the key fingerprint. The full network key is never printed.

## URLs
- Base: `http://192.168.4.1/` or `http://trackerbase.local/`. The map, radar and telemetry pages are open on the WPA2 network. Settings and firmware update need the admin login.
- Tracker: `http://192.168.4.1/` (admin login required for everything). Its Wi-Fi turns off **10 min after boot** by default. Hold **BOOT** at power-on to keep it on, or send `wifi on` over serial.

## Changing them
- **AP / admin password:** tracker page → *AP password*. Base → ☰ → *Wi-Fi settings*. Takes 8–63 characters, stored in NVS, applied on reboot.
- **Network key:** tracker page → *New key* (or *Generate key*). Base → ☰ → *Network key*. Set the **same** key on both, then check that the 8-character fingerprints match.
- **Back to build defaults:** serial `key reset` (network key). For the AP password, erase NVS with `pio run -t erase`, then reflash.

## If you're locked out
1. Read the password from the OLED (boot splash, or the base WIFI page).
2. Or run `grep ap_pass_flag secrets.ini` on the build machine. That's the default until someone changes it on the device.
3. If it was changed and forgotten: connect over USB and reflash after an NVS erase. That resets the password and network key to the `secrets.ini` defaults.
