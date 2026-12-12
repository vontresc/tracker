# Local monitor console (Web Bluetooth)

The T-Echo Plus base and the WisBlock tracker have no Wi-Fi. You monitor and configure them from a laptop browser over Bluetooth, using the pages in `web/`. A small local web server serves those pages.

## Start it

```sh
cd tracker-fw
make serve        # runs in the foreground; Ctrl-C stops it
```

Or run it in the background:

```sh
make serve-bg     # log in /tmp/tracker-web.log
make serve-stop
```

To use a different port: `make serve WEB_PORT=9000`. With no `make`: `python3 tools/serve_web.py`.

## Pages

| Page | URL |
|---|---|
| Base (T-Echo Plus): map, list, GPS card, settings | http://localhost:8765/base_ble/index.html |
| Base: raw command console | http://localhost:8765/base_ble/console.html |
| Tracker (WisBlock): status, GPS card, settings, start-up speed test, log | http://localhost:8765/tracker_ble/index.html |

1. Open the page in **Chrome or Edge**. Safari and Firefox don't support Web Bluetooth.
2. Click **Connect** and pick the device.
3. Each device asks for its 6-digit passkey the first time it pairs:
   - **Base:** shown on its STATUS page, and printed at boot over serial.
   - **Tracker:** run `ble pin` over USB serial, or see the table in `docs/field-session-checklist.md`.

## Why a server, and not just opening the file

- **Secure origin.** Web Bluetooth needs one. `http://localhost` qualifies, but a `file://` URL does not.
- **No caching.** The server sends `Cache-Control: no-store`, so after you edit a page or reflash, a reload always fetches the current files. With `python3 -m http.server`, Chrome can keep showing an old copy.
- **No rebuild for page changes.** The Bluetooth pages are served straight from `web/`, so an edit shows on the next reload. (`base_ble` reuses `web/base`, which `tools/embed_web.py` also packs into the T-Beam base firmware. A change there still needs `make base` to reach the T-Beam's Wi-Fi page.)

## Troubleshooting

- **"port 8765 is busy":** the server is probably already running. Run `make serve-stop`, then try again.
- **The device isn't in the Connect list:**
  - Check that the device is powered on.
  - Check that it isn't still connected to another tab or the phone. Each device takes one Bluetooth connection at a time.
  - On battery, the tracker advertises only for a few minutes after power-on (on USB power it advertises the whole time). Power-cycle it, or send `ble on` over serial.
- **The page looks out of date:** the no-cache server should stop this from happening. If it does happen, do a hard reload (Cmd-Shift-R). A server started some other way may be sending cached copies.
