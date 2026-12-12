# Wrapper so PlatformIO always uses the corporate CA bundle + Zscaler intermediate
export REQUESTS_CA_BUNDLE := $(HOME)/.local/share/pio-certs/ca-bundle-plus-zscaler-int.pem
export SSL_CERT_FILE      := $(HOME)/.local/share/pio-certs/ca-bundle-plus-zscaler-int.pem
export PLATFORMIO_SETTING_ENABLE_TELEMETRY = no

# Ports: tracker = Supreme native USB (app: usbmodem<serial>, ROM bootloader: usbmodem2040x)
#        base    = T-Beam 1.1 CH9102 (usbserial-*)
TRACKER_PORT ?= $(firstword $(wildcard /dev/cu.usbmodem*))
BASE_PORT    ?= $(firstword $(wildcard /dev/cu.usbserial*))
# Supreme: if it's already in the ROM bootloader (BOOT+RST), don't try to reset it again.
TRACKER_BEFORE := $(if $(findstring usbmodem2040,$(TRACKER_PORT)),no_reset,default_reset)

# T-Echo Plus handheld base: nRF52 UF2 bootloader, nrfutil DFU over USB (1200-bps touch)
TECHO_PORT   ?= $(firstword $(wildcard /dev/cu.usbmodem*))

.PHONY: build test tracker base techo mon-techo hw-tracker hw-base mon-tracker mon-base ports clean keys serve serve-bg serve-stop
keys:         ; @./tools/gen_netkey.sh
build: keys   ; pio run
test:         ; pio test -e native
tracker: keys ; PLATFORMIO_UPLOAD_FLAGS="--before=$(TRACKER_BEFORE)" pio run -e tracker -t upload --upload-port $(TRACKER_PORT)
base: keys    ; pio run -e base -t upload --upload-port $(BASE_PORT)
techo: keys   ; pio run -e base_techo -t upload --upload-port $(TECHO_PORT)
mon-techo:    ; pio device monitor -p $(TECHO_PORT) -b 115200
hw-tracker:   ; PLATFORMIO_UPLOAD_FLAGS="--before=$(TRACKER_BEFORE)" pio run -e hwtest_tracker -t upload --upload-port $(TRACKER_PORT)
hw-base:      ; pio run -e hwtest_base -t upload --upload-port $(BASE_PORT)
mon-tracker:  ; pio device monitor -p $(TRACKER_PORT) -b 115200
mon-base:     ; pio device monitor -p $(BASE_PORT) -b 115200
ports:        ; @ls /dev/cu.usb* 2>/dev/null
clean:        ; pio run -t clean

# Web Bluetooth console pages (web/) on http://localhost:$(WEB_PORT). See docs/web-console.md.
WEB_PORT ?= 8765
serve:        ; python3 tools/serve_web.py --port $(WEB_PORT)
serve-bg:     ; @nohup python3 tools/serve_web.py --port $(WEB_PORT) > /tmp/tracker-web.log 2>&1 & sleep 1; cat /tmp/tracker-web.log
serve-stop:   ; @pids=$$(lsof -ti tcp:$(WEB_PORT) -sTCP:LISTEN); [ -n "$$pids" ] && kill $$pids && echo "stopped" || echo "not running"
