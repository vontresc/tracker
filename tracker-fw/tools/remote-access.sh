#!/usr/bin/env bash
# remote-access.sh — publish the tracker base-station page on the internet through a Cloudflare tunnel,
# so a phone on mobile data can follow the rocket.
#
# Run this on a personal computer that is on the SAME home Wi-Fi / hotspot as the base station.
#
#   phone (LTE) ──https──▶ Cloudflare ──tunnel──▶ this computer ──LAN──▶ base station (STA side)
#
# One-time base setup: join the base's own Wi-Fi (TrackerBase-XXXXXX), open http://192.168.4.1/settings,
# tick "Join a hotspot as well", enter your home Wi-Fi / hotspot name and password, Save & restart.
# The base then shows up on your LAN as http://trackerbase.local.
#
# Security: the base demands the admin login (user "admin", the base Wi-Fi password) for every request
# that arrives over home Wi-Fi, including the live data feed. This script checks that before publishing
# and refuses to publish an unprotected page.
#
# Usage:
#   tools/remote-access.sh                    # find trackerbase.local, open a temporary *.trycloudflare.com URL
#   tools/remote-access.sh 192.168.1.57       # base address given explicitly
#   tools/remote-access.sh --check            # only find and verify the base; don't start a tunnel
#   tools/remote-access.sh --named NAME HOST  # use a named tunnel you've created on your own Cloudflare
#                                             # domain (stable URL); see "Named tunnel" at the bottom
#   tools/remote-access.sh --no-auth          # publish WITHOUT a login, e.g. from a laptop joined to the
#                                             # base's own Wi-Fi (192.168.4.1). Asks you to confirm.
#   tools/remote-access.sh --no-auth --yes    # same, no confirmation prompt
#
# --no-auth: this computer still needs internet on another interface (Ethernet, or a phone tethered by
# USB/Bluetooth), because joining the base's Wi-Fi gives you no internet over Wi-Fi.
#
# Stop with Ctrl-C. The URL changes every time a quick tunnel starts.
set -euo pipefail

MDNS_NAME="${BASE_MDNS:-trackerbase.local}"
MODE=quick; NAMED=""; NAMED_HOST=""; BASE=""; NOAUTH=0; YES=0
while [ $# -gt 0 ]; do
  case "$1" in
    --check) MODE=check ;;
    --no-auth|--open) NOAUTH=1 ;;
    --yes|-y) YES=1 ;;
    --named) MODE=named; NAMED="${2:?--named needs a tunnel name}"; NAMED_HOST="${3:?--named needs a hostname}"; shift 2 ;;
    -h|--help) sed -n '2,34p' "$0"; exit 0 ;;
    *) BASE="$1" ;;
  esac
  shift
done

red()  { printf '\033[31m%s\033[0m\n' "$*"; }
grn()  { printf '\033[32m%s\033[0m\n' "$*"; }
ylw()  { printf '\033[33m%s\033[0m\n' "$*"; }
die()  { red "✗ $*"; exit 1; }

# ---------- 1. tools ----------
need_cloudflared() {
  command -v cloudflared >/dev/null 2>&1 && return
  ylw "cloudflared is not installed."
  if command -v brew >/dev/null 2>&1; then
    read -r -p "Install it with Homebrew now? [y/N] " a
    [[ "$a" =~ ^[Yy] ]] && brew install cloudflared && return
  fi
  echo "Install it from https://developers.cloudflare.com/cloudflare-one/connections/connect-networks/downloads/"
  echo "  macOS:  brew install cloudflared"
  echo "  Debian/Ubuntu/Raspberry Pi: see the link above (apt repo pkg.cloudflare.com)"
  exit 1
}
command -v curl >/dev/null 2>&1 || die "curl is required"

# ---------- 2. find the base ----------
resolve_mdns() {
  local n="$1" ip=""
  if [ "$(uname)" = Darwin ]; then
    # dns-sd never exits on its own; give it 3 s
    ip=$( (dns-sd -G v4 "$n" & p=$!; sleep 3; kill $p 2>/dev/null) 2>/dev/null \
          | awk '/Add/ && $6 ~ /^[0-9]+\./ {print $6; exit}')
  elif command -v avahi-resolve >/dev/null 2>&1; then
    ip=$(timeout 4 avahi-resolve -4 -n "$n" 2>/dev/null | awk '{print $2; exit}')
  elif command -v getent >/dev/null 2>&1; then
    ip=$(getent ahostsv4 "$n" 2>/dev/null | awk '{print $1; exit}')
  fi
  printf '%s' "$ip"
}

if [ -z "$BASE" ]; then
  echo "Looking for the base as $MDNS_NAME …"
  BASE=$(resolve_mdns "$MDNS_NAME")
  [ -n "$BASE" ] || die "Couldn't find $MDNS_NAME on this network.
  - Is the base powered on and set to join this Wi-Fi? (base page → Settings → Join a hotspot)
  - Is this computer on the same Wi-Fi?
  - Or pass the base's IP address: $0 192.168.x.y (check your router's client list)"
fi
grn "✓ base address: $BASE"

case "$BASE" in
  192.168.4.*) [ "$NOAUTH" = 1 ] || die "$BASE is the base's own access point. Requests from there don't need a password,
  so publishing it would put the page on the internet unprotected.
  Either put the base on your home Wi-Fi (Settings → Join a hotspot) and run this from a computer on that
  network, or rerun with --no-auth to publish it without a login." ;;
esac

# ---------- 3. verify it's the base and whether it's password-protected ----------
code=$(curl -s -o /dev/null -w '%{http_code}' -m 5 "http://$BASE/api/info" || true)
OPEN=0
case "$code" in
  401) grn "✓ base answers and requires a login (good — the public URL will be protected)" ;;
  200)
    fw=$(curl -s -m 5 "http://$BASE/api/info" | sed -n 's/.*"fw":"\([^"]*\)".*/\1/p')
    [ "$fw" = tracker ] && die "That's a tracker (fw=tracker), not the base station. Point this at the base."
    if [ "$NOAUTH" = 1 ]; then
      ylw "! $BASE answers WITHOUT a login (fw=${fw:-unknown}) — publishing it open, as requested (--no-auth)"
      OPEN=1
    else
      die "$BASE answered WITHOUT asking for a password (fw=${fw:-unknown}). Refusing to publish it.
  This happens when this computer reaches the base through its own access point instead of home Wi-Fi,
  or the base runs firmware older than the STA-login change. Update the base firmware and retry,
  or rerun with --no-auth to publish it without a login."
    fi ;;
  000) die "No answer from http://$BASE/ — wrong address, or the base isn't on this network." ;;
  *)   die "Unexpected HTTP $code from http://$BASE/api/info" ;;
esac

if [ "$OPEN" = 1 ]; then
  ylw "────────────────────────────────────────────────────────────────────────"
  ylw " WARNING: no password. Anyone who gets the URL can:"
  ylw "   • see the live tracker and base positions"
  ylw "   • use the page's controls: re-arm the tracker, turn its Wi-Fi on, change"
  ylw "     the base position mode, clear the log/last-known positions — and change"
  ylw "     the network key, which would cut the tracker off until you set it back"
  ylw " (Wi-Fi settings and firmware upload still need the admin login.)"
  ylw " The quick-tunnel URL is random, but treat it like a password; share it only"
  ylw " with people you trust and stop the tunnel (Ctrl-C) when you're done."
  ylw "────────────────────────────────────────────────────────────────────────"
  if [ "$YES" != 1 ] && [ "$MODE" != check ]; then
    read -r -p "Type 'open' to publish without a password: " a
    [ "$a" = open ] || die "Not confirmed — nothing published."
  fi
else
  read -r -s -p "Base admin password (the base Wi-Fi password; only used to test the login, not stored): " PASS; echo
fi
if [ "$OPEN" = 0 ] && [ -n "${PASS:-}" ]; then
  info=$(curl -s -m 5 -u "admin:$PASS" "http://$BASE/api/info" || true)
  unset PASS
  case "$info" in
    *'"fw":"base"'*) grn "✓ login works — this is the base station" ;;
    *'"fw":"tracker"'*) die "That's a tracker, not the base station. Point this at the base." ;;
    *) die "Login failed or unexpected reply. Check the password." ;;
  esac
fi

# The tunnel needs the internet. On the base's own Wi-Fi it has to come from another interface.
if curl -s -o /dev/null -m 6 https://www.cloudflare.com/cdn-cgi/trace; then
  grn "✓ internet reachable"
else
  msg="No internet from this computer."
  case "$BASE" in 192.168.4.*) msg="$msg You're on the base's Wi-Fi, which has no internet —
  connect Ethernet or tether your phone (USB / Bluetooth / second Wi-Fi adapter) and retry." ;; esac
  [ "$MODE" = check ] && ylw "! $msg" || die "$msg"
fi

[ "$MODE" = check ] && { grn "Check passed. Run without --check to open the tunnel."; exit 0; }
need_cloudflared

# ---------- 4. tunnel ----------
show_url() {
  local url="$1"
  echo
  grn "══════════════════════════════════════════════════════════════"
  grn "  Base station on the web:  $url"
  if [ "$OPEN" = 1 ]; then ylw "  NO LOGIN — anyone with this URL has access"
  else grn "  Login: admin / <base Wi-Fi password>"; fi
  grn "══════════════════════════════════════════════════════════════"
  if command -v qrencode >/dev/null 2>&1; then qrencode -t ANSIUTF8 "$url"
  else echo "(brew install qrencode to get a QR code for the phone)"; fi
  echo "Leave this window open. Ctrl-C stops the public URL."
  echo
}

LOG=$(mktemp -t tracker-tunnel.XXXXXX)
trap 'kill ${CF_PID:-} 2>/dev/null; rm -f "$LOG"; echo; echo "Tunnel closed."' EXIT INT TERM

if [ "$MODE" = named ]; then
  cloudflared tunnel run --url "http://$BASE:80" "$NAMED" >"$LOG" 2>&1 & CF_PID=$!
  show_url "https://$NAMED_HOST"
  wait $CF_PID; exit $?
fi

# Quick tunnel; restart it if it drops (the URL will change; the new one is printed).
while true; do
  : >"$LOG"
  cloudflared tunnel --no-autoupdate --url "http://$BASE:80" >"$LOG" 2>&1 & CF_PID=$!
  url=""
  for _ in $(seq 1 60); do
    url=$(grep -o 'https://[a-z0-9-]*\.trycloudflare\.com' "$LOG" | head -1 || true)
    [ -n "$url" ] && break
    kill -0 $CF_PID 2>/dev/null || break
    sleep 0.5
  done
  if [ -z "$url" ]; then
    red "cloudflared didn't produce a URL. Its log:"; tail -20 "$LOG"
    grep -q 'status 403' "$LOG" && ylw "403: a network filter (corporate proxy, school/parental filter) is blocking trycloudflare.com."
    exit 1
  fi
  show_url "$url"
  wait $CF_PID || true
  ylw "Tunnel dropped — restarting in 5 s (the URL will change) …"; sleep 5
done

# ---------- Named tunnel (optional, stable URL) ----------
# Needs a free Cloudflare account and a domain on Cloudflare. One-time:
#   cloudflared tunnel login
#   cloudflared tunnel create rocket
#   cloudflared tunnel route dns rocket rocket.example.com
# Then: tools/remote-access.sh --named rocket rocket.example.com
# Consider adding Cloudflare Access (Zero Trust → Access → Applications) for an extra login layer.
