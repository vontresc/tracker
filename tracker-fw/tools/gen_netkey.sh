#!/bin/sh
# Generates per-install dev secrets once (secrets.ini is gitignored):
#   netkey_flag  : 128-bit LoRa HMAC network key
#   ap_pass_flag : default WPA2 password for the base/tracker WiFi APs (changeable at runtime, stored in NVS)
set -e
cd "$(dirname "$0")/.."
[ -f secrets.ini ] || printf '[secrets]\n' > secrets.ini
grep -q netkey_flag secrets.ini || { K=$(openssl rand -hex 16); printf 'netkey_flag = -DNETKEY_HEX=\\"%s\\"\n' "$K" >> secrets.ini; echo "generated network key"; }
grep -q ap_pass_flag secrets.ini || { P=$(openssl rand -base64 18 | tr -dc 'A-Za-z0-9' | cut -c1-12); printf 'ap_pass_flag = -DDEFAULT_AP_PASS=\\"%s\\"\n' "$P" >> secrets.ini; echo "generated AP password"; }
