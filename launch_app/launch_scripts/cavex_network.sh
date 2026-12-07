#!/bin/bash
# Bring the Jetson up as a WiFi client AND a hotspot at the same time.
#
#   wlan0  real interface     -> upstream WiFi (whatever NetworkManager
#                                auto-connects, or WIFI_CON)
#   wlan1  virtual interface  -> cavex hotspot
#
# The client goes on wlan0 because NetworkManager auto-connects saved WiFi
# there anyway; putting the hotspot on wlan0 meant the two kept fighting.
# One radio = one channel, so the hotspot copies wlan0's channel.
#
# Settings live in /etc/default/cavex-network, NOT in git:
#   HOTSPOT_SSID="cavex"
#   HOTSPOT_PASS="at-least-8-chars"
#   WIFI_CON="<name or UUID>"   # optional: saved connection to use on wlan0
#                               # (see: nmcli -f NAME,UUID,TYPE con show)
set -euo pipefail

CONF=/etc/default/cavex-network
[ -f "$CONF" ] && source "$CONF"

CLIENT_IF=wlan0
AP_IF=wlan1
HOTSPOT_CON=cavex-hotspot
: "${HOTSPOT_SSID:?set HOTSPOT_SSID in $CONF}"
: "${HOTSPOT_PASS:?set HOTSPOT_PASS in $CONF}"

log() { echo "[cavex_network] $*"; }
wlan0_connected() { nmcli -t -f DEVICE,STATE dev | grep -q "^$CLIENT_IF:connected"; }

# Remove any old hotspot profile (earlier versions bound it to wlan0, which
# kicked the WiFi off). Recreated below on wlan1.
nmcli con delete "$HOTSPOT_CON" &>/dev/null || true

# 1. Client on wlan0: give NetworkManager's auto-connect a chance first
for _ in $(seq 15); do wlan0_connected && break; sleep 1; done
if ! wlan0_connected && [ -n "${WIFI_CON:-}" ]; then
    log "connecting $CLIENT_IF to '$WIFI_CON'"
    for _ in 1 2 3; do nmcli con up "$WIFI_CON" ifname "$CLIENT_IF" && break || sleep 5; done
fi
wlan0_connected && log "$CLIENT_IF connected" || log "$CLIENT_IF not connected, continuing with hotspot"

# 2. Virtual interface for the hotspot (gone after every reboot, so recreate)
if ! ip link show "$AP_IF" &>/dev/null; then
    log "creating $AP_IF on $CLIENT_IF"
    iw dev "$CLIENT_IF" interface add "$AP_IF" type managed
fi
for _ in $(seq 10); do
    nmcli -t -f DEVICE dev | grep -qx "$AP_IF" && break
    sleep 1
done

# 3. Match wlan0's channel
BAND=bg; CHANNEL=6
FREQ=$(iw dev "$CLIENT_IF" link 2>/dev/null | awk '/freq:/ {print int($2)}')
if [ -n "$FREQ" ]; then
    if   [ "$FREQ" -eq 2484 ]; then CHANNEL=14
    elif [ "$FREQ" -lt 3000 ]; then CHANNEL=$(( (FREQ - 2407) / 5 ))
    else BAND=a; CHANNEL=$(( (FREQ - 5000) / 5 ))
    fi
fi
log "hotspot using band=$BAND channel=$CHANNEL"

# 4. Hotspot on wlan1
log "starting hotspot '$HOTSPOT_SSID' on $AP_IF"
nmcli device wifi hotspot ifname "$AP_IF" con-name "$HOTSPOT_CON" \
    ssid "$HOTSPOT_SSID" password "$HOTSPOT_PASS" band "$BAND" channel "$CHANNEL"
