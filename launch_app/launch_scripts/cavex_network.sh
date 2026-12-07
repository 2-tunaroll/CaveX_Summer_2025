#!/bin/bash
# Bring the Jetson up as a WiFi client AND a hotspot at the same time.
#
# One radio can do both by adding a virtual AP interface (ap0) on top of
# wlan0. The catch: both must sit on the SAME channel, so the hotspot is
# started on whatever channel the client connection landed on.
#
# Settings (SSIDs/passwords) live in /etc/default/cavex-network, NOT in git:
#   WIFI_CON="name of saved NetworkManager wifi connection"   # nmcli con show
#   HOTSPOT_SSID="CaveX"
#   HOTSPOT_PASS="at-least-8-chars"
#   WIFI_IF="wlan0"        # optional, default wlan0
#   AP_IF="ap0"            # optional, default ap0
set -euo pipefail

CONF=/etc/default/cavex-network
[ -f "$CONF" ] && source "$CONF"

WIFI_IF=${WIFI_IF:-wlan0}
AP_IF=${AP_IF:-ap0}
HOTSPOT_CON=cavex-hotspot
: "${HOTSPOT_SSID:?set HOTSPOT_SSID in $CONF}"
: "${HOTSPOT_PASS:?set HOTSPOT_PASS in $CONF}"

log() { echo "[cavex_network] $*"; }

# 1. Connect as a client (optional: hotspot still comes up if this fails)
if [ -n "${WIFI_CON:-}" ]; then
    log "connecting $WIFI_IF to '$WIFI_CON'"
    for _ in 1 2 3; do
        nmcli con up "$WIFI_CON" ifname "$WIFI_IF" && break || sleep 5
    done
fi

# 2. Create the virtual AP interface if it isn't there yet
if ! ip link show "$AP_IF" &>/dev/null; then
    log "creating $AP_IF on $WIFI_IF"
    iw dev "$WIFI_IF" interface add "$AP_IF" type __ap
fi
nmcli dev set "$AP_IF" managed yes

# 3. Match the client's channel (single radio can't be on two channels)
BAND=bg; CHANNEL=6
FREQ=$(iw dev "$WIFI_IF" link 2>/dev/null | awk '/freq:/ {print int($2)}')
if [ -n "$FREQ" ]; then
    if   [ "$FREQ" -eq 2484 ]; then CHANNEL=14
    elif [ "$FREQ" -lt 3000 ]; then CHANNEL=$(( (FREQ - 2407) / 5 ))
    else BAND=a; CHANNEL=$(( (FREQ - 5000) / 5 ))
    fi
    log "client on ${FREQ}MHz, hotspot using band=$BAND channel=$CHANNEL"
else
    log "client not connected, hotspot using default channel $CHANNEL"
fi

# 4. Create/update the hotspot profile and start it
if ! nmcli -t -f NAME con show | grep -qx "$HOTSPOT_CON"; then
    log "creating hotspot profile '$HOTSPOT_CON'"
    nmcli con add type wifi ifname "$AP_IF" con-name "$HOTSPOT_CON" \
        autoconnect no ssid "$HOTSPOT_SSID" \
        802-11-wireless.mode ap ipv4.method shared \
        wifi-sec.key-mgmt wpa-psk
fi
nmcli con modify "$HOTSPOT_CON" \
    802-11-wireless.ssid "$HOTSPOT_SSID" \
    wifi-sec.psk "$HOTSPOT_PASS" \
    802-11-wireless.band "$BAND" 802-11-wireless.channel "$CHANNEL"

log "starting hotspot '$HOTSPOT_SSID' on $AP_IF"
nmcli con up "$HOTSPOT_CON"
