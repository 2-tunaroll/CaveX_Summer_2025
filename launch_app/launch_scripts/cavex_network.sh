#!/bin/bash
# Bring the Jetson up as a hotspot AND a WiFi client at the same time.
#
# Same three steps that work by hand:
#   1. hotspot on the real interface (wlan0)
#   2. add a virtual managed interface (wlan1) on the same radio
#   3. connect wlan1 to the upstream WiFi
# (Doing it the other way round - client on wlan0, AP on a virtual iface -
#  fails with "Device or resource busy" on this driver.)
#
# Settings live in /etc/default/cavex-network, NOT in git:
#   HOTSPOT_SSID="cavex"
#   HOTSPOT_PASS="at-least-8-chars"
#   WIFI_CON="uni-wifi"     # saved NetworkManager profile for the upstream WiFi
#                           # (needed for uni/enterprise WiFi with a username)
#   -- or, for a plain password network --
#   WIFI_SSID="upstream network name"
#   WIFI_PASS="upstream password"
#   Leave all three unset to run the hotspot only.
set -euo pipefail

CONF=/etc/default/cavex-network
[ -f "$CONF" ] && source "$CONF"

AP_IF=wlan0
CLIENT_IF=wlan1
HOTSPOT_CON=cavex-hotspot
: "${HOTSPOT_SSID:?set HOTSPOT_SSID in $CONF}"
: "${HOTSPOT_PASS:?set HOTSPOT_PASS in $CONF}"

log() { echo "[cavex_network] $*"; }

# 1. Hotspot on wlan0 (takes wlan0 over even if it auto-connected as a client)
log "starting hotspot '$HOTSPOT_SSID' on $AP_IF"
nmcli device wifi hotspot ifname "$AP_IF" con-name "$HOTSPOT_CON" \
    ssid "$HOTSPOT_SSID" password "$HOTSPOT_PASS"

if [ -z "${WIFI_CON:-}" ] && [ -z "${WIFI_SSID:-}" ]; then
    log "no WIFI_CON or WIFI_SSID set, hotspot only"; exit 0
fi

# 2. Virtual client interface (gone after every reboot, so recreate it)
if ! ip link show "$CLIENT_IF" &>/dev/null; then
    log "creating $CLIENT_IF on $AP_IF"
    iw dev "$AP_IF" interface add "$CLIENT_IF" type managed
fi

# Wait for NetworkManager to pick up the new interface
for _ in $(seq 10); do
    nmcli -t -f DEVICE,STATE dev | grep -q "^$CLIENT_IF:disconnected" && break
    sleep 1
done

# 3. Connect to upstream WiFi (a scan can miss the network, so retry)
connect() {
    if [ -n "${WIFI_CON:-}" ]; then
        nmcli con up "$WIFI_CON" ifname "$CLIENT_IF"
    else
        nmcli dev wifi connect "$WIFI_SSID" password "$WIFI_PASS" ifname "$CLIENT_IF"
    fi
}
log "connecting $CLIENT_IF to '${WIFI_CON:-$WIFI_SSID}'"
for _ in 1 2 3; do
    connect && exit 0
    sleep 5
done
log "could not connect to '${WIFI_CON:-$WIFI_SSID}' (hotspot is still up)"
