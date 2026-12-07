#!/bin/bash
# Bring the Jetson up as a hotspot AND a WiFi client at the same time.
#
#   wlan0  real interface     -> cavex hotspot
#   wlan1  virtual interface  -> upstream WiFi (WIFI_CON)
#
# This chip only allows the virtual interface while wlan0 is in AP mode, so
# the hotspot must be on wlan0. The upstream WiFi profile is locked to wlan1,
# otherwise NetworkManager auto-connects it on wlan0 and kicks the hotspot off.
#
# Settings live in /etc/default/cavex-network, NOT in git:
#   HOTSPOT_SSID="cavex"
#   HOTSPOT_PASS="at-least-8-chars"
#   WIFI_CON="<name or UUID>"   # saved upstream WiFi connection, optional
#                               # (see: nmcli -f NAME,UUID,TYPE con show)
set -euo pipefail

CONF=/etc/default/cavex-network
[ -f "$CONF" ] && source "$CONF"

AP_IF=wlan0
CLIENT_IF=wlan1
HOTSPOT_CON=cavex-hotspot
: "${HOTSPOT_SSID:?set HOTSPOT_SSID in $CONF}"
: "${HOTSPOT_PASS:?set HOTSPOT_PASS in $CONF}"

log() { echo "[cavex_network] $*"; }

# 0. Lock the upstream profile to wlan1 (and drop any MAC lock to wlan0)
if [ -n "${WIFI_CON:-}" ]; then
    log "locking '$WIFI_CON' to $CLIENT_IF"
    nmcli con modify "$WIFI_CON" \
        connection.interface-name "$CLIENT_IF" 802-11-wireless.mac-address ""
fi

# 1. Hotspot on wlan0 (fresh profile each boot)
nmcli con delete "$HOTSPOT_CON" &>/dev/null || true
log "starting hotspot '$HOTSPOT_SSID' on $AP_IF"
nmcli device wifi hotspot ifname "$AP_IF" con-name "$HOTSPOT_CON" \
    ssid "$HOTSPOT_SSID" password "$HOTSPOT_PASS"

[ -z "${WIFI_CON:-}" ] && { log "no WIFI_CON set, hotspot only"; exit 0; }

# 2. Virtual client interface (gone after every reboot, so recreate it)
if ! ip link show "$CLIENT_IF" &>/dev/null; then
    log "creating $CLIENT_IF on $AP_IF"
    iw dev "$AP_IF" interface add "$CLIENT_IF" type managed
fi
for _ in $(seq 10); do
    nmcli -t -f DEVICE,STATE dev | grep -qE "^$CLIENT_IF:(disconnected|connecting|connected)" && break
    sleep 1
done

# 3. Upstream WiFi on wlan1 (NetworkManager may already have auto-connected it)
log "connecting $CLIENT_IF to '$WIFI_CON'"
for _ in 1 2 3; do
    nmcli -t -f DEVICE,STATE dev | grep -q "^$CLIENT_IF:connected" && exit 0
    nmcli con up "$WIFI_CON" ifname "$CLIENT_IF" && exit 0
    sleep 5
done
log "could not connect '$WIFI_CON' (hotspot is still up)"
