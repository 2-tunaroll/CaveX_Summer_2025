#!/bin/bash
# Hotspot on wlan0 + upstream WiFi on wlan1.
# wlan1 auto-connects to the saved WiFi (AU) once it exists.
# Hotspot password lives in /etc/default/cavex-network (not in git):
#   HOTSPOT_SSID="cavex"
#   HOTSPOT_PASS="at-least-8-chars"
set -e
source /etc/default/cavex-network

nmcli device wifi hotspot ifname wlan0 ssid "$HOTSPOT_SSID" password "$HOTSPOT_PASS"
ip link show wlan1 &>/dev/null || iw dev wlan0 interface add wlan1 type managed
