#!/bin/bash
# Cree le Wi-Fi du robot "LIDAR-ROBOT" sur le Pi (NetworkManager).
# - Pres du routeur, le Pi garde son reseau habituel (priorite plus haute).
# - Loin du routeur (dans le robot), le Pi lance son propre Wi-Fi :
#   connecte le PC ou le telephone a LIDAR-ROBOT puis ouvre http://10.42.0.1:8080
# Pour supprimer : sudo nmcli con delete robot-hotspot
set -u
SSID="LIDAR-ROBOT"
echo
echo "=== Wi-Fi du robot ($SSID) ==="
if nmcli -t -f NAME con show | grep -qx robot-hotspot; then
  read -r -p "Le Wi-Fi du robot existe deja. Changer son mot de passe ? (o/N) " A
  [ "${A:-n}" = "o" ] || { echo "Wi-Fi du robot inchange."; exit 0; }
fi
while :; do
  read -r -s -p "Choisis le mot de passe du Wi-Fi du robot (8 caracteres minimum) : " PW; echo
  [ ${#PW} -ge 8 ] || { echo "Trop court."; continue; }
  read -r -s -p "Retape-le : " PW2; echo
  [ "$PW" = "$PW2" ] && break
  echo "Les deux ne correspondent pas."
done
sudo rfkill unblock wifi 2>/dev/null
sudo nmcli con delete robot-hotspot >/dev/null 2>&1
if sudo nmcli con add type wifi ifname wlan0 con-name robot-hotspot ssid "$SSID" \
     802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
     ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled \
     wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
     wifi-sec.psk "$PW" connection.autoconnect yes connection.autoconnect-priority -10 >/dev/null; then
  echo "Wi-Fi du robot cree : $SSID (adresse du Pi : 10.42.0.1)"
  echo "Il s'allumera tout seul quand le Pi ne trouve pas ton reseau habituel."
else
  echo "ERREUR : creation du Wi-Fi du robot impossible."
fi
unset PW PW2
