#!/bin/bash
# Run ON THE PI (ssh <user>@10.42.0.1) to produce a fresh, dated report of the settings and logs.
# Output: ~/lidar-tg30/rapport_final_pi.txt   (copy it back with:  scp <user>@10.42.0.1:~/lidar-tg30/rapport_final_pi.txt .)
# Read-only: changes nothing. No password or Wi-Fi key is printed.
OUT=~/lidar-tg30/rapport_final_pi.txt
mkdir -p ~/lidar-tg30
{
echo "=== Report $(date '+%F %T %Z') ==="
echo "--- hardware / OS";   tr -d '\0' </proc/device-tree/model; echo; grep PRETTY_NAME /etc/os-release; uname -srm; python3 --version
echo "--- power & temperature (get_throttled = 0x0 means no under-voltage seen since boot)"
vcgencmd get_throttled 2>&1; vcgencmd measure_temp 2>&1
echo "--- memory / disk";    free -m | head -2; df -h / | tail -1
echo "--- USB";              lsusb
echo "--- serial links";     ls -l /dev/ydlidar /dev/serial/by-id/ 2>&1
echo "--- camera";           rpicam-hello --list-cameras 2>&1 | head -8
echo "--- LiDAR config (config.env)"; cat ~/lidar-tg30/config.env 2>&1
echo "--- services";         systemctl is-active lidar-tg30 vision; systemctl is-enabled lidar-tg30 vision 2>&1
systemctl show lidar-tg30 vision -p Id -p MemoryMax -p Restart -p User 2>&1
echo "--- network";          hostname -I; nmcli -f NAME,TYPE,DEVICE con show --active 2>&1
nmcli -g 802-11-wireless.ssid,802-11-wireless.mode,802-11-wireless.band,802-11-wireless.channel,ipv4.method,ipv4.addresses con show robot-hotspot 2>&1
echo "--- LiDAR / robot stats (http://127.0.0.1:8080/api/stats)"; curl -s --max-time 4 http://127.0.0.1:8080/api/stats | python3 -m json.tool 2>&1 | head -50
echo "--- vision status (http://127.0.0.1:8081/status)";          curl -s --max-time 4 http://127.0.0.1:8081/status | head -c 600; echo
echo "--- recent events";    curl -s --max-time 4 http://127.0.0.1:8080/api/events | head -c 800; echo
echo "--- journal lidar-tg30 (last 60 lines)"; journalctl -u lidar-tg30 -n 60 --no-pager 2>&1
echo "--- journal vision (last 60 lines)";     journalctl -u vision -n 60 --no-pager 2>&1
echo "--- kernel USB / power messages";        dmesg | grep -iE "usb|cp210|under-voltage|ch341|ttyUSB|ttyACM" | tail -25
} > "$OUT" 2>&1
echo "Report written: $OUT"
