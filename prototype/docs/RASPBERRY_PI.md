# Raspberry Pi 5 (Writer) — settings and logs

Everything below comes from the project's own install report and scripts. Run `../pi/collecter_logs_pi.sh` on the Pi to produce a fresh, dated report.

## 1. System (install report of 2026-11-27)

| Item | Value |
|---|---|
| Model | Raspberry Pi 5 Model B Rev 1.1 |
| OS | Raspbian GNU/Linux 13 (trixie), kernel 6.18.50+rpt-rpi-v8, aarch64 |
| Python | 3.13.5 |
| Host / user | `rastsyp2026` / `<user>` |
| Project folder | `~/lidar-tg30/` (app in `~/lidar-tg30/app`, Python venv in `~/lidar-tg30/venv`) |

## 2. LiDAR YDLIDAR TG30

| Item | Value |
|---|---|
| Model / firmware | TG30, firmware 2.1, hardware 1 |
| USB adapter | Silicon Labs CP2102 (`10c4:ea60`) |
| Device link | udev rule `/etc/udev/rules.d/99-ydlidar-tg30.rules` → `/dev/ydlidar` (group `dialout`) |
| SDK | YDLidar-SDK 1.2.20 (built from source, installed in the venv) |

`~/lidar-tg30/config.env`:

```
LIDAR_PORT=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
LIDAR_BAUD=512000
LIDAR_FREQ=10
LIDAR_SAMPLE_RATE=20
HTTP_PORT=8080
HTTP_BIND=0.0.0.0
LIDAR_FRONT_DEG=180
LIDAR_LEFT_SIGN=-1
```

`LIDAR_FRONT_DEG=180` and `LIDAR_LEFT_SIGN=-1` set where "front" and "left" are for the way the LiDAR is mounted on the robot. Other settings read from the environment, with their defaults: `ROBOT_LINK=1`, `ARDUINO_PORT=auto`, `ARDUINO_BAUD=115200`, `ROBOT_MIN_RANGE=0.06` m, `ROBOT_HALF_WIDTH=0.13` m. The Mega is found by scanning the USB ports (it appeared as a CH340 `usb-1a86_USB_Serial`), so it can be in any of the Pi's USB ports.

## 3. Services (systemd)

| Service | Role | Main settings |
|---|---|---|
| `lidar-tg30` | LiDAR reader + web page + link to the Writer Mega | `User=<user>`, `SupplementaryGroups=dialout`, `MemoryMax=350M`, `Restart=on-failure`, enabled at boot |
| `vision` | Camera + YOLOv8n detection (human, animal, fire/gas) | `ExecStart=python3 vision_service.py`, group `video`, `MemoryMax=450M`, `Restart=always` (5 s), starts after `lidar-tg30` |

Vision defaults (`vision_service.py`): model `models/yolov8n.onnx`, input 320 px, an event is sent after 3 frames in a row, 6 s cooldown per type, confidence 0.45 for humans and animals, **max 3 detections per second**, **2 CPU threads** (limits the Pi's heat), status on port 8081, events forwarded to the LiDAR server at `127.0.0.1:8080`, which sends `H,TYPE,conf` to the Mega.

Commands: `lidar-tg30 start|stop|restart|status|logs|enable|disable|url`; `sudo systemctl status vision`; `journalctl -u vision -n 60`.

## 4. Network

| Item | Value |
|---|---|
| Robot Wi-Fi | NetworkManager connection `robot-hotspot` (created by `robot_hotspot.sh`) |
| SSID / security | `LIDAR-ROBOT`, WPA2-PSK (CCMP) — the password is set when the script runs and is not stored in this repository |
| Band / channel | 2.4 GHz, channel 6 |
| Address | `10.42.0.1/24`, shared mode, starts automatically when the Pi finds no known network (priority −10) |
| Web page | `http://10.42.0.1:8080`; vision status on port 8081 |
| Access rule | the LiDAR server answers only clients on private (LAN) addresses |

## 5. Measured result (install report, 2026-11-27, 120 s test)

| Measure | Value |
|---|---|
| Scan rate | 10.16 scans/s (requested 10 Hz) |
| Read failures / reconnections | 0 / 0 |
| Points per scan | about 1970 |
| Process memory / free RAM | 18.4 MB / 682 MB |
| CPU temperature | 42–45 °C |
| Verdict of the installer | REUSSI (passed) |

The SDK log shows a few `Checksum error` lines when the sensor starts; the scan rate and failure count above were measured afterwards.

## 6. Log history worth knowing

- **2026-12-02, camera:** `vision.service` failed with "No cameras available" — no camera was detected on the CSI port at that time. The team replaced the ribbon and reports the camera working since. Verify with `rpicam-hello --list-cameras`.
- **2026-12-02, LiDAR:** "cannot bind to the specified serial port" messages appeared in the journal on that day. A weak 5 V supply is the suspected cause; check `vcgencmd get_throttled` (0x0 = no under-voltage since boot) and use a 5 V / 5 A USB-C supply.

## 7. Fresh report

On the Pi: `bash ~/collecter_logs_pi.sh` writes `~/lidar-tg30/rapport_final_pi.txt` (settings, power state, USB devices, services, last 60 journal lines, live stats). Copy it back with `scp <user>@10.42.0.1:~/lidar-tg30/rapport_final_pi.txt .`.
