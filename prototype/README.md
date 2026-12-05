# Prototype: Writer, Executor, Outside Network Area and Command Post

Two robots and an outside station for a building on fire:
the **Writer** follows the left wall (YDLIDAR TG30 on a Raspberry Pi 5), recognises people, fires and animals with a camera, and reports each find by LoRa;
the **Executor** receives the route from the Command Post and drives to the victim.

Start with the **User Manual**: [`docs/The_Living_Map_User_Manual.pdf`](docs/The_Living_Map_User_Manual.pdf).

## Folders

| Folder | What it is |
|---|---|
| `LANCER_POSTE.bat` + `outside_network_area/` | **Outside Network Area (PC) + Command Post (phone)**. `serveur_poste.py` serves the PC page (`outside_network.html`: LoRa through Web Serial, GPS translation) and the phone Command Post (`command_post.html`: orders protected by a PIN). Python 3, nothing to install. |
| `poste_de_commande/` | Command post dashboard (`poste_de_commande.html`, Chrome or Edge, Web Serial): connect the PC Seeeduino, live map, beacons, Executor orders. Also a variant served by `poste_commande.py` (`lancer_poste.bat`; `lancer_demo.bat` runs it with simulated robots, no hardware). |
| `poste_executor/` | `poste_executor_2.html`: Executor test page (manual moves, go-to-point, path drawing) over LoRa. |
| `firmware/writer_lidar/` | Writer Mega: left-wall following from the LiDAR data sent by the Pi, encoder odometry, heading snap, trajectory memory (simplified to at most 24 points), LoRa telemetry `$T`, beacons `$B` and trajectory packets `$P`. |
| `firmware/executor_mission/` | Executor Mega: waypoint missions with encoder odometry, LoRa orders `#C`, acknowledgements `#A`, status `#S`, live FOLLOW of the Writer. |
| `firmware/seeeduino_WRITER/`, `seeeduino_EXECUTOR/`, `seeeduino_PC/` | LoRa bridge for each board (same radio settings on all three). The Writer and Executor boards use `BRIDGE_MODE 1` (link to the Mega); the PC board uses `BRIDGE_MODE 0` (USB). |
| `pi/` | Raspberry Pi 5 side of the Writer: LiDAR service and web viewer (`app/lidar_server.py`, `app/viewer.html`), camera detection (`app/vision_service.py`), install scripts, Wi-Fi hotspot `LIDAR-ROBOT`. |
| `docs/` | User Manual (PDF), `CABLAGE.md` (parts and wiring), `schemas/` (architecture and wiring SVG), `netlist_connexions.csv`, `RASPBERRY_PI.md`. |
| `tests/encodeurs_ultrason/` | Bench sketch to check the encoders and the ultrasonic sensor before the first run. |

## Quick start

1. **Flash the boards** with the Arduino IDE (Mega 2560 for the robots, Seeeduino LoRaWAN for the radios): Writer Mega ← `firmware/writer_lidar`, Executor Mega ← `firmware/executor_mission`, then each Seeeduino with its own sketch. Keep the antenna screwed on before any transmission. Wiring: [`docs/CABLAGE.md`](docs/CABLAGE.md).
2. **Writer Raspberry Pi** (details and measured settings: [`docs/RASPBERRY_PI.md`](docs/RASPBERRY_PI.md)). On the Pi, in a copy of this folder:
   ```bash
   cd prototype/pi
   cp app/lidar_server.py app/viewer.html .   # the installer looks for its four files in one folder
   bash install_lidar.sh                      # LiDAR service in ~/lidar-tg30 (no sudo; asks for the sudo password once)
   bash robot_hotspot.sh                      # the robot's own Wi-Fi "LIDAR-ROBOT" (you choose its password)
   cp app/lidar_server.py app/viewer.html app/vision_service.py ~/   # camera detection: files go in ~ first
   bash app/install_vision.sh                 # installs the "vision" service next to the LiDAR one
   ```
   The viewer is then at `http://10.42.0.1:8080` when you are connected to `LIDAR-ROBOT`.
3. **PC (Outside Network Area)**: plug the PC Seeeduino in by USB, double-click `LANCER_POSTE.bat`, and open `http://localhost:8090/` in Chrome or Edge (Web Serial is needed for the radio). The phone Command Post is `http://<PC address>:8090/cp` on the same network; orders ask for the PIN shown on the PC page.

## Radio

Seeeduino LoRaWAN (RHF76) in TEST mode, point to point: 869.525 MHz, SF7, 500 kHz, power 14. Identical on all boards.

## Protocol (one text line per LoRa packet)

- Writer → PC: `$T,state,L,F,corr,v,x,y,cap` (telemetry) · `$B,id,TYPE,x,y,conf,t` (a find: *what*, *where*, *when* = seconds since departure) · `$P,id,seq,nseq,x,y,…` (the route walked to the find, 8 points per packet, each packet sent twice) · `$E,text`
- PC → Executor: `#C,id,GOTO,x,y` · `CLEAR` · `WP,x1,y1,…` · `GO` · `HOME` · `STOP` · `ZERO` · `FOLLOW`
- Executor → PC: `#A,id` (acknowledgement; the PC repeats an order until it receives it) · `#S,state,x,y,cap,n,tx,ty`

Coordinates are in cm: origin = the entrance, x = forward at start, y = left.

## Troubleshooting

| Symptom | Check |
|---|---|
| Radio indicator stays red on the PC page | Close the Arduino Serial Monitor (it holds the port) and use Chrome or Edge. With `poste_de_commande/lancer_poste.bat`, read the COM ports listed in the terminal and run `lancer_poste.bat COM7` with the right one (the first run installs `pyserial`, so it needs internet once). |
| Phone cannot open the Command Post page | Phone and PC on the same Wi-Fi; allow Python through the Windows firewall (private and public networks). |
| `LORA ABSENT` on a Seeeduino | The radio module does not answer: connect the 3.7 V LiPo battery and check the antenna (screw it on before any transmission). |
| Writer stays in `NO_LIDAR` | No data from the Raspberry Pi for more than 400 ms: check the Pi service (`lidar-tg30 status`) and the USB cable. |
| Executor reports `BLOQUE` | Obstacle in front (it restarts by itself when the way is clear), or a waypoint not reached within 45 s. |

## Notes

- **Beacons.** In this prototype a beacon is the `$B` LoRa message; no physical node is dropped (see the root README).
- **Vision model.** `pi/app/vision_service.py` runs a YOLOv8n ONNX model (people and animals) plus a colour/flicker fire detector. The model file is not stored in this repository: put `yolov8n.onnx` in `~` next to the other files before `install_vision.sh`, which moves it to `~/lidar-tg30/app/models/`.
- **Reports from the Pi.** `pi/collecter_logs_pi.sh` writes a dated status report on the Pi (settings, services, USB devices, last log lines). No password or Wi-Fi key is printed.
