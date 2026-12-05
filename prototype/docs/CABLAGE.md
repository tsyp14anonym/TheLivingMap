# Electrical design and wiring — The Living Map

Diagrams (open the SVG files in a browser, or import into any document):

| File | Content |
|---|---|
| `schemas/architecture_systeme.svg` | System architecture: robots, van (Outside Network Area), Command Post |
| `schemas/cablage_writer.svg` | Writer wiring: Mega 2560, L298N, encoders, ultrasonic, Seeeduino, Raspberry Pi 5 |
| `schemas/cablage_executor.svg` | Executor wiring: same base, plus the two-way serial link to its Seeeduino |
| `netlist_connexions.csv` | Every connection as a list (component, pin → component, pin). Use it to rebuild the circuit in Fritzing if you want a `.fzz` file. |

> These are schematic wiring diagrams drawn for this project, not Fritzing files. A Fritzing breadboard view must be built in Fritzing itself; the netlist above has every connection to do it.

## 1. Parts

| Qty | Part | Where |
|---|---|---|
| 2 | Arduino Mega 2560 | Writer, Executor |
| 2 | L298N dual H-bridge | Writer, Executor |
| 4 | Wheel encoder (quadrature A/B) | 2 per robot |
| 2 | HC-SR04 ultrasonic sensor | Writer and Executor, front |
| 3 | Seeeduino LoRaWAN (RHF76-052 radio) | Writer, Executor, PC (van) |
| 1 | Raspberry Pi 5 | Writer |
| 1 | YDLIDAR TG30 with its USB adapter (CP2102) | Writer |
| 1 | Raspberry Pi camera on the CSI ribbon | Writer |
| 1 | PC (Windows) | Van / Outside Network Area |
| — | DC gear motors (2 per robot), motor battery, LiPo for each Seeeduino | |

## 2. Robot wiring (Writer and Executor use the same pins)

### Motors, through the L298N

| Mega pin | L298N pin | Signal |
|---|---|---|
| D9 | ENA | left motor PWM |
| D22 | IN1 | left motor direction |
| D23 | IN2 | left motor direction |
| D24 | IN3 | right motor direction |
| D25 | IN4 | right motor direction |
| D10 | ENB | right motor PWM |

L298N OUT1/OUT2 → left motor, OUT3/OUT4 → right motor. Motor battery + → L298N 12V, battery − → L298N GND. **L298N GND, battery − and Mega GND must be joined (common ground).** If a motor turns the wrong way, swap its two wires or set `INVERT_LEFT` / `INVERT_RIGHT` in the code.

### Encoders and ultrasonic

| Mega pin | Part | Signal |
|---|---|---|
| D3 (interrupt) | left encoder A | |
| D4 | left encoder B | |
| D2 (interrupt) | right encoder A | |
| D5 | right encoder B | |
| D13 | HC-SR04 TRIG | |
| A5 | HC-SR04 ECHO | |
| 5V / GND | encoders and HC-SR04 VCC / GND | |

Check the encoders with `tests/encodeurs_ultrason`: turning a wheel forward must make its count go **up**.

### Mega ↔ Seeeduino (radio) serial link, 9600 baud

| Mega | Seeeduino LoRaWAN | Robots |
|---|---|---|
| TX1 (D18) | D11 (software RX) | Writer and Executor |
| RX1 (D19) | D10 (software TX) | Executor only |
| GND | GND | both |

The Seeeduino is powered by its LiPo (or USB). **Keep the antenna connected at all times.**

> **Voltage note.** The Mega's TX1 output is 5 V and the Seeeduino I/O is rated 3.3 V. This link worked in our tests. For a long-lived build, add a level shifter (or a diode/divider) on the Mega → Seeeduino line.

### Writer only: Raspberry Pi 5

| Link | How |
|---|---|
| Mega ↔ Pi | Mega USB-B → any USB port of the Pi, 115200 baud (the Pi finds it by scanning) |
| LiDAR TG30 → Pi | LiDAR → CP2102 USB adapter → any USB port; appears as `/dev/ydlidar` |
| Camera → Pi | CSI ribbon, camera 0 |
| Pi power | USB-C, 5 V / 5 A recommended (a weak supply is the main suspect when a USB device is not detected) |

## 3. Van (PC) and Command Post

| Link | How |
|---|---|
| PC Seeeduino → PC | USB, serial 115200 (a COM port, e.g. COM13) |
| Radio | same on all three Seeeduino: 869.525 MHz, SF7, 500 kHz bandwidth, 14 dBm |
| Command Post | browser on the PC's web page (port 8090). Prototype: second device on the PC's Wi-Fi. Real system: 4G/5G + VPN, with satellite as a fallback. |

## 4. Messages on the links

| Link | Message | Meaning |
|---|---|---|
| Pi → Writer Mega | `D,left,frontleft,front,right,wall_mm,wall_angle` (≈10 Hz) | LiDAR distances |
| Pi → Writer Mega | `G` / `X`, `M,l,r`, `V,pwm`, `H,TYPE,conf`, `K,..`, `Z` | start/stop, manual, speed, detection, calibration, zero |
| Writer → van (LoRa) | `$T,state,L,F,corr,speed,x,y,heading` | telemetry, every 1.5 s |
| Writer → van (LoRa) | `$B,id,TYPE,x,y,conf,t` | beacon: what, where (cm), when (s since departure) |
| Writer → van (LoRa) | `$P,id,seq,n,x1,y1,...` | trajectory from the encoders, 8 points per packet, sent twice |
| Van → Executor (LoRa) | `#C,id,CLEAR` / `WP,x1,y1,...` / `GO` / `GOTO,x,y` / `STOP` / `HOME` / `ZERO` / `PING` | briefing and commands |
| Executor → van (LoRa) | `#A,id` | acknowledgement |
| Executor → van (LoRa) | `#S,state,x,y,heading,n,tx,ty` | status |

## 5. Firmware and boards

| Board | File | Arduino IDE board |
|---|---|---|
| Writer Mega | `firmware/writer_lidar/writer_lidar.ino` | Arduino Mega or Mega 2560 |
| Executor Mega | `firmware/executor_mission/executor_mission.ino` | Arduino Mega or Mega 2560 |
| Writer Seeeduino | `firmware/seeeduino_WRITER/seeeduino_WRITER.ino` | Seeeduino LoRaWAN |
| Executor Seeeduino | `firmware/seeeduino_EXECUTOR/seeeduino_EXECUTOR.ino` | Seeeduino LoRaWAN |
| PC Seeeduino | `firmware/seeeduino_PC/seeeduino_PC.ino` | Seeeduino LoRaWAN |

## 6. Open items to confirm on the physical build

- Motor battery voltage and how each Mega is powered (USB or battery) — not specified in this document because it depends on your battery pack.
- The Mega TX1 → Seeeduino level (see the voltage note above).
