# The Living Map: spatial memory for emergency robots

IEEE TSYP14 · Fire / Hazardous Building · one floor, no GPS inside.

A **Writer** robot explores a burning building and remembers what it finds: people, fires, gas and other hazards, with *where* and *when*. Each find is a short 32-byte message that the beacons dropped along its path carry and relay, so the information survives the robot. An **Outside Network Area** (a van with a PC) is the only link between the inside and the outside: it collects the messages, converts the building's private coordinates to GPS and hands them to the **Command Post**, which ranks the events and briefs the **Executor** robots (ambulance, fire truck) with the route the Writer already walked.

| Folder | What it is |
|---|---|
| [`simulation/`](simulation/) | The full system in simulation: ROS 2 Jazzy + Gazebo Harmonic (or standalone Python, no ROS). One-floor building, results over 10 seeds, unit tests. |
| [`prototype/`](prototype/) | The hardware prototype: Writer and Executor robots (Arduino Mega, Seeeduino LoRaWAN radios; YDLIDAR TG30 + Raspberry Pi 5 + camera on the Writer), the PC page (Outside Network Area), the phone Command Post, wiring diagrams and the User Manual (PDF). |

> **Beacons in the prototype.** In the full solution a beacon is a physical LoRa node dropped by the Writer. The prototype has no droppable nodes: the Writer sends the same message (`$B,…`) over LoRa straight to the PC page.

Start with the [User Manual](prototype/docs/The_Living_Map_User_Manual.pdf) for the prototype, or with [`simulation/README.md`](simulation/README.md) to run the simulation.
