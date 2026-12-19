# Autonomous Parking AGV System

![ESP32](https://img.shields.io/badge/MCU-ESP32--WROOM--32E-E7352C?style=flat-square)
![PlatformIO](https://img.shields.io/badge/Firmware-PlatformIO%20%28C%2B%2B%29-F37B21?style=flat-square)
![Java](https://img.shields.io/badge/Supervisory%20System-Java%20%28Maven%29-007396?style=flat-square)
![Altium Designer](https://img.shields.io/badge/PCB-Altium%20Designer-A5915F?style=flat-square)
![Course](https://img.shields.io/badge/LiU-TNK132%20%2F%20TNE107-00B9E7?style=flat-square)

Bachelor thesis prototype for autonomous model-car parking developed for **Autopark AB** at Linköping University (Campus Norrköping, VT26)[cite: 51, 53, 54, 58]. The system pairs an **AGV** (Automated Guided Vehicle) with a **Supervisory System (ÖS)** over wireless Bluetooth Classic to retrieve, transport, and park model vehicles in a scaled $540 \times 360\text{ cm}$ garage[cite: 58, 62, 93, 116].

<p align="center">
  <img src="docs/images/agv-prototype.jpg" alt="AGV Prototype" width="520"/>
</p>

---

## System Architecture

The project is split across two cooperating subsystems developed by **Team ED** (AGV hardware & firmware) and **Team KTS** (supervisory planning, UI & Bluetooth coordination)[cite: 58, 62, 64, 93]:

- **Subsystem 1 — AGV (`AGV/`)**
  - Dual **ESP32-WROOM-32E** microcontrollers (`MCU1` for motion/lifting/sonar control, `MCU2` for sensor fusion & communication)[cite: 51, 60, 72].
  - **Power Stage (`AGV/DCDC/`):** 3S LiPo (11.1 V nominal, 5300 mAh) regulated via dual synchronous `LM25116` buck converters (5 V and 3.3 V)[cite: 51, 65].
  - **Drivetrain (`AGV/Hbrygga/`):** Four DC motors with Mecanum wheels driven by `TLE7181EM` gate drivers and `IRF3205` MOSFET H-bridges[cite: 51, 68, 103].
  - **Localization & Safety:** UWB RTLS (`DWM1001-DEV` anchors & tag), `MPU6050` IMU, Luenberger observer fusion (with an experimental Kalman filter in `lib/Kalmanfilter/`), and a scanning `HC-SR04` ultrasonic sensor[cite: 51, 69, 71, 72].
  - **Motherboard (`AGV/Moderkort/`):** Custom Altium PCB integrating both ESP32s, sensors, status LEDs, and headers[cite: 51, 72].
- **Subsystem 2 — Supervisory System / ÖS (`ÖS/`)**
  - Java/Maven desktop application (`AGVparking`) with a Swing/AWT GUI (`ControlUI`, `MapPanel`) and `FlatLaf` dark theme[cite: 51, 73, 145, 256].
  - Dynamic-weight **Dijkstra** path planning (`OptPlan`, `DijkstraAlgorithm`, `RouteOptimizer`) with a main-lane bias, obstacle matrix, and kinematic trailer/arc transformations (`KinematicsTransformer`)[cite: 51, 62, 63, 73, 74].
  - Multi-threaded **Bluetooth Classic** transceiver (`BlueCove`) using framed `$`-prefixed packets, sequence numbers, and XOR checksums (`Comm::csum` / `beraknaChecksumma`), plus 500–600 ms heartbeat/watchdog timeouts[cite: 51, 62, 73, 76, 137, 138, 146].

<p align="center">
  <img src="docs/images/agv-system-diagram.png" alt="AGV System Diagram" width="46%"/>
  &nbsp;&nbsp;
  <img src="docs/images/supervisory-system-diagram.png" alt="Supervisory System Diagram" width="46%"/>
</p>

---

## Repository Structure

```text
bsc-thesis-agv-autonomous-parking/
├── AGV/
│   ├── AGV CODE/           # PlatformIO C++ firmware (MCU1, MCU2, AGVCore, Kalmanfilter, OTA)
│   ├── DCDC/               # Altium schematic & PCB for 5 V / 3.3 V buck converters
│   ├── Hbrygga/            # Altium H-bridge & TLE7181 breakout PCBs
│   └── Moderkort/          # Altium AGV motherboard project & libraries
├── ÖS/
│   ├── GUI/AGVparking/     # Maven Java supervisory app, path planner & GUI
│   ├── Bluetooth/          # Java Bluetooth test/mirror utilities
│   └── loc.txt / loc_ny.txt  # Garage & parking-spot coordinate definitions
├── docs/images/            # Prototype photo and system diagrams
└── Kandidat_Slutrapport.pdf
```[cite: 51, 52]

---

## Results & Status

- **Subsystem Demos:** The AGV demonstrated parking across vertical and horizontal slots in standalone demo mode, and ÖS planned routes for five model cars in simulation[cite: 79].
- **Integration & Known Gaps:** End-to-end Bluetooth telemetry and command exchange worked, but localization drift caused repeated re-planning during full runs, the lifting mechanism was not integrated into the final cycle, and the `LM25116` DC/DC board was not brought into full operation due to routing/switching-node issues[cite: 79, 85, 86].
- **Budget:** Total BOM cost for AGV electronics landed at **1,491.96 SEK** (within the 1,800 SEK budget)[cite: 82].

---

## Authors (Group 2, VT26)

- **Maximilian Hallqvist** (`maxha165` / [@MaximilianHq](https://github.com/MaximilianHq)) — Communications Lead (KOM)[cite: 54]
- **André Olsson** — Data Communications Lead (DA)[cite: 54]
- **Daniel Santana Wettermark** — Project Manager ED & Power Management Lead (PL-ED)[cite: 54]
- **Esaias Ernfridsson** — Drivetrain Lead (FA)[cite: 54]
- **Fredrik Bergström** — System Lead Subsystem 2 (SA)[cite: 54]
- **Hanna Boiardt** — Project Manager KTS (PL-KTS)[cite: 54]
- **Maria Wallbom** — Sensor Lead (SEA)[cite: 54]

*Linköping University (ITN) — Bachelor Thesis `TNK132` / `TNE107`*[cite: 54]