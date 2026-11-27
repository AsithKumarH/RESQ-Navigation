# Firefighter Indoor Navigation & Rescue Assistance System

A wearable ESP32 node that helps a person find their way **back out of a building when there is no GPS and no visibility**. It tracks the wearer's path with an inertial sensor (dead reckoning), lets them drop checkpoints, and then guides them back to the entrance turn by turn over a Bluetooth serial link, warning of obstacles and nearby walls with a buzzer.

> **Engineering Clinics project, VIT-AP University (2026–27).** Guided by Prof. Kadiyam Rajsekhar.
> This is a student prototype. It has **not** been tested in smoke or heat and is **not** certified or rated for real firefighting. See [Safety and limitations](#safety-and-limitations).

![System architecture](docs/images/fig1_architecture.png)

## How it works (in short)

1. **Record.** Press the LEFT button at the entrance (this becomes the ORIGIN), then walk. The firmware reads an MPU6050 IMU at 100 Hz, integrates the gyro into a heading and counts steps to get distance. Press LEFT to place a checkpoint; turns are remembered automatically as hidden turn points.
2. **Evacuate.** Press the RIGHT button. The firmware builds a graph of the legs you actually walked, runs **Dijkstra's algorithm** to find the shortest known way back, and prints guidance ("TURN RIGHT 90 deg", distance left on the leg, distance to the exit) to your phone every 1.5 s.
3. **Stay safe on the way.** Three HC-SR04 sonars watch the front (obstacle beeper) and both sides (wall-too-close warning, and corridor-opening detection to correct distance errors at corners).

More detail: [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md).

## Features

- Infrastructure-free position tracking: no GPS, no beacons, no anchors
- Grid-locked heading (0/90/180/270 deg) for rectangular corridors, with gyro drift cancelled after each turn
- Step-counting distance with time-based fallback, plus gyro and walk calibration saved to flash
- Checkpoints with a 1 m zone and automatic hidden turn points
- Shortest-path evacuation over the recorded route graph (Dijkstra)
- Leg-following guidance with cross-track correction, jitter filtering and steady instructions
- Smart obstacle filter that only warns when the obstacle is in the way of the route
- Three sonars (front, left, right) with median filtering and buzzer-aware ping timing
- Text-only Bluetooth interface: works with any serial terminal app (Serial Bluetooth Terminal used in testing)
- Soft power button (deep sleep; single click on, double click off)

## Repository layout

```
.
├── README.md
├── LICENSE
├── firmware/
│   └── firefighter_nav/
│       └── firefighter_nav.ino     ESP32 firmware (Arduino sketch)
└── docs/
    ├── Project_Report.pdf          Full project report (Oct 2026)
    ├── PROJECT_REPORT_SUMMARY.md   Report summary, simulation results, references
    ├── HARDWARE.md                 Parts list, pin map, wiring notes
    ├── USAGE.md                    Buttons, commands, calibration, buzzer codes
    ├── HOW_IT_WORKS.md             Algorithms behind the firmware
    ├── TESTING.md                  Manual test checklist
    ├── sample_serial_output.txt    Example recording + evacuation run
    └── images/                     Figures from the report
```

## Quick start

**Hardware:** ESP32 DevKit (classic ESP32, needed for Bluetooth Classic), MPU6050/MPU6500 IMU, 3x HC-SR04 sonar, buzzer, 3 push buttons. Full wiring in [docs/HARDWARE.md](docs/HARDWARE.md).

**Build and flash:**

1. Install the Arduino IDE 2.x and the **ESP32 board package by Espressif** (Boards Manager).
2. Open `firmware/firefighter_nav/firefighter_nav.ino` (the sketch folder name must match the file name, which it does).
3. Select board **ESP32 Dev Module** and your COM port, then upload.
4. All libraries used (`Wire`, `BluetoothSerial`, `Preferences`) ship with the ESP32 core, so nothing else needs installing.
5. Open the Serial Monitor at **115200 baud**.

**Use it:**

1. Press the POWER button once to switch on (`START_IN_STANDBY` is `true` by default; set it to `false` while developing).
2. On your phone, pair with the Bluetooth device **`Firefighter_Nav`** and open a serial terminal app.
3. Calibrate once (`k` for the gyro, `w` for walking), see [docs/USAGE.md](docs/USAGE.md).
4. LEFT = start recording / save checkpoint. RIGHT = start / cancel evacuation.

An example run is in [docs/sample_serial_output.txt](docs/sample_serial_output.txt).

![Serial Monitor output](docs/images/fig4_serial_output.png)

## About the report and the UWB design

The project report ([docs/Project_Report.pdf](docs/Project_Report.pdf)) also describes a larger **UWB + thermal** design: trilateration against fixed UWB anchors, alerts for high temperature, no motion and danger zones, and temperature-weighted exit routing. Those parts were evaluated **in software simulation only** (see [docs/PROJECT_REPORT_SUMMARY.md](docs/PROJECT_REPORT_SUMMARY.md)).

The firmware in this repository implements the **hardware prototype that was actually built**: IMU dead reckoning, sonars, buzzer and buttons. It does **not** include UWB ranging or thermal sensing.

The report's Listing 9.1 reproduces an earlier revision of the sketch (`firefighter_nav4.ino`, 1,747 lines). This repository contains the current, extended sketch (about 2,740 lines).

## Safety and limitations

- Dead reckoning **drifts**. The firmware corrects it with grid-locked headings, checkpoint snapping and side-sonar corner detection, but accuracy still depends on calibration and on the building being laid out at right angles (`GRID_MODE`).
- Distance comes from step counting, so it assumes a normal walking gait that has been calibrated for the wearer.
- The recorded route is **cleared when the device is switched off**.
- Capacity limits: 30 checkpoints plus hidden turn points (`MAX_CHECKPOINTS`) and a 300-point trail buffer (`MAX_TRAIL`); when the trail is full the firmware keeps every second point.
- Sonars can give false echoes; the firmware filters them but cannot remove them completely.
- Not tested in real smoke, heat or water. Real firefighting equipment must meet standards such as NFPA 1982 (PASS devices). **Do not rely on this prototype to protect anyone's safety.**

## Team

| Name |
|---|
| Shiwansh Pandey |
| Ankita Ayonika |
| Sauhard Gupta |
| Asith Kumar Harapanahalli |
| Arpita Yadav |
| Unnati Shukla |

Supervisor: Prof. Kadiyam Rajsekhar, VIT-AP University.

## License

Released under the MIT License, see [LICENSE](LICENSE).
