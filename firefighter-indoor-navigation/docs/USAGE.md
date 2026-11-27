# Usage

## Interfaces

- **USB Serial Monitor** at 115200 baud
- **Bluetooth Classic serial**, device name `Firefighter_Nav` (the phone only needs a serial terminal app; the project used *Serial Bluetooth Terminal* on Android)

Every message goes to both. Send single-character commands from either one (see below). In the terminal app you can map commands to macro buttons M1..M6.

## Buttons

| Button | Before recording | While recording | During evacuation |
|---|---|---|---|
| **LEFT** (GPIO 4) | Start recording (this spot = ORIGIN) | Save a checkpoint | "I'm at the checkpoint" (confirm and move to the next leg) |
| **RIGHT** (GPIO 17) | Start evacuation | Start evacuation | Cancel; press again to resume |
| **POWER** (GPIO 32) | 1 click = on | 2 quick clicks = off | 2 quick clicks = off |

Switching off clears the recorded route.

## Typical run

1. Power on and wait for `=== SYSTEM ON - READY ===` (the gyro is calibrated at boot, so keep the device still).
2. Stand at the entrance and press LEFT. `=== RECORDING STARTED ===` is printed and the buzzer beeps once.
3. Walk into the building. Press LEFT at important places (doorways, junctions) to place checkpoints. Turns are detected automatically and stored as hidden turn points.
4. To come back out, press RIGHT. The firmware prints the evacuation plan, then guidance every 1.5 s (and straight away when the instruction changes).
5. Follow the instructions. Each checkpoint has a 1 m zone, and stepping into it clears it and moves guidance to the next one. At a corner or checkpoint you can press LEFT (or send `n`) to confirm and snap the position.
6. `*** ORIGIN REACHED - YOU ARE OUT ***` ends the run with the time taken and the drift corrected.

## Commands (Bluetooth terminal or Serial Monitor)

| Key | Action |
|---|---|
| `m` | Print the route map |
| `p` | Print the evacuation plan |
| `s` | Print status now |
| `g` | Print the route graph (shortest-path links) |
| `o` | Print the three sonar readings |
| `n` | Confirm checkpoint (evacuation only) |
| `k` | Gyro calibration (send once to start, once to finish) |
| `w` | Walk/step calibration (also driven by the LEFT button) |
| `r` | Reset calibration to defaults |
| `c` | Re-zero the gyro (hold still; not while recording or evacuating) |
| `d` | Cycle distance mode: STEPS, TIME, IMU |
| `v` | Toggle verbose raw motion values |
| `h` | Help |

## Calibration

Both calibrations are saved in flash and survive power-off.

**Gyro (`k`):** line the device up with a table edge or tile line, rotate it exactly one full turn (360 deg), line it up again, then send `k`. The firmware rescales the gyro (accepted range 200 to 600 deg measured, scale clamped to 0.5 to 2.0).

**Walk (`w`):** stand on a tile line, press LEFT (or send `w`) to start, walk exactly `CAL_TILES` tiles (default 5), stop, and press LEFT again. This sets walking speed and step length. `TILE_SIZE_M` (default 0.60 m) must match your floor tiles.

## Buzzer codes

| Pattern | Meaning |
|---|---|
| Short-gap-long | Power on |
| One short beep | Recording started, calibration step |
| Double beep | Checkpoint accepted or reached, calibration done |
| Short-short-long, twice | Evacuation started |
| One long tone | Finished, cancelled, or error |
| Repeating beeps, faster when closer | Obstacle ahead (starts at 40 cm), or a side wall closer than 15 cm |

## Settings you may want to change

All are constants near the top of the sketch.

| Constant | Default | Meaning |
|---|---|---|
| `START_IN_STANDBY` | `true` | Wait for a POWER click after plugging in (set `false` while developing) |
| `GRID_MODE` | `true` | Lock heading to 0/90/180/270 deg; set `false` for non-rectangular layouts |
| `OBSTACLE_START_CM` | 40 | Front obstacle warning distance |
| `SIDE_WARN_CM` | 15 | Side wall warning distance |
| `CP_RADIUS_M` | 1.0 | Checkpoint zone radius |
| `TILE_SIZE_M` | 0.60 | One floor tile, used for calibration |
| `CAL_TILES` | 5 | Tiles to walk during `w` |
| `MAX_CHECKPOINTS` | 30 | Checkpoints plus hidden turn points |
