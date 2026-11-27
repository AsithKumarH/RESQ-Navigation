# How it works

This describes the algorithms in `firmware/firefighter_nav/firefighter_nav.ino`. Names in `code font` are functions or constants in the sketch.

## 1. Sensing and position tracking (dead reckoning)

- **IMU sampling.** The MPU6050/6500 is read at 100 Hz (`IMU_INTERVAL_US`) with its digital low-pass filter set to about 20 Hz (`DLPF_CFG = 0x04`) to suppress walking vibration.
- **Gyro bias.** `calibrateIMU()` averages the gyro while the device is still. It runs at boot, when recording starts, and slowly during use (`refreshGyroBias()`).
- **Gravity-aligned frame.** The gravity vector found during calibration defines "up", so the forward axis (`FORWARD_BODY`) and the vertical bounce are separated no matter how the board is tilted.
- **Heading.** The gyro's rotation about "up" is integrated into `yawDeg`. A gyro scale factor from the `k` calibration corrects the sensor's gain.
- **World frame.** X is the direction faced when recording started, Y is to the left. Heading is positive when turning left.

## 2. Grid-locked heading

Corridors in buildings are normally at right angles, so `GRID_MODE` locks the heading to 0, 90, 180 or 270 degrees (`updateGridHeading()`):

- While walking straight, slow drift is pulled back onto the current corridor direction at up to `GRID_PULL_DPS` (3 deg/s).
- A turn is detected when the heading moves more than `TURN_SWITCH_DEG` (50 deg) or the turn rate exceeds 15 deg/s. When the rotation has been calm for `TURN_SETTLE_MS` (400 ms), the heading snaps exactly onto the nearest 90 degrees and the drift is removed.
- While recording, each detected turn is stored as a **hidden turn point** (`AUTO_CORNER_CP`), so the way back follows the corridors instead of cutting a diagonal.

## 3. Distance

`distanceMode` selects the method (cycle with `d`):

| Mode | How distance is computed |
|---|---|
| **STEPS** (default) | Count steps, multiply by `STEP_LENGTH_M`. Falls back to time if no steps are seen for `STEP_FALLBACK_MS` |
| TIME | Time spent moving multiplied by `WALK_SPEED_MPS` |
| IMU | Double integration of acceleration with zero-velocity resets (least accurate) |

**Step detection** (`detectStep()`): the vertical acceleration is low-pass filtered. A peak above `STEP_HIGH` (0.80 m/s²) is one step, and the signal must drop below `STEP_LOW` (-0.30 m/s²) before the next step can count, with a minimum of 300 ms between steps. A lone bump is not counted as a step (`STEP_BURST_GAP_MS`).

**Jitter filter.** During evacuation, movement shorter than `MOTION_CONFIRM_MS` (350 ms) is ignored, so shuffling in place is not counted as progress.

## 4. Checkpoints, trail and route graph

- **Origin.** Pressing LEFT first sets the origin (0, 0).
- **Checkpoints.** Each later LEFT press stores a checkpoint with a 1 m zone (`CP_RADIUS_M`). Pressing twice on the same spot is ignored (`DUPLICATE_RADIUS_M`).
- **Turn points.** Automatic, hidden, never numbered and never beeping.
- **Leg straightening.** When a checkpoint is saved, a leg within `SNAP_TOL_DEG` of a 90-degree direction is straightened and its heading drift removed (`snapLegToGrid()`).
- **Route graph.** Every leg actually walked becomes an edge between two nodes (`adj[][]`). If the wearer comes back to an earlier node, within `MERGE_RADIUS_M` after pressing LEFT or `AUTO_REVISIT_RADIUS_M` automatically, the two are merged. This is what lets the system skip dead ends.
- **Trail.** Points are stored every `TRAIL_SPACING_M` (10 cm) for the map, in a 300-point buffer that keeps every second point when full.

## 5. Evacuation

1. **Shortest route.** `buildEvacRoute()` runs **Dijkstra's algorithm** (`shortestPath()`) over the route graph from the nearest node to the origin. This is the shortest chain of *walked* legs, not a full retrace. `printGraph()` (`g`) and `printPlan()` (`p`) show the result and compare it with the retrace length.
2. **Leg following.** Guidance follows each recorded leg from checkpoint to checkpoint, instead of pointing at a drifting position estimate. It reports progress *along* the leg, ignoring sideways wobble, and steers back onto the line gently (`LOOKAHEAD_M`, at most `MAX_XTRACK_CORR_DEG` of correction).
3. **Steady instructions.** "GO STRAIGHT" is entered below 15 degrees of error and only left above 30 degrees (`STRAIGHT_ENTER_DEG`, `STRAIGHT_EXIT_DEG`), so it does not flicker.
4. **Checkpoint zones.** Entering a checkpoint's 1 m circle clears it (double beep). Because that can be up to 1 m before the actual corner, guidance then says to keep going and turn at the corner in x metres.
5. **Corner correction by side sonar.** For a leg that ends in a turn, the matching side sonar watches the corridor wall. When the wall suddenly ends (reading beyond `OPEN_MIN_CM` or `OPEN_JUMP_CM` further than the wall), that marks the corner, and the position is corrected to it. This fixes distance error at every corner. It only starts looking after half the leg (`OPENING_FROM_FRAC`) and waits up to 135% of the leg (`HOLD_MAX_FACTOR`).
6. **Manual confirmation.** LEFT (or `n`) means "I'm at the checkpoint" and snaps the position.
7. **Moving-away warning.** If progress along the leg drops by more than 10 cm while moving, the firmware prints a warning.

## 6. Sonars and buzzer

- **Scheduling.** One sonar pings per 60 ms slot (front, left, right in turn), so pings never overlap and each sonar updates about every 180 ms. Pings only fire in the quiet gaps between buzzer beeps (`QUIET_AFTER_BEEP_MS`), and never wait longer than `MAX_PING_DELAY_MS`.
- **Filtering.** Each reading is the median of the last three, and a warning needs `ALERT_CONFIRM_READS` (2) consecutive close readings.
- **Obstacle warning.** Starts at 40 cm; beeps get faster as the obstacle gets closer. Side walls warn at 15 cm.
- **Smart obstacle filter (evacuation).** The front warning only sounds if the sonar faces the route direction (within `OBST_FACING_TOL_DEG`) or the obstacle is closer than `OBST_IMMINENT_CM`, so a wall beside the route does not trigger it.

## 7. Power and storage

- **Soft power.** OFF is ESP32 deep sleep. A press on GPIO 32 wakes it (ext0 wake-up). Two clicks within 600 ms switch it off.
- **Calibration** (gyro scale, walking speed, step length) is saved in flash with `Preferences` and survives power-off. The recorded route is **not** saved.

## Known limitations

- Position error accumulates over distance; the corrections above reduce it but cannot remove it.
- The grid assumption fails in non-rectangular buildings (set `GRID_MODE` and `GRID_SNAP` to `false`).
- Step length varies by person and pace, so calibrate per wearer.
- No thermal sensing and no UWB in this firmware (see [PROJECT_REPORT_SUMMARY.md](PROJECT_REPORT_SUMMARY.md) for the simulated design).
