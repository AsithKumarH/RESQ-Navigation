# Manual test checklist

No automated tests exist for this firmware, so use this list after every change or re-wire. Tick each item and note the date and sketch version.

## 1. Bench checks (USB, Serial Monitor at 115200)

- [ ] Board boots and prints `OFF (standby)` if `START_IN_STANDBY` is `true`
- [ ] One POWER click switches on and plays the short-gap-long beep
- [ ] Output shows `Bluetooth started: Firefighter_Nav`
- [ ] Output shows `Motion sensor WHO_AM_I: 0x68` (MPU6050) or `0x70` (MPU6500), then `Motion sensor OK.`
- [ ] `=== SYSTEM ON - READY ===` is printed after gyro calibration
- [ ] Two quick POWER clicks switch off with a long tone
- [ ] Phone pairs with `Firefighter_Nav` and shows the same text

## 2. Sensors

- [ ] `o` prints three sonar readings; covering the LEFT sonar drops `L`, covering RIGHT drops `R`, covering FRONT drops `F`
- [ ] Hand 30 cm in front of the front sonar starts slow beeps; closer makes them faster; removing the hand stops them
- [ ] Hand within 15 cm of a side sonar beeps
- [ ] No beeping with nothing in range (no false alarms from the buzzer/sonar interference)
- [ ] `v` then `s` shows steady accel and gyro values when still; gyro near 0 deg/s
- [ ] Walking forward moves the map arrow forward, not sideways (otherwise change `FORWARD_BODY`)

## 3. Calibration

- [ ] `k`: rotate exactly 360 degrees, send `k` again. Measured angle is between 200 and 600 and the scale is saved
- [ ] `w`: walk exactly `CAL_TILES` tiles. Speed and step length are printed and saved
- [ ] Power-cycle: the saved values are still used (`h` shows gyro scale, speed and step length)
- [ ] `r` resets to defaults

## 4. Recording

- [ ] LEFT prints `=== RECORDING STARTED ===` with one short beep
- [ ] Walking a straight corridor of known length shows a distance within an acceptable error (record it)
- [ ] A 90-degree turn is detected and shows exactly 90 degrees in `m`
- [ ] LEFT saves a checkpoint (`Checkpoint n saved at X .. m, Y .. m`)
- [ ] Pressing LEFT twice on the same spot is ignored
- [ ] `g` shows the walked legs as graph links

## 5. Evacuation

- [ ] RIGHT starts evacuation with the short-short-long tone (twice) and prints the plan
- [ ] Guidance prints about every 1.5 s and immediately when the instruction changes
- [ ] Walking the wrong way prints `MOVING AWAY FROM ..`
- [ ] Entering a checkpoint's 1 m zone gives a double beep and moves to the next one
- [ ] Side sonar finds the corridor opening at a corner (`Corners found by side sonar` in the summary)
- [ ] Standing still or shuffling does not advance progress (jitter ignored)
- [ ] An obstacle ahead on the route triggers the beeper; a wall beside the route does not
- [ ] RIGHT during evacuation cancels (long tone); RIGHT again resumes
- [ ] Reaching the origin prints `*** ORIGIN REACHED - YOU ARE OUT ***` with time and drift
- [ ] A loop route (walk out, return past an earlier checkpoint) gives a shorter evacuation than a full retrace in `p`

## 6. Record of runs

| Date | Sketch version | Tester | Course / length | Result and error (m) | Notes |
|---|---|---|---|---|---|
| | | | | | |
