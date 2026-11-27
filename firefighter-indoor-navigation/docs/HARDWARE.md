# Hardware

## Parts list

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32 DevKit (classic ESP32) | Needs Bluetooth Classic (`BluetoothSerial`), so ESP32-S3/C3 boards will not work with this sketch |
| 1 | MPU6050 / MPU6500 IMU | I2C address `0x68`; the firmware reads `WHO_AM_I` and handles both |
| 3 | HC-SR04 ultrasonic sonar | Front, right and left |
| 3 | Resistor dividers | Bring each 5 V echo line down to 3.3 V for the ESP32 |
| 1 | Buzzer (active) | Driven directly from a GPIO |
| 3 | Push buttons | LEFT, RIGHT and POWER, each wired to GND |
| 1 | Battery / USB power | Not specified in the report |

## Pin map

| Function | GPIO | Notes |
|---|---|---|
| Sonar 1 FRONT, TRIG | 5 | |
| Sonar 1 FRONT, ECHO | 18 | through divider |
| Sonar 2 RIGHT, TRIG | 19 | |
| Sonar 2 RIGHT, ECHO | 23 | through divider |
| Sonar 3 LEFT, TRIG | 16 | the pin labelled RX2 on the board |
| Sonar 3 LEFT, ECHO | 27 | through divider |
| IMU SDA | 21 | I2C at 400 kHz |
| IMU SCL | 22 | |
| Buzzer | 26 | was GPIO 25 in an earlier wiring; change `BUZZER_PIN` if yours differs |
| LEFT button | 4 | to GND, internal pull-up |
| RIGHT button | 17 | to GND, internal pull-up |
| POWER button | 32 | to GND, internal pull-up; RTC-capable pin so it can wake the ESP32 from deep sleep |

All pins are defined at the top of `firmware/firefighter_nav/firefighter_nav.ino`.

## Mounting notes

- The IMU axis that points in the walking direction is set by `FORWARD_BODY` (default `{1, 0, 0}`). If the map arrow moves sideways when you walk forward, change it to `{0,1,0}` or `{-1,0,0}`.
- Check the sonar wiring with the `o` command: cover the left sonar and the `L` reading should drop.
- The buzzer and sonars share power and sit close together. The firmware pings only in the quiet gaps between beeps and median-filters every reading, but keeping the buzzer wiring away from the sonar wiring still helps.

## Block diagram

![System architecture](images/fig1_architecture.png)

## Not in this build

The report's design also lists a DW3000 UWB module and a thermal sensor. They are **not** wired or used by the current firmware.
