/*
  =====================================================================
   FIREFIGHTER NAVIGATION SYSTEM  —  ESP32  (v4: 3 sonars + grid heading)
  =====================================================================

   LEFT button  (GPIO 4)  : 1st press  -> start recording (this spot = ORIGIN)
                            next press -> save a checkpoint (max 20)
   RIGHT button (GPIO 17) : start evacuation -> guidance back to ORIGIN
                            press again during evacuation -> cancel
                            press again after cancel     -> resume
   LEFT during evacuation : "I'm at the checkpoint" -> snaps position, next leg

   CHECKPOINTS are placed ONLY with the LEFT button. Each has a 1 m circle.
   They are only removed during evacuation: stepping inside the circle
   beeps, clears that checkpoint and guides you on to the next one.
   Turns you make without pressing LEFT are kept as hidden turn points so
   the way back still follows the corridors (never a diagonal shortcut).
   POWER button (GPIO 32) : 1 click = switch ON, 2 quick clicks = switch OFF

   v4 fixes
   * GRID HEADING: corridors are at right angles, so heading is locked to
     0/90/180/270 deg. Straight walking draws a straight line, every turn is
     exactly 90 deg, and guidance says GO STRAIGHT / TURN 90 / TURN AROUND.
   * Gyro drift is cancelled after every turn and slowly while walking.
   * Turns are detected automatically and become checkpoints (corners).
   * Gyro scale calibration (k) and walk/step calibration (w), saved in flash.
   * Distance by STEP COUNTING (falls back to time if no steps are seen).
   * 3 sonars: FRONT obstacle + LEFT/RIGHT walls. During evacuation the side
     sonar finds the corridor opening where you must turn, which corrects
     distance errors at every corner.

   Output: USB Serial Monitor (115200) + Bluetooth "Firefighter_Nav"

   Commands (Bluetooth terminal or Serial Monitor):
     m = map        p = evacuation plan   s = status     g = route graph
     o = sonars     n = confirm checkpoint (evacuation)
     k = gyro calibration (rotate 360)    w = walk/step calibration
     r = reset calibration                c = re-zero gyro (hold still)
     d = distance mode (STEPS/TIME/IMU)   v = verbose     h = help

   Hardware
     Sonar 1 FRONT : TRIG 5,  ECHO 18 (via divider)
     Sonar 2 RIGHT : TRIG 19, ECHO 23 (via divider)
     Sonar 3 LEFT  : TRIG 16 (RX2), ECHO 27 (via divider)
     MPU6050/6500  : SDA 21, SCL 22
     Buzzer 26, LEFT switch 4, RIGHT switch 17, POWER switch 32
     (all switches to GND, internal pull-ups)
  =====================================================================
*/

#include <Wire.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <driver/gpio.h>
#include <math.h>

// =====================================================
// BLUETOOTH
// =====================================================

BluetoothSerial SerialBT;
const char* BT_NAME = "Firefighter_Nav";

// =====================================================
// PINS
// =====================================================

// Sonar 1 = FRONT, Sonar 2 = RIGHT, Sonar 3 = LEFT (your wiring table).
// Check with the 'o' command: cover the left sonar -> "L" must drop.
#define FRONT_TRIG     5    // Sonar 1
#define FRONT_ECHO     18
#define RIGHT_TRIG     19   // Sonar 2
#define RIGHT_ECHO     23
#define LEFT_TRIG      16   // Sonar 3  (the pin labelled RX2 on the board)
#define LEFT_ECHO      27

#define RECORD_BUTTON  4    // LEFT  button
#define EVAC_BUTTON    17   // RIGHT button
#define BUZZER_PIN     26   // new wiring (was 25) - change back if needed
#define POWER_BUTTON   32   // start/stop button to GND (RTC pin -> can wake the ESP32)

#define SENSOR_ADDR 0x68

// =====================================================
// TUNABLE SETTINGS
// =====================================================

// --- Distance estimation ---
// 0 = TIME mode : distance = time spent moving x WALK_SPEED_MPS (robust, recommended)
// 1 = IMU  mode : distance from integrated acceleration with zero-velocity resets
// 2 = STEPS mode: distance = steps x step length (default, most accurate)
#define DIST_MODE_TIME  0
#define DIST_MODE_IMU   1
#define DIST_MODE_STEPS 2
int distanceMode = DIST_MODE_STEPS;

// Measure this! Walk a known distance (e.g. 2 m) at your normal pace,
// time it, and set speed = distance / time.
// (overwritten by the 'w' calibration, which is saved in flash)
float WALK_SPEED_MPS = 0.40;
float STEP_LENGTH_M  = 0.60;

// The body axis of the IMU board that points in the walking direction
// (towards the sonar). If the map arrow moves sideways when you walk
// forward, change this to {0,1,0} or {-1,0,0} etc.
const float FORWARD_BODY[3] = {1.0, 0.0, 0.0};

// --- Navigation ---
const int   MAX_CHECKPOINTS   = 30;   // checkpoints + hidden turn points
const float ARRIVE_RADIUS_M   = 0.30;   // "reached checkpoint" radius
const float STRAIGHT_TOL_DEG  = 20.0;   // within this = "GO STRAIGHT"

// --- Obstacle ---
const float OBSTACLE_START_CM = 40.0;
const float MAX_DISTANCE_CM   = 200.0;

// --- Timing ---
const unsigned long IMU_INTERVAL_US    = 10000;  // 100 Hz motion sampling
const unsigned long SONAR_SLOT_MS      = 60;     // one sonar per slot -> each every 180 ms
const unsigned long REPORT_INTERVAL_MS = 1500;   // telemetry / guidance
const unsigned long DEBOUNCE_MS        = 40;

// --- IMU scaling (MPU6050 / MPU6500 register-compatible) ---
const float ACCEL_SCALE = 16384.0;   // +-2 g
const float GYRO_SCALE  = 65.5;      // +-500 deg/s (fast hand turns won't clip)
const float GRAVITY     = 9.80665;

// --- Motion detection ---
const float STILL_ACCEL_TOL   = 0.35;  // m/s^2 deviation of |a| from gravity
const float STILL_GYRO_TOL    = 4.0;   // deg/s
const unsigned long STILL_TIME_MS = 200;
const float MOVE_START_THRESH = 0.30;  // motion energy to start "moving" (TIME mode)
const float MOVE_STOP_THRESH  = 0.15;  // motion energy to stop "moving"
const float TURN_RATE_LIMIT   = 45.0;  // deg/s; turning on the spot isn't walking
const float GYRO_DEADBAND     = 0.6;   // deg/s
const float ACCEL_DEADBAND    = 0.12;  // m/s^2 (IMU mode)
const float MAX_SPEED_MPS     = 2.0;
const float VELOCITY_DECAY    = 0.998; // per sample (IMU mode)

// --- Map ---
const int   MAP_W = 31;   // columns
const int   MAP_H = 15;   // rows
const int   MAX_TRAIL = 300;
const float TRAIL_SPACING_M = 0.10;

// --- VIBRATION HANDLING ---
// Sensor's built-in low-pass filter. 0x03 ~44 Hz, 0x04 ~20 Hz, 0x05 ~10 Hz.
// Lower = smoother (less vibration) but slower to react. 0x04 is a good balance.
const uint8_t DLPF_CFG = 0x04;

// --- STRAIGHT-CORRIDOR CORRECTION ("grid snap") ---
// Buildings have corridors at right angles. When a checkpoint is saved, a leg
// that is within SNAP_TOL_DEG of 0/90/180/270 deg is straightened, and the
// heading drift that bent it is removed. Set false for non-rectangular layouts.
const bool  GRID_SNAP      = true;
const float SNAP_TOL_DEG   = 20.0;
const float MIN_SNAP_LEG_M = 0.25;   // don't snap very short legs

// --- SHORTEST PATH (route graph) ---
// Checkpoints form a graph; every leg you actually walked is an edge.
// Evacuation uses the shortest chain of walked legs, not a full retrace.
const float MERGE_RADIUS_M        = 0.30;  // LEFT within this of an old CP = "I'm back at it"
const float AUTO_REVISIT_RADIUS_M = 0.20;  // walked past an old CP without pressing
const float DUPLICATE_RADIUS_M    = 0.10;  // pressing twice on the same spot is ignored

// --- GRID HEADING (fixes slanted map and wrong turn angles) ---
// Heading is locked to the nearest corridor direction (0/90/180/270 deg).
// It only switches when you really turn more than TURN_SWITCH_DEG.
const bool  GRID_MODE        = true;
const float TURN_SWITCH_DEG  = 50.0;
const float GRID_PULL_DPS    = 3.0;    // drift removed while walking straight (deg/s)
const unsigned long TURN_SETTLE_MS = 400;  // turn is "finished" after this calm time
const bool  AUTO_CORNER_CP   = true;   // every turn is remembered as a hidden TURN POINT
                                       // (not a checkpoint: no number, no zone, no beep)
const float MIN_CORNER_LEG_M = 0.30;   // ...if it is at least this far from the last one

// --- STEP COUNTING ---
const float STEP_LPF          = 0.20;  // smoothing of vertical bounce
const float STEP_HIGH         = 0.80;  // m/s^2 bounce peak = a step
const float STEP_LOW          = -0.30; // must fall below this before next step
const unsigned long STEP_MIN_MS       = 300;   // max ~3 steps/s
const unsigned long STEP_BURST_GAP_MS = 1500;  // a lone bump is not a step
const unsigned long STEP_FALLBACK_MS  = 1500;  // walking but no steps -> use time

// --- TILES / CALIBRATION ---
const float TILE_SIZE_M = 0.60;   // measure one floor tile and put it here
const int   CAL_TILES   = 5;      // 'w' calibration: walk exactly this many tiles

// --- POWER BUTTON ---
const unsigned long DOUBLE_CLICK_MS = 600;  // 2 clicks within this = OFF
const bool START_IN_STANDBY = true;   // after plugging in, wait for 1 click
                                      // (set false while developing)

// --- SONAR / BUZZER INTERFERENCE ---
// The buzzer and the sonars share power and sit close together. A ping
// fired while the buzzer is sounding can give false echoes, and one bad
// echo would start a false beep. So:
//  * sonars only ping in the quiet gaps between beeps
//  * every sonar reading is median-filtered (one wild reading is ignored)
//  * a warning needs ALERT_CONFIRM_READS readings in a row
const unsigned long QUIET_AFTER_BEEP_MS = 4;    // wait this long after a beep ends
const unsigned long MAX_PING_DELAY_MS   = 300;  // never starve the sonars longer
const int ALERT_CONFIRM_READS           = 2;

// --- SIDE SONARS ---
const float SIDE_WARN_CM         = 15.0;   // too close to a side wall -> beep
const bool  SIDE_OPENING_ARRIVAL = true;   // use side sonar to find the turn
const float WALL_MAX_CM          = 100.0;  // side reading this close = corridor wall
const float OPEN_MIN_CM          = 140.0;  // side reading this far (or no echo) = opening
const float OPEN_JUMP_CM         = 40.0;   // ...or this much further than the wall was
const float OPENING_FROM_FRAC    = 0.50;   // only look for it after half the leg
const float HOLD_MAX_FACTOR      = 1.35;   // wait for the opening up to 135% of the leg

// --- CHECKPOINT ZONES ---
const float CP_RADIUS_M        = 1.0;   // checkpoint is reached inside this circle
const float CORNER_NOW_M       = 0.20;  // "turn now" when the corner is this close
const float CORNER_OVERSHOOT_M = 0.60;  // max wait past the corner for the opening
const float STRAIGHTEN_MAX_RATIO = 0.5; // sideways part <= 50% of the leg -> straighten it

// --- EVACUATION CORRECTIONS ---
// Guidance follows each recorded LEG (checkpoint to checkpoint) instead of
// the raw bearing to a drifting position estimate.
const float ARRIVE_TOL_M         = 0.12;  // leg counts as done this close to its end
const float LOOKAHEAD_M          = 0.50;  // how gently to steer back onto the path
const float MAX_XTRACK_CORR_DEG  = 30.0;  // max steering correction for sideways drift
const float STRAIGHT_ENTER_DEG   = 15.0;  // instruction becomes GO STRAIGHT below this...
const float STRAIGHT_EXIT_DEG    = 30.0;  // ...and only leaves it above this (no flicker)
const unsigned long MOTION_CONFIRM_MS = 350;   // movement shorter than this = jitter, ignored
const unsigned long MIN_GUIDANCE_GAP_MS = 500; // fastest re-print when instruction changes

// Smart obstacle filter (evacuation only): warn only when the obstacle is
// actually in the way of the route you need to walk.
const bool  SMART_OBSTACLE_IN_EVAC = true;
const float OBST_FACING_TOL_DEG    = 35.0;  // sonar must face the route direction
const float OBST_IMMINENT_CM       = 12.0;  // always warn this close, no matter what
const int   OBST_CONFIRM_READS     = 2;     // consecutive echoes needed (kills spikes)

// =====================================================
// STATE
// =====================================================

struct Point   { float x; float y; };
struct TrailPt { float x; float y; uint8_t evac; };

// Declared here (before any function) so the Arduino IDE's
// auto-generated prototypes can see it.
struct ButtonState {
  int pin;
  bool rawState;
  bool stableState;
  unsigned long lastChange;
};

bool recording  = false;
bool evacuating = false;
bool tracking   = false;      // position is being integrated
bool verbose    = false;

Point cps[MAX_CHECKPOINTS + 1];   // cps[0] = ORIGIN
int   cpCount = 0;                // includes origin

TrailPt trail[MAX_TRAIL];
int     trailCount = 0;

int evacTargets[MAX_CHECKPOINTS + 1];   // checkpoint indices, last = 0 (origin)
int evacLen = 0;
int evacIdx = 0;

// Route graph: adj[a][b] = true if you walked straight between CP a and CP b
const int MAX_NODES = MAX_CHECKPOINTS + 1;
bool adj[MAX_NODES][MAX_NODES];
int  lastNode = 0;          // checkpoint you were most recently at
int  trailMark = 0;         // trail index where you were at lastNode
const int MAX_VISITS = 64;
int  visitSeq[MAX_VISITS];  // order you visited checkpoints (for comparison)
int  visitCount = 0;

// manual checkpoints vs hidden turn points
bool  isTurnPt[MAX_NODES];    // true = turn point (made automatically, never shown)
int   cpLabel[MAX_NODES];     // checkpoint number shown to you (0 = origin)
int   manualCount = 0;        // checkpoints placed with the LEFT button

// checkpoint zones during evacuation
bool  cleared[MAX_NODES];     // checkpoint already reached (removed from the route)
bool  approachCorner = false; // checkpoint cleared, but the actual corner is still ahead
float cornerX = 0, cornerY = 0;
float cornerTurn = 0;         // turn needed at that corner (+ left, - right)
float approachHeading = 0;    // corridor direction while walking up to it
int   lastClearedCp = 0;

// Sonars (declared before any function for the Arduino IDE)
struct Sonar {
  int trig;
  int echo;
  const char* name;
  float cm;              // last reading, -1 = no echo
  int hits;              // consecutive readings within OBSTACLE_START_CM
  unsigned long seq;     // increases with every new reading
  float raw[3];          // last 3 raw readings (median filter)
  int rawIdx;
  int closeHits;         // consecutive readings within SIDE_WARN_CM
  float lastRaw;         // newest unfiltered reading (corner detection)
};
#define S_FRONT 0
#define S_LEFT  1
#define S_RIGHT 2
Sonar sonars[3] = {
  {FRONT_TRIG, FRONT_ECHO, "FRONT", -1, 0, 0, {-1, -1, -1}, 0, 0, -1},
  {LEFT_TRIG,  LEFT_ECHO,  "LEFT",  -1, 0, 0, {-1, -1, -1}, 0, 0, -1},
  {RIGHT_TRIG, RIGHT_ECHO, "RIGHT", -1, 0, 0, {-1, -1, -1}, 0, 0, -1}
};
int   sonarTurn = 0;
unsigned long buzzerOffSinceMs = 0;   // when the buzzer last went quiet
unsigned long pingWaitSinceMs = 0;    // how long a ping has been held back
bool  lastPingWasWatch = false;

// power button
bool  powerFirstClick = false;
unsigned long powerFirstMs = 0;
float alertCM = -1;            // what the obstacle beeper is reacting to

// grid heading
float gridHeading = 0;         // 0/90/180/-90, the corridor you are walking
bool  turnActive = false;
unsigned long calmSinceMs = 0;
unsigned long lastFastTurnMs = 0;   // last time you were clearly turning
bool  cornerPending = false;

// step counting
float vertF = 0;
bool  stepArmed = true;
unsigned long lastStepRawMs = 0;
unsigned long lastStepMs = 0;
long  stepCount = 0;
bool  pendingStep = false;
bool  pendingCredit = false;
bool  stepFallback = false;

// calibration (saved in flash)
Preferences prefs;
float gyroScale = 1.0;
int   calMode = 0;             // 0 none, 1 gyro (k), 2 walk armed, 3 walking
float calYaw = 0;
float calMoveTime = 0;
long  calSteps = 0;

// side-opening detection during evacuation
int   watchSide = -1;          // S_LEFT / S_RIGHT / -1
bool  wallSeen = false;
int   wallReads = 0;
int   openReads = 0;
float wallRef = 0;
unsigned long watchSeq = 0;
bool  openingFound = false;
bool  holdAnnounced = false;
bool  arrivedByOpening = false;
int   openingArrivals = 0;

// Snapshot of the current evacuation leg (declared up here so the Arduino
// IDE's auto-generated prototypes can see it).
struct EvacInfo {
  int   cp;          // target checkpoint index
  float legLen;      // length of this leg (m)
  float progress;    // distance covered ALONG the leg (sideways wobble ignored)
  float remaining;   // metres left on this leg
  float crossLeft;   // sideways drift, + = left of the path
  float desired;     // heading to walk (deg, same frame as yawDeg)
  float turn;        // how much to turn now (+ = left)
};

float legStartX = 0, legStartY = 0;     // where the current leg begins
bool  evacResumable = false;            // cancelled evacuation can be resumed
int   instrState = 0;                   // 0 straight, 1 left, 2 right, 3 around
int   lastPrintedInstr = -1;
unsigned long lastGuidanceMs = 0;
float progressAtLastPrint = 0;

// small-movement (jitter) filter, active during evacuation
bool  motionPending = false;
bool  motionConfirmed = false;
bool  motionCredit = false;
unsigned long motionSinceMs = 0;
int   ignoredMovements = 0;

// smart obstacle filter state
int   obstHits = 0;
bool  obstacleRelevant = false;

// evacuation statistics (for the presentation summary)
unsigned long evacStartMs = 0;
int   autoArrivals = 0;
int   manualArrivals = 0;
float driftCorrected = 0;

// Pose (world frame: X = direction faced at start, Y = to the left)
float posX = 0, posY = 0;
float velX = 0, velY = 0;
float yawDeg = 0;                 // + = turned LEFT, - = turned RIGHT

// IMU calibration
float gyroBias[3] = {0, 0, 0};
float gBody[3]    = {0, 0, GRAVITY};
float gMag        = GRAVITY;
float upU[3]      = {0, 0, 1};
float e1[3]       = {1, 0, 0};    // horizontal "forward" in body frame
float e2[3]       = {0, 1, 0};    // horizontal "left" in body frame

// Motion status
bool  sensorResponding = false;
uint8_t whoAmI = 0;
bool  isStill = true;
bool  stillCandidate = false;
unsigned long stillSinceMs = 0;
bool  moving = false;
float motionEnergy = 0;
float lastYawRate = 0;

// Filtered values for verbose telemetry
float fAcc[3] = {0, 0, 0};
float fGyr[3] = {0, 0, 0};

float distanceCM = -1.0;

unsigned long lastImuUs = 0;
unsigned long lastSonarMs = 0;
unsigned long lastReportMs = 0;

// Forward declarations (the Arduino IDE adds these itself; listed here
// so the sketch also compiles in other environments)
void addCheckpoint(bool isAuto);
void promoteToCheckpoint(int k, float err);
void enterDeepSleep();
void walkCalCommand();
void gyroCalCommand();
void saveCalibration();
void setupLegWatch();
void updateAlerts(bool frontRelevant);
void updateOpeningWatch(float progressFrac);
void clearCheckpoint(bool manual, const String &why);
void resolveCorner(bool snap, const String &why);
float cornerAhead();
void straightenLegGrid();
void updateGridHeading(float yawRate, float dt, unsigned long nowMs);
bool detectStep(const float acc[3], unsigned long nowMs);

// =====================================================
// SMALL MATH HELPERS
// =====================================================

float dot3(const float a[3], const float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

float norm3(const float a[3]) {
  return sqrtf(dot3(a, a));
}

void cross3(const float a[3], const float b[3], float out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

float wrap180(float a) {
  while (a > 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

float snap90(float a) {
  return wrap180(roundf(a / 90.0) * 90.0);
}

// true while you are in the middle of a turn (instructions are held)
bool turningNow() {
  return millis() - lastFastTurnMs < 500;
}

// heading used for position + guidance
float navHeading() {
  return GRID_MODE ? gridHeading : yawDeg;
}

String tiles(float m) {
  return String(m / TILE_SIZE_M, 1);
}

float distTo(float x, float y) {
  float dx = x - posX;
  float dy = y - posY;
  return sqrtf(dx * dx + dy * dy);
}

// =====================================================
// MESSAGING
// =====================================================

void sendMessage(const String &message) {
  Serial.println(message);
  if (SerialBT.hasClient()) {
    SerialBT.println(message);
  }
}

String cpName(int i) {
  if (i == 0) return "ORIGIN";
  if (isTurnPt[i]) return "turn";
  return "CP" + String(cpLabel[i]);
}

char cpChar(int i) {
  if (i == 0) return 'O';
  int n = cpLabel[i];
  if (n <= 9) return '0' + n;
  return 'A' + (n - 10);
}

// manual checkpoints still ahead on the evacuation route
int checkpointsLeft() {
  int n = 0;
  for (int i = evacIdx; i < evacLen; i++) {
    int t = evacTargets[i];
    if (t != 0 && !isTurnPt[t] && !cleared[t]) n++;
  }
  return n;
}

String headingText(float yaw) {
  int h = (int)lroundf(wrap180(yaw));
  if (abs(h) <= 2) return "0 deg (start direction)";
  if (h > 0) return String(h) + " deg LEFT of start";
  return String(-h) + " deg RIGHT of start";
}

String turnText(float turn) {
  float a = fabsf(turn);
  if (a <= STRAIGHT_TOL_DEG) return "GO STRAIGHT  ^";
  if (a >= 150.0) return "TURN AROUND (" + String((int)a) + " deg)";
  if (turn > 0) return "TURN LEFT " + String((int)a) + " deg  <";
  return "TURN RIGHT " + String((int)a) + " deg  >";
}

String obstacleText() {
  if (distanceCM < 0) return "clear (no echo)";
  String s = String(distanceCM / 100.0, 2) + " m";
  if (distanceCM <= OBSTACLE_START_CM) s += "  !! OBSTACLE !!";
  return s;
}

// =====================================================
// BUTTONS
// =====================================================

ButtonState recordSwitch = {RECORD_BUTTON, HIGH, HIGH, 0};
ButtonState evacSwitch   = {EVAC_BUTTON,   HIGH, HIGH, 0};
ButtonState powerSwitch  = {POWER_BUTTON,  HIGH, HIGH, 0};

bool buttonPressed(ButtonState &button) {
  bool raw = digitalRead(button.pin);

  if (raw != button.rawState) {
    button.rawState = raw;
    button.lastChange = millis();
  }

  if (millis() - button.lastChange >= DEBOUNCE_MS) {
    if (button.stableState != button.rawState) {
      button.stableState = button.rawState;
      if (button.stableState == LOW) return true;
    }
  }
  return false;
}

// =====================================================
// BUZZER
// =====================================================
// 0 silent | 1 obstacle | 2 evac start | 3 long tone (done)
// 4 short beep | 5 double beep (checkpoint reached)

int alarmMode = 0;
bool buzzerOn = false;
int alarmStep = 0;
unsigned long alarmStepStarted = 0;
unsigned long lastObstacleToggle = 0;

void setBuzzer(bool on) {
  if (buzzerOn && !on) buzzerOffSinceMs = millis();
  buzzerOn = on;
  digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
}

void startAlarm(int mode) {
  alarmMode = mode;
  alarmStep = 0;
  alarmStepStarted = millis();
  lastObstacleToggle = millis();
  setBuzzer(false);
}

void updateBuzzer() {
  unsigned long now = millis();
  unsigned long t = now - alarmStepStarted;

  switch (alarmMode) {
    case 0:
      setBuzzer(false);
      break;

    case 4:  // short confirmation
      if (t < 100) setBuzzer(true);
      else startAlarm(0);
      break;

    case 6:  // power on: short-gap-long
      if (t < 80) setBuzzer(true);
      else if (t < 180) setBuzzer(false);
      else if (t < 420) setBuzzer(true);
      else startAlarm(0);
      break;

    case 5:  // double beep
      if (t < 100) setBuzzer(true);
      else if (t < 200) setBuzzer(false);
      else if (t < 300) setBuzzer(true);
      else startAlarm(0);
      break;

    case 3:  // long tone
      if (t < 700) setBuzzer(true);
      else startAlarm(0);
      break;

    case 2: {  // evacuation start: short-short-long x2
      static const unsigned int dur[12] = {
        180, 120, 180, 120, 600, 350,
        180, 120, 180, 120, 600, 700
      };
      static const bool st[12] = {
        true, false, true, false, true, false,
        true, false, true, false, true, false
      };
      while (now - alarmStepStarted >= dur[alarmStep]) {
        alarmStepStarted += dur[alarmStep];
        alarmStep++;
        if (alarmStep >= 12) {
          startAlarm(0);
          return;
        }
      }
      setBuzzer(st[alarmStep]);
      break;
    }

    case 1: {  // obstacle: faster beeps when closer
      if (alertCM < 0) {
        startAlarm(0);
        return;
      }
      unsigned long interval;
      if (alertCM > 30)      interval = 600;
      else if (alertCM > 20) interval = 350;
      else if (alertCM > 10) interval = 180;
      else                      interval = 80;

      if (now - lastObstacleToggle >= interval) {
        lastObstacleToggle = now;
        setBuzzer(!buzzerOn);
      }
      break;
    }
  }
}

// =====================================================
// SONAR
// =====================================================

float readSonar(int i) {
  digitalWrite(sonars[i].trig, LOW);
  delayMicroseconds(3);
  digitalWrite(sonars[i].trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(sonars[i].trig, LOW);

  unsigned long duration = pulseIn(sonars[i].echo, HIGH, 12000UL);
  if (duration == 0) return -1.0;

  float cm = duration * 0.0343 / 2.0;
  if (cm < 2.0 || cm > MAX_DISTANCE_CM) return -1.0;
  return cm;
}

// Decide what the beeper reacts to: the front obstacle (if relevant) and
// any side wall that is dangerously close.
void updateAlerts(bool frontRelevant) {
  float a = frontRelevant ? distanceCM : -1;

  for (int i = S_LEFT; i <= S_RIGHT; i++) {
    float c = sonars[i].cm;
    if (sonars[i].closeHits >= ALERT_CONFIRM_READS && (a < 0 || c < a)) a = c;
  }
  alertCM = a;

  if (alertCM > 0 && alarmMode == 0) startAlarm(1);
  if (alertCM < 0 && alarmMode == 1) startAlarm(0);
}

// One sonar per time slot (FRONT, LEFT, RIGHT in turn) so their pings
// never interfere and the loop is never blocked for long.
// median of the last 3 readings ("no echo" counts as very far)
float medianOf3(const float r[3]) {
  float a = r[0] < 0 ? 9999 : r[0];
  float b = r[1] < 0 ? 9999 : r[1];
  float c = r[2] < 0 ? 9999 : r[2];
  float m = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
  return (m >= 9999) ? -1.0 : m;
}

void updateSonar() {
  unsigned long now = millis();
  if (now - lastSonarMs < SONAR_SLOT_MS) return;

  // only ping in a quiet gap between beeps (unless held back too long)
  bool quiet = !buzzerOn && (now - buzzerOffSinceMs >= QUIET_AFTER_BEEP_MS);
  if (!quiet) {
    if (pingWaitSinceMs == 0) pingWaitSinceMs = now;
    if (now - pingWaitSinceMs < MAX_PING_DELAY_MS) return;
  }
  pingWaitSinceMs = 0;
  lastSonarMs = now;

  int i;
  if (evacuating && watchSide >= 0 && !lastPingWasWatch) {
    i = watchSide;                       // near a turn: watch that side twice as often
    lastPingWasWatch = true;
  } else {
    do {
      i = sonarTurn;
      sonarTurn = (sonarTurn + 1) % 3;
    } while (evacuating && watchSide >= 0 && i == watchSide);
    lastPingWasWatch = false;
  }

  Sonar &sn = sonars[i];
  sn.lastRaw = readSonar(i);
  sn.raw[sn.rawIdx] = sn.lastRaw;
  sn.rawIdx = (sn.rawIdx + 1) % 3;

  float cm = medianOf3(sn.raw);
  sn.cm = cm;
  bool inRange = cm > 0 && cm <= OBSTACLE_START_CM;
  sn.hits = inRange ? sn.hits + 1 : 0;
  bool close = cm > 0 && cm <= SIDE_WARN_CM;
  sn.closeHits = close ? sn.closeHits + 1 : 0;
  sn.seq++;

  if (i == S_FRONT) {
    distanceCM = cm;
    obstHits = sn.hits;
  }

  // During evacuation the smart filter in updateEvacuation() decides.
  if (evacuating && SMART_OBSTACLE_IN_EVAC) return;

  updateAlerts(sonars[S_FRONT].hits >= ALERT_CONFIRM_READS);
}

String sonarText(int i) {
  if (sonars[i].cm < 0) return "--";
  return String(sonars[i].cm / 100.0, 2);
}

String sonarLine() {
  return "L " + sonarText(S_LEFT) + " | F " + sonarText(S_FRONT) +
         " | R " + sonarText(S_RIGHT) + " m";
}

String sideWarnText() {
  String w = "";
  for (int i = S_LEFT; i <= S_RIGHT; i++) {
    float c = sonars[i].cm;
    if (c > 0 && c <= SIDE_WARN_CM && sonars[i].closeHits >= ALERT_CONFIRM_READS) {
      if (w.length() > 0) w += ", ";
      w += String("too close to ") + sonars[i].name + " wall";
    }
  }
  return w;
}

// =====================================================
// I2C
// =====================================================

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(SENSOR_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t startReg, uint8_t *buffer, uint8_t count) {
  Wire.beginTransmission(SENSOR_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t received = Wire.requestFrom((uint8_t)SENSOR_ADDR, count);
  if (received != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; i++) buffer[i] = Wire.read();
  return true;
}

int16_t combineBytes(uint8_t highByte, uint8_t lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

// acc in m/s^2, gyr in deg/s (bias NOT removed)
bool readIMU(float acc[3], float gyr[3]) {
  uint8_t d[14];
  if (!readRegisters(0x3B, d, 14)) return false;

  for (int i = 0; i < 3; i++) {
    acc[i] = combineBytes(d[2 * i], d[2 * i + 1]) / ACCEL_SCALE * GRAVITY;
    gyr[i] = combineBytes(d[8 + 2 * i], d[9 + 2 * i]) / GYRO_SCALE;
  }
  return true;
}

// =====================================================
// MOTION SENSOR SETUP + CALIBRATION
// =====================================================

void initializeMotionSensor() {
  if (!readRegisters(0x75, &whoAmI, 1)) {
    sensorResponding = false;
    sendMessage("Motion sensor not found on I2C!");
    return;
  }

  sendMessage("Motion sensor WHO_AM_I: 0x" + String(whoAmI, HEX));

  if (!writeRegister(0x6B, 0x01)) {          // wake, PLL clock
    sensorResponding = false;
    sendMessage("Motion sensor configuration failed.");
    return;
  }
  delay(50);

  writeRegister(0x1A, DLPF_CFG);   // digital low-pass (vibration filter)
  writeRegister(0x1B, 0x08);   // gyro  +-500 deg/s
  writeRegister(0x1C, 0x00);   // accel +-2 g

  // MPU6500 / MPU9250 family (0x70 = MPU6500): separate accel filter register
  if (whoAmI == 0x70 || whoAmI == 0x71 || whoAmI == 0x73 || whoAmI == 0x74) {
    writeRegister(0x1D, DLPF_CFG);   // accel low-pass on MPU6500
  }

  delay(100);

  float a[3], g[3];
  sensorResponding = readIMU(a, g);
  sendMessage(sensorResponding ? "Motion sensor OK." : "Motion sensor data unavailable.");
}

bool calibrateIMU(int samples) {
  double sa[3] = {0, 0, 0};
  double sg[3] = {0, 0, 0};
  double sgg = 0;
  int ok = 0;

  setBuzzer(false);
  sendMessage("Hold the device STILL: calibrating...");

  for (int i = 0; i < samples; i++) {
    float a[3], g[3];
    if (readIMU(a, g)) {
      for (int k = 0; k < 3; k++) {
        sa[k] += a[k];
        sg[k] += g[k];
      }
      sgg += g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
      ok++;
    }
    delay(5);
  }

  if (ok < samples / 2) {
    sensorResponding = false;
    sendMessage("Calibration FAILED (sensor not responding).");
    return false;
  }

  for (int k = 0; k < 3; k++) {
    gBody[k]    = sa[k] / ok;
    gyroBias[k] = sg[k] / ok;
  }

  // movement check during calibration
  float gyroVar = sgg / ok - dot3(gyroBias, gyroBias);
  if (gyroVar > 4.0) {
    sendMessage("WARNING: device moved during calibration. Send 'c' to redo.");
  }

  gMag = norm3(gBody);
  if (gMag < 7.0 || gMag > 12.5) {
    sendMessage("WARNING: gravity reads " + String(gMag, 2) + " m/s^2 (scale may be off).");
  }

  for (int k = 0; k < 3; k++) upU[k] = gBody[k] / gMag;

  // horizontal forward axis = FORWARD_BODY projected onto the floor plane
  float f[3] = {FORWARD_BODY[0], FORWARD_BODY[1], FORWARD_BODY[2]};
  float fu = dot3(f, upU);
  for (int k = 0; k < 3; k++) e1[k] = f[k] - fu * upU[k];
  float n = norm3(e1);

  if (n < 0.3) {   // forward axis is vertical -> fall back to body Y
    float alt[3] = {0, 1, 0};
    float au = dot3(alt, upU);
    for (int k = 0; k < 3; k++) e1[k] = alt[k] - au * upU[k];
    n = norm3(e1);
  }
  for (int k = 0; k < 3; k++) e1[k] /= n;

  cross3(upU, e1, e2);   // left = up x forward

  velX = velY = 0;
  motionEnergy = 0;
  sendMessage("Calibration complete.");
  return true;
}

// =====================================================
// TRAIL (for the map)
// =====================================================

void addTrailPoint(bool force) {
  if (!force && trailCount > 0) {
    float dx = posX - trail[trailCount - 1].x;
    float dy = posY - trail[trailCount - 1].y;
    if (dx * dx + dy * dy < TRAIL_SPACING_M * TRAIL_SPACING_M) return;
  }

  if (trailCount >= MAX_TRAIL) {   // full: keep every 2nd point
    int j = 0;
    for (int i = 0; i < trailCount; i += 2) trail[j++] = trail[i];
    trailCount = j;
    trailMark /= 2;
  }

  trail[trailCount].x = posX;
  trail[trailCount].y = posY;
  trail[trailCount].evac = evacuating ? 1 : 0;
  trailCount++;
}

// =====================================================
// SMALL-MOVEMENT FILTER (recording + evacuation)
// =====================================================
// A hand tremor, a bump or adjusting your grip produces short bursts of
// "motion". Real walking lasts longer. Movement only counts as distance
// once it has lasted MOTION_CONFIRM_MS; shorter bursts are thrown away.
// The confirmation time is credited back once walking is confirmed, so
// real walking distance is not under-counted.

bool evacMotionGate(bool walk, unsigned long nowMs) {
  if (!walk) {
    if (motionPending && !motionConfirmed) ignoredMovements++;
    motionPending = false;
    motionConfirmed = false;
    return false;
  }

  if (!motionPending) {
    motionPending = true;
    motionSinceMs = nowMs;
  }

  if (!motionConfirmed && nowMs - motionSinceMs >= MOTION_CONFIRM_MS) {
    motionConfirmed = true;
    motionCredit = true;   // add back the distance walked while confirming
  }
  return motionConfirmed;
}

// Re-zero gyro drift at the start of evacuation, only if the device is
// already resting (so no rotation is lost).
void refreshGyroBias() {
  if (!sensorResponding || !isStill) return;

  double sg[3] = {0, 0, 0};
  double sgg = 0;
  int ok = 0;

  for (int i = 0; i < 60; i++) {
    float a[3], g[3];
    if (readIMU(a, g)) {
      for (int k = 0; k < 3; k++) sg[k] += g[k];
      sgg += g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
      ok++;
    }
    delay(4);
  }
  if (ok < 30) return;

  float mean[3];
  for (int k = 0; k < 3; k++) mean[k] = sg[k] / ok;
  float var = sgg / ok - dot3(mean, mean);

  if (var < 1.0) {
    for (int k = 0; k < 3; k++) gyroBias[k] = mean[k];
    sendMessage("Gyro drift re-zeroed.");
  }
  lastImuUs = micros();
}

// =====================================================
// GRID HEADING
// =====================================================
// Buildings have corridors at right angles. The heading used for the map
// and for guidance is always exactly 0, 90, 180 or -90 deg:
//  * it only switches when you turn more than TURN_SWITCH_DEG
//  * when a turn finishes, the gyro heading is reset onto that direction,
//    so drift and gyro-scale error can never build up across turns
//  * while walking straight, leftover drift is pulled out slowly

void updateGridHeading(float yawRate, float dt, unsigned long nowMs) {
  float err = wrap180(yawDeg - gridHeading);

  if (fabsf(err) > TURN_SWITCH_DEG) {
    float g = snap90(yawDeg);
    if (fabsf(wrap180(g - gridHeading)) > 1.0) {
      gridHeading = g;
      if (recording && AUTO_CORNER_CP) cornerPending = true;
    }
  }

  if (fabsf(yawRate) > 40.0) lastFastTurnMs = nowMs;

  if (fabsf(yawRate) > 15.0) {
    turnActive = true;
    calmSinceMs = nowMs;
  } else if (turnActive && fabsf(yawRate) < 5.0 && nowMs - calmSinceMs >= TURN_SETTLE_MS) {
    // turn finished: lock exactly onto the nearest corridor direction
    turnActive = false;
    float g = snap90(yawDeg);
    if (fabsf(wrap180(g - gridHeading)) > 1.0) {
      gridHeading = g;
      if (recording && AUTO_CORNER_CP) cornerPending = true;
    }
    yawDeg = gridHeading;
  } else if (!turnActive) {
    // walking straight: pull slow drift back onto the corridor
    float e2r = wrap180(yawDeg - gridHeading);
    float stepMax = GRID_PULL_DPS * dt;
    if (e2r > stepMax) e2r = stepMax;
    if (e2r < -stepMax) e2r = -stepMax;
    yawDeg = wrap180(yawDeg - e2r);
  }
}

// =====================================================
// STEP DETECTION
// =====================================================
// Every step makes the body (and the device) bounce up and down. The
// vertical part of the acceleration is smoothed; each peak above STEP_HIGH
// is one step, and it must drop below STEP_LOW before the next one counts.

bool detectStep(const float acc[3], unsigned long nowMs) {
  float vert = dot3(acc, upU) - gMag;
  vertF += STEP_LPF * (vert - vertF);

  if (stepArmed && vertF > STEP_HIGH && nowMs - lastStepRawMs >= STEP_MIN_MS) {
    stepArmed = false;
    lastStepRawMs = nowMs;
    return true;
  }
  if (!stepArmed && vertF < STEP_LOW) stepArmed = true;
  return false;
}

// =====================================================
// IMU UPDATE: HEADING + POSITION (DEAD RECKONING)
// =====================================================

void updateIMU() {
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs < IMU_INTERVAL_US) return;

  float dt = (nowUs - lastImuUs) / 1000000.0;
  lastImuUs = nowUs;
  if (dt > 0.1) dt = 0.1;

  float acc[3], gyr[3];
  if (!readIMU(acc, gyr)) {
    sensorResponding = false;
    return;
  }
  sensorResponding = true;

  float w[3];
  for (int k = 0; k < 3; k++) w[k] = gyr[k] - gyroBias[k];

  for (int k = 0; k < 3; k++) {
    fAcc[k] += 0.25 * (acc[k] - fAcc[k]);
    fGyr[k] += 0.25 * (w[k] - fGyr[k]);
  }

  // ---- stillness / motion detection ----
  float aMag = norm3(acc);
  float wMag = norm3(w);
  float aDev = fabsf(aMag - gMag);
  unsigned long nowMs = millis();

  bool stillNow = (aDev < STILL_ACCEL_TOL) && (wMag < STILL_GYRO_TOL);
  if (stillNow) {
    if (!stillCandidate) {
      stillCandidate = true;
      stillSinceMs = nowMs;
    }
  } else {
    stillCandidate = false;
  }
  isStill = stillCandidate && (nowMs - stillSinceMs >= STILL_TIME_MS);

  motionEnergy += 0.08 * (aDev - motionEnergy);
  if (!moving && motionEnergy > MOVE_START_THRESH) moving = true;
  if (moving && motionEnergy < MOVE_STOP_THRESH)   moving = false;

  // ---- heading: rotation about the real vertical (handles tilt) ----
  float rawRate = dot3(w, upU) * gyroScale;     // calibrated turn rate
  if (calMode == 1) calYaw += rawRate * dt;      // 'k' gyro calibration

  float yawRate = rawRate;
  if (isStill || fabsf(yawRate) < GYRO_DEADBAND) yawRate = 0;
  lastYawRate = yawRate;
  yawDeg = wrap180(yawDeg + yawRate * dt);

  if (isStill) {
    velX = velY = 0;   // zero-velocity update
    // slowly track gyro drift while resting
    for (int k = 0; k < 3; k++) gyroBias[k] += 0.002 * (gyr[k] - gyroBias[k]);
  }

  // ---- lock heading to the corridor grid ----
  if (GRID_MODE) updateGridHeading(yawRate, dt, nowMs);

  // ---- steps + walking detection ----
  bool stepNow = detectStep(acc, nowMs);
  bool notTurning = fabsf(yawRate) < TURN_RATE_LIMIT;
  bool validStep = stepNow && moving && notTurning;

  bool walk = moving && notTurning;
  if (recording || evacuating || calMode == 3) walk = evacMotionGate(walk, nowMs);

  if (calMode == 3) {                 // 'w' calibration walk
    if (walk) calMoveTime += dt;
    if (motionCredit) {
      calMoveTime += MOTION_CONFIRM_MS / 1000.0;
      motionCredit = false;
    }
    if (validStep) calSteps++;
  }

  if (!tracking) {
    motionCredit = false;
    return;
  }

  // ---- position ----
  float hr = navHeading() * DEG_TO_RAD;
  float c = cosf(hr);
  float s = sinf(hr);

  if (distanceMode == DIST_MODE_STEPS) {
    velX = velY = 0;
    motionCredit = false;

    if (validStep) {
      stepCount++;
      bool newBurst = (nowMs - lastStepMs > STEP_BURST_GAP_MS);
      lastStepMs = nowMs;

      if (newBurst) {
        // a single bump is not walking: hold it until a 2nd step follows
        pendingStep = true;
        pendingCredit = !stepFallback;
      } else {
        float add = STEP_LENGTH_M;
        if (pendingStep && pendingCredit) add += STEP_LENGTH_M;
        pendingStep = false;
        posX += add * c;
        posY += add * s;
      }
      stepFallback = false;
    } else if (pendingStep && nowMs - lastStepMs > STEP_BURST_GAP_MS) {
      pendingStep = false;           // lone bump, ignored
      ignoredMovements++;
    }

    // clearly walking but no steps detected: use time x speed instead
    if (walk && nowMs - lastStepMs > STEP_FALLBACK_MS) {
      stepFallback = true;
      velX = WALK_SPEED_MPS * c;
      velY = WALK_SPEED_MPS * s;
    }
  } else if (distanceMode == DIST_MODE_TIME) {
    if (walk) {
      velX = WALK_SPEED_MPS * c;
      velY = WALK_SPEED_MPS * s;

      if (motionCredit) {
        float credit = WALK_SPEED_MPS * (MOTION_CONFIRM_MS / 1000.0);
        posX += credit * c;
        posY += credit * s;
        motionCredit = false;
      }
    } else {
      velX = velY = 0;
    }
  } else if (!isStill) {
    // IMU mode: acceleration is in the body frame -> use the real yaw
    float yr = yawDeg * DEG_TO_RAD;
    float cy = cosf(yr), sy = sinf(yr);
    float lin[3];
    for (int k = 0; k < 3; k++) lin[k] = acc[k] - gBody[k];

    float f = dot3(lin, e1);
    float l = dot3(lin, e2);
    if (fabsf(f) < ACCEL_DEADBAND) f = 0;
    if (fabsf(l) < ACCEL_DEADBAND) l = 0;

    velX += (f * cy - l * sy) * dt;
    velY += (f * sy + l * cy) * dt;
    velX *= VELOCITY_DECAY;
    velY *= VELOCITY_DECAY;

    if (GRID_MODE) {   // only movement along the corridor counts
      float along = velX * c + velY * s;
      velX = along * c;
      velY = along * s;
    }

    float sp = sqrtf(velX * velX + velY * velY);
    if (sp > MAX_SPEED_MPS) {
      velX *= MAX_SPEED_MPS / sp;
      velY *= MAX_SPEED_MPS / sp;
    }
  }

  posX += velX * dt;
  posY += velY * dt;

  if (recording || evacuating) addTrailPoint(false);
}

// =====================================================
// MAP (text graph, works in any serial terminal)
// =====================================================

void setCell(char grid[][MAP_W + 1], int r, int c, char ch) {
  if (r < 0 || r >= MAP_H || c < 0 || c >= MAP_W) return;
  if (grid[r][c] == ' ' || grid[r][c] == '.') grid[r][c] = ch;
}

void plotLine(char grid[][MAP_W + 1], int r0, int c0, int r1, int c1, char ch) {
  int dc = abs(c1 - c0), dr = abs(r1 - r0);
  int sc = c0 < c1 ? 1 : -1, sr = r0 < r1 ? 1 : -1;
  int err = dc - dr;

  while (true) {
    setCell(grid, r0, c0, ch);
    if (r0 == r1 && c0 == c1) break;
    int e2v = 2 * err;
    if (e2v > -dr) { err -= dr; c0 += sc; }
    if (e2v < dc)  { err += dc; r0 += sr; }
  }
}

char headingArrow(float yaw) {
  float a = wrap180(yaw);
  if (fabsf(a) <= 45) return '^';
  if (a > 45 && a < 135) return '<';
  if (a < -45 && a > -135) return '>';
  return 'v';
}

void printMap() {
  if (cpCount == 0) {
    sendMessage("No route yet. Press LEFT button to start recording.");
    return;
  }

  float minX = posX, maxX = posX, minY = posY, maxY = posY;
  for (int i = 0; i < cpCount; i++) {   // include each 1 m zone
    minX = fminf(minX, cps[i].x - CP_RADIUS_M); maxX = fmaxf(maxX, cps[i].x + CP_RADIUS_M);
    minY = fminf(minY, cps[i].y - CP_RADIUS_M); maxY = fmaxf(maxY, cps[i].y + CP_RADIUS_M);
  }
  for (int i = 0; i < trailCount; i++) {
    minX = fminf(minX, trail[i].x); maxX = fmaxf(maxX, trail[i].x);
    minY = fminf(minY, trail[i].y); maxY = fmaxf(maxY, trail[i].y);
  }

  // terminal characters are ~2x taller than wide -> columns use half the step
  float mPerRow = fmaxf(fmaxf((maxX - minX) / (MAP_H - 1),
                              2.0f * (maxY - minY) / (MAP_W - 1)), 0.05f);
  float mPerCol = mPerRow / 2.0f;
  float cX = (minX + maxX) / 2.0f;
  float cY = (minY + maxY) / 2.0f;

  char grid[MAP_H][MAP_W + 1];
  for (int r = 0; r < MAP_H; r++) {
    for (int c = 0; c < MAP_W; c++) grid[r][c] = ' ';
    grid[r][MAP_W] = '\0';
  }

  // forward (X) = up, left (Y) = left
  #define ROW_OF(x) ((MAP_H - 1) / 2 - (int)lroundf(((x) - cX) / mPerRow))
  #define COL_OF(y) ((MAP_W - 1) / 2 - (int)lroundf(((y) - cY) / mPerCol))

  for (int i = 1; i < trailCount; i++) {
    plotLine(grid,
             ROW_OF(trail[i - 1].x), COL_OF(trail[i - 1].y),
             ROW_OF(trail[i].x),     COL_OF(trail[i].y),
             trail[i].evac ? '*' : '.');
  }

  // remaining route home (evacuation only)
  if (evacuating && evacLen > 0) {
    float px = posX, py = posY;
    for (int i = evacIdx; i < evacLen; i++) {
      Point t = cps[evacTargets[i]];
      plotLine(grid, ROW_OF(px), COL_OF(py), ROW_OF(t.x), COL_OF(t.y), '+');
      px = t.x;
      py = t.y;
    }
  }

  // 1 m zone around every checkpoint still to be reached
  for (int i = 0; i < cpCount; i++) {
    if (isTurnPt[i]) continue;
    if (evacuating && cleared[i]) continue;
    for (int a = 0; a < 360; a += 8) {
      float zx = cps[i].x + CP_RADIUS_M * cosf(a * DEG_TO_RAD);
      float zy = cps[i].y + CP_RADIUS_M * sinf(a * DEG_TO_RAD);
      int zr = ROW_OF(zx), zc = COL_OF(zy);
      if (zr >= 0 && zr < MAP_H && zc >= 0 && zc < MAP_W && grid[zr][zc] == ' ') grid[zr][zc] = ':';
    }
  }

  for (int i = 0; i < cpCount; i++) {
    if (isTurnPt[i]) continue;              // turn points are not shown
    int r = ROW_OF(cps[i].x), c = COL_OF(cps[i].y);
    char ch = (evacuating && cleared[i] && i != 0) ? 'x' : cpChar(i);
    if (r >= 0 && r < MAP_H && c >= 0 && c < MAP_W) grid[r][c] = ch;
  }

  int r = ROW_OF(posX), c = COL_OF(posY);
  if (r >= 0 && r < MAP_H && c >= 0 && c < MAP_W) {
    bool keepOrigin = !recording && !evacuating && grid[r][c] == 'O';   // show O after arrival
    if (!keepOrigin) grid[r][c] = headingArrow(navHeading());
  }

  #undef ROW_OF
  #undef COL_OF

  String border = "+";
  for (int i = 0; i < MAP_W; i++) border += '-';
  border += "+";

  sendMessage("");
  sendMessage("========= ROUTE MAP =========");
  sendMessage("(up = direction faced at start)");
  sendMessage(border);
  for (int i = 0; i < MAP_H; i++) sendMessage("|" + String(grid[i]) + "|");
  sendMessage(border);
  sendMessage("O=origin 1-9,A..=checkpoints");
  sendMessage(". path in  * path out  ^<>v you");
  sendMessage(": 1 m checkpoint zone" + String(evacuating ? "  x cleared" : ""));
  if (evacuating) sendMessage("+ route still to walk home");
  sendMessage("1 row=" + String(mPerRow, 2) + " m, 1 col=" + String(mPerCol, 2) +
              " m (1 tile=" + String(TILE_SIZE_M, 2) + " m)");
}

// =====================================================
// ROUTE GRAPH + SHORTEST PATH
// =====================================================
// Every checkpoint is a node. Walking straight from one checkpoint to the
// next adds an edge. Coming back to an old checkpoint (press LEFT there, or
// just walk past it) links you to it instead of creating a new one.
// Evacuation then runs Dijkstra's algorithm over the walked edges, so dead
// ends and detours you explored are skipped automatically - but you are
// never sent through a wall, because only walked legs are used.

float nodeDist(int a, int b) {
  float dx = cps[a].x - cps[b].x, dy = cps[a].y - cps[b].y;
  return sqrtf(dx * dx + dy * dy);
}

void resetGraph() {
  for (int i = 0; i < MAX_NODES; i++)
    for (int j = 0; j < MAX_NODES; j++) adj[i][j] = false;
  lastNode = 0;
  trailMark = 0;
  visitCount = 0;
  visitSeq[visitCount++] = 0;
}

// you are now at node k, having walked there from lastNode
void visitNode(int k) {
  if (k != lastNode) {
    adj[lastNode][k] = true;
    adj[k][lastNode] = true;
  }
  lastNode = k;
  trailMark = trailCount > 0 ? trailCount - 1 : 0;
  if (visitCount < MAX_VISITS && visitSeq[visitCount - 1] != k) visitSeq[visitCount++] = k;
}

// nearest checkpoint to (x, y) within radius, ignoring 'skip'; -1 if none
int nearestNode(float x, float y, float radius, int skip) {
  int best = -1;
  float bestD = radius;
  for (int k = 0; k < cpCount; k++) {
    if (k == skip) continue;
    float dx = cps[k].x - x, dy = cps[k].y - y;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < bestD) { bestD = d; best = k; }
  }
  return best;
}

// Did the trail since the last checkpoint pass an older checkpoint without
// a button press? Link those passes in the order they happened.
void scanForRevisits() {
  for (int i = trailMark + 1; i < trailCount; i++) {
    int k = nearestNode(trail[i].x, trail[i].y, AUTO_REVISIT_RADIUS_M, lastNode);
    if (k >= 0) {
      // only count it if we had actually left lastNode first
      float dx = trail[i].x - cps[lastNode].x, dy = trail[i].y - cps[lastNode].y;
      if (sqrtf(dx * dx + dy * dy) > AUTO_REVISIT_RADIUS_M) {
        visitNode(k);
        trailMark = i;
        sendMessage("Passed " + cpName(k) + " again - route linked");
      }
    }
  }
}

// Dijkstra from src to dst over walked legs. Returns number of nodes in
// path[] (src first, dst last) or 0 if unreachable.
int shortestPath(int src, int dst, int path[]) {
  float dist[MAX_NODES];
  int   prev[MAX_NODES];
  bool  done[MAX_NODES];

  for (int i = 0; i < cpCount; i++) {
    dist[i] = 1e9;
    prev[i] = -1;
    done[i] = false;
  }
  dist[src] = 0;

  for (int it = 0; it < cpCount; it++) {
    int u = -1;
    for (int i = 0; i < cpCount; i++)
      if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
    if (u < 0 || dist[u] >= 1e9) break;
    done[u] = true;
    if (u == dst) break;

    for (int v = 0; v < cpCount; v++) {
      if (!adj[u][v] || done[v]) continue;
      float alt = dist[u] + nodeDist(u, v);
      if (alt < dist[v]) { dist[v] = alt; prev[v] = u; }
    }
  }
  if (src != dst && prev[dst] < 0) return 0;

  int rev[MAX_NODES], n = 0;
  for (int v = dst; v >= 0 && n < MAX_NODES; v = prev[v]) {
    rev[n++] = v;
    if (v == src) break;
  }
  for (int i = 0; i < n; i++) path[i] = rev[n - 1 - i];
  return n;
}

// length of simply retracing every step back (for comparison)
float retraceLength() {
  float total = distTo(cps[visitSeq[visitCount - 1]].x, cps[visitSeq[visitCount - 1]].y);
  for (int i = visitCount - 1; i > 0; i--) total += nodeDist(visitSeq[i], visitSeq[i - 1]);
  return total;
}

void printGraph() {
  if (cpCount == 0) {
    sendMessage("No route recorded yet.");
    return;
  }
  sendMessage("");
  sendMessage("====== ROUTE GRAPH ======");
  sendMessage("Last checkpoint: " + cpName(lastNode));
  for (int a = 0; a < cpCount; a++) {
    String line = cpName(a) + " <-> ";
    bool any = false;
    for (int b = 0; b < cpCount; b++) {
      if (!adj[a][b]) continue;
      if (any) line += ", ";
      line += cpName(b) + " (" + String(nodeDist(a, b), 2) + "m)";
      any = true;
    }
    if (any) sendMessage(line);
  }
  sendMessage("=========================");
}

// Straighten the leg lastNode -> current position onto the corridor grid
// and remove the heading drift that bent it.
void snapLegToGrid() {
  if (!GRID_SNAP) return;

  float sx = cps[lastNode].x, sy = cps[lastNode].y;
  float dx = posX - sx, dy = posY - sy;
  float len = sqrtf(dx * dx + dy * dy);
  if (len < MIN_SNAP_LEG_M) return;

  float th = atan2f(dy, dx) * RAD_TO_DEG;
  float snapped = roundf(th / 90.0) * 90.0;
  float diff = wrap180(th - snapped);
  if (fabsf(diff) > SNAP_TOL_DEG) return;

  float sr = snapped * DEG_TO_RAD;
  posX = sx + len * cosf(sr);
  posY = sy + len * sinf(sr);
  yawDeg = wrap180(yawDeg - diff);      // drift removed from heading too

  // rotate this leg's breadcrumb trail so the map matches
  float c = cosf(-diff * DEG_TO_RAD), s = sinf(-diff * DEG_TO_RAD);
  for (int i = trailMark + 1; i < trailCount; i++) {
    float rx = trail[i].x - sx, ry = trail[i].y - sy;
    trail[i].x = sx + rx * c - ry * s;
    trail[i].y = sy + rx * s + ry * c;
  }

  if (fabsf(diff) >= 1.0)
    sendMessage("Leg straightened: " + String(fabsf(diff), 1) + " deg drift removed");
}

// =====================================================
// EVACUATION ROUTE + GUIDANCE  (corrected)
// =====================================================
// Why the old version got lost:
//  * It pointed at the checkpoint from the *estimated* position. Any drift
//    made the arrow swing wildly near a checkpoint and "arrival" (0.30 m
//    radius) could be missed completely, so it never moved on.
//  * Errors kept adding up from leg to leg.
// Fixes:
//  1. Leg following: each return leg uses the direction and length that
//     were recorded. Progress is measured ALONG the leg only, so sideways
//     drift and wobble cannot stop you arriving.
//  2. Re-anchoring: on reaching a checkpoint the position snaps onto it,
//     so drift never carries over to the next leg.
//  3. Manual confirm: LEFT button (or 'n') during evacuation = "I am at
//     the checkpoint now" -> snaps position and moves to the next leg.
//  4. Steady instructions with hysteresis (no LEFT/RIGHT flicker).
//  5. Smart obstacle filter for the single front sonar.

void buildEvacRoute() {
  evacLen = 0;
  evacIdx = 0;

  int path[MAX_NODES];
  int n = shortestPath(lastNode, 0, path);

  if (n == 0) {
    // safety fallback (should not happen): retrace visits in reverse
    for (int i = visitCount - 1; i >= 0; i--) path[n++] = visitSeq[i];
  }

  for (int i = 0; i < n; i++) {
    // skip the first checkpoint if we are already standing on it
    if (i == 0 && path[i] != 0 && n > 1 && distTo(cps[path[i]].x, cps[path[i]].y) < ARRIVE_RADIUS_M) continue;
    evacTargets[evacLen++] = path[i];
  }
  legStartX = posX;
  legStartY = posY;
}

EvacInfo computeEvacInfo() {
  EvacInfo e;
  e.cp = evacTargets[evacIdx];

  float tx = cps[e.cp].x, ty = cps[e.cp].y;
  float lx = tx - legStartX, ly = ty - legStartY;
  e.legLen = sqrtf(lx * lx + ly * ly);

  float ux = 1, uy = 0;
  if (e.legLen > 0.001) {
    ux = lx / e.legLen;
    uy = ly / e.legLen;
  }

  float rx = posX - legStartX, ry = posY - legStartY;
  e.progress  = rx * ux + ry * uy;          // along the leg
  e.crossLeft = -rx * uy + ry * ux;         // sideways (+ = left)
  e.remaining = e.legLen - e.progress;
  if (e.remaining < 0) e.remaining = 0;

  float legHeading = atan2f(uy, ux) * RAD_TO_DEG;

  // GRID MODE: every leg runs along a corridor, so the instruction is
  // exactly straight / 90 / 180 - no drift-based steering that would
  // ask for odd 30-40 deg turns.
  if (GRID_MODE) {
    e.desired = snap90(legHeading);
    e.turn = wrap180(e.desired - gridHeading);
    return e;
  }

  // gentle steering back onto the path, switched off near the checkpoint
  float corr = 0;
  if (e.remaining > 0.15) {
    corr = -atan2f(e.crossLeft, LOOKAHEAD_M) * RAD_TO_DEG;
    if (corr >  MAX_XTRACK_CORR_DEG) corr =  MAX_XTRACK_CORR_DEG;
    if (corr < -MAX_XTRACK_CORR_DEG) corr = -MAX_XTRACK_CORR_DEG;
  }

  e.desired = wrap180(legHeading + corr);
  e.turn = wrap180(e.desired - yawDeg);
  return e;
}

float remainingDistance() {
  if (evacLen == 0) return 0;
  EvacInfo e = computeEvacInfo();
  float total = approachCorner ? fmaxf(cornerAhead(), 0) + e.legLen : e.remaining;
  for (int i = evacIdx + 1; i < evacLen; i++) {
    Point a = cps[evacTargets[i - 1]];
    Point b = cps[evacTargets[i]];
    total += sqrtf((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
  }
  return total;
}

// instruction with hysteresis so it doesn't flicker
void updateInstruction(float turn) {
  float a = fabsf(turn);
  int dir = (turn > 0) ? 1 : 2;

  if (instrState == 0) {
    if (a > STRAIGHT_EXIT_DEG) instrState = (a >= 150) ? 3 : dir;
  } else if (instrState == 3) {
    if (a < STRAIGHT_ENTER_DEG) instrState = 0;
    else if (a < 130) instrState = dir;
  } else {
    if (a < STRAIGHT_ENTER_DEG) instrState = 0;
    else if (a >= 150) instrState = 3;
    else instrState = dir;
  }
}

String instructionText(float turn) {
  int a = (int)fabsf(turn);
  switch (instrState) {
    case 0:  return "^^^  GO STRAIGHT  ^^^";
    case 1:  return "<<<  TURN LEFT " + String(a) + " deg";
    case 2:  return "TURN RIGHT " + String(a) + " deg  >>>";
    default: return "vvv  TURN AROUND  vvv";
  }
}

String progressBar(float frac) {
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  int n = (int)lroundf(frac * 10);
  String s = "[";
  for (int i = 0; i < 10; i++) s += (i < n) ? '#' : '-';
  s += "] " + String((int)lroundf(frac * 100)) + "%";
  return s;
}

bool obstacleBlocksRoute(const EvacInfo &e) {
  if (distanceCM <= 0 || distanceCM > OBSTACLE_START_CM) return false;
  if (distanceCM <= OBST_IMMINENT_CM) return true;               // about to hit it
  if (obstHits < OBST_CONFIRM_READS) return false;               // one-off spike
  float facingErr = fabsf(wrap180(e.desired - navHeading()));
  if (facingErr > OBST_FACING_TOL_DEG) return false;             // sonar not facing the route
  if (distanceCM / 100.0 >= e.remaining - 0.05) return false;    // it's beyond the checkpoint
  return true;
}

String evacObstacleText() {
  if (distanceCM < 0) return "clear";
  String s = String(distanceCM / 100.0, 2) + " m ";
  if (distanceCM > OBSTACLE_START_CM) return s + "(clear)";
  if (!SMART_OBSTACLE_IN_EVAC) return s + "!! OBSTACLE !!";
  if (obstacleRelevant) return s + "BLOCKING ROUTE!";
  return s + "(not on route, ignored)";
}

void printPlan() {
  if (cpCount == 0) {
    sendMessage("No route recorded yet.");
    return;
  }
  if (!evacuating) buildEvacRoute();

  sendMessage("");
  sendMessage("====== EVACUATION PLAN ======");

  float x = posX, y = posY, h = navHeading();
  int stepNo = 1;
  if (approachCorner) {
    float ah = fmaxf(cornerAhead(), 0);
    sendMessage("1) GO STRAIGHT  ^");
    sendMessage("   walk " + String(ah, 2) + " m to the corner at " + cpName(lastClearedCp) + " (cleared)");
    x = cornerX; y = cornerY; h = approachHeading;
    stepNo = 2;
  }
  for (int i = evacIdx; i < evacLen; i++) {
    Point t = cps[evacTargets[i]];
    float dx = t.x - x, dy = t.y - y;
    float d = sqrtf(dx * dx + dy * dy);
    float bearing = atan2f(dy, dx) * RAD_TO_DEG;
    if (GRID_MODE) bearing = snap90(bearing);
    float turn = wrap180(bearing - h);

    sendMessage(String(stepNo++) + ") " + turnText(turn));
    sendMessage("   walk " + String(d, 2) + " m (" + tiles(d) + " tiles) -> " + cpName(evacTargets[i]));

    x = t.x; y = t.y; h = bearing;
  }
  sendMessage("Total: " + String(remainingDistance(), 2) + " m");

  String r = "Route: you";
  for (int i = evacIdx; i < evacLen; i++) r += " > " + cpName(evacTargets[i]);
  sendMessage(r);

  float retrace = retraceLength();
  float shortest = remainingDistance();
  if (evacIdx == 0 && retrace - shortest > 0.05) {
    sendMessage("SHORTEST PATH: saves " + String(retrace - shortest, 2) +
                " m vs retracing (" + String(retrace, 2) + " m)");
  }
  sendMessage("=============================");
}

void sendGuidance() {
  if (evacLen == 0) return;

  EvacInfo e = computeEvacInfo();
  bool turning = turningNow();
  float shown = approachCorner ? wrap180(approachHeading - navHeading()) : e.turn;
  if (!turning) updateInstruction(shown);

  sendMessage("");
  sendMessage(">>>> EVACUATION GUIDANCE <<<<");
  sendMessage("Step " + String(evacIdx + 1) + "/" + String(evacLen) + " : go to " + cpName(e.cp));
  if (turning) sendMessage("  ...turning...");
  else         sendMessage("  " + instructionText(shown));

  if (approachCorner) {
    String tw = fabsf(cornerTurn) >= 150 ? "TURN AROUND" : (cornerTurn > 0 ? "TURN LEFT" : "TURN RIGHT");
    if (holdAnnounced) {
      sendMessage("  KEEP GOING: corner not reached yet");
    } else {
      sendMessage("  then " + tw + " at the corner in " + String(fmaxf(cornerAhead(), 0), 2) + " m");
    }
  } else {
    float toCp = distTo(cps[e.cp].x, cps[e.cp].y);
    sendMessage("Leg: " + String(e.remaining, 2) + " m left of " + String(e.legLen, 2) + " m");
    sendMessage("     " + progressBar(e.legLen > 0.01 ? e.progress / e.legLen : 1));
    sendMessage("1 m zone of " + cpName(e.cp) + " in " + String(fmaxf(toCp - CP_RADIUS_M, 0), 2) + " m");
  }
  sendMessage("To exit: " + String(remainingDistance(), 2) + " m");
  sendMessage("Checkpoints left: " + String(checkpointsLeft()));

  if (fabsf(e.crossLeft) > 0.08) {
    sendMessage("Drift: " + String(fabsf(e.crossLeft), 2) + " m " +
                (e.crossLeft > 0 ? "left" : "right") + " of path");
  }

  if (motionConfirmed && e.progress < progressAtLastPrint - 0.10) {
    sendMessage("!! MOVING AWAY FROM " + cpName(e.cp) + " !!");
  }

  sendMessage("Obstacle: " + evacObstacleText());
  if (obstacleRelevant) sendMessage("Sweep device L/R to find a gap");
  sendMessage("Sonar: " + sonarLine());

  String sw = sideWarnText();
  if (sw.length() > 0) sendMessage("!! " + sw + " !!");

  if (watchSide >= 0) {
    String side = sonars[watchSide].name;
    if (wallSeen) sendMessage(side + " sonar: watching for the corner opening");
    else          sendMessage("Turn " + side + " ahead");
  }

  sendMessage("Jitter ignored: " + String(ignoredMovements));
  if (!sensorResponding) sendMessage("WARNING: motion sensor lost!");
  sendMessage(approachCorner ? "At the corner? press LEFT" : "At checkpoint? press LEFT");
  sendMessage("==============================");

  progressAtLastPrint = e.progress;
  lastPrintedInstr = instrState;
  lastGuidanceMs = millis();
}

// ---------- side-opening detection ----------
// At the end of a leg where the route turns LEFT, the left wall must end
// (the left sonar suddenly sees far away / nothing). That moment marks the
// corner precisely, whatever the step count says.

int turnSideAtTarget() {
  if (evacIdx + 1 >= evacLen) return -1;
  int a = evacTargets[evacIdx];
  int b = evacTargets[evacIdx + 1];
  float cur = atan2f(cps[a].y - legStartY, cps[a].x - legStartX) * RAD_TO_DEG;
  float nxt = atan2f(cps[b].y - cps[a].y, cps[b].x - cps[a].x) * RAD_TO_DEG;
  float t = wrap180(nxt - cur);
  if (t > 45 && t < 135) return S_LEFT;
  if (t < -45 && t > -135) return S_RIGHT;
  return -1;
}

void setupLegWatch() {
  watchSide = SIDE_OPENING_ARRIVAL ? turnSideAtTarget() : -1;
  wallSeen = false;
  wallReads = 0;
  openReads = 0;
  wallRef = 0;
  openingFound = false;
  holdAnnounced = false;
  if (watchSide >= 0) watchSeq = sonars[watchSide].seq;
}

void updateOpeningWatch(float progressFrac) {
  if (watchSide < 0 || openingFound) return;
  Sonar &sn = sonars[watchSide];
  if (sn.seq == watchSeq) return;     // no new reading yet
  watchSeq = sn.seq;

  float c = sn.lastRaw;   // raw: no filter delay (2 reads in a row still required)
  bool open = wallSeen && (c < 0 || c >= OPEN_MIN_CM || c >= wallRef + OPEN_JUMP_CM);

  if (open) {
    openReads++;
  } else if (c > 0 && c <= WALL_MAX_CM) {
    wallReads++;
    wallRef = (wallReads == 1) ? c : wallRef + 0.3 * (c - wallRef);
    if (wallReads >= 2) wallSeen = true;
    openReads = 0;
  }

  if (wallSeen && openReads >= 2 && progressFrac >= OPENING_FROM_FRAC) {
    openingFound = true;
  }
}

void resetEvacFilters() {
  motionPending = motionConfirmed = motionCredit = false;
  obstHits = 0;
  obstacleRelevant = false;
  instrState = 0;
  lastPrintedInstr = -1;
}

void startEvacuation() {
  if (cpCount == 0) {
    sendMessage("Nothing recorded. Press LEFT button to start recording first.");
    return;
  }

  bool resuming = evacResumable && evacLen > 0 && evacIdx < evacLen;

  recording = false;
  tracking = true;
  refreshGyroBias();          // only if the device is resting
  if (GRID_MODE) {            // start exactly on the corridor direction
    gridHeading = snap90(yawDeg);
    yawDeg = gridHeading;
    turnActive = false;
  }
  cornerPending = false;
  evacuating = true;
  resetEvacFilters();

  if (resuming) {
    if (!approachCorner) {    // continue the same step from where we are
      legStartX = posX;
      legStartY = posY;
    }
    sendMessage("");
    sendMessage("!!! EVACUATION RESUMED !!!");
  } else {
    scanForRevisits();        // walked past an old checkpoint? link it first
    for (int i = 0; i < MAX_NODES; i++) cleared[i] = false;
    approachCorner = false;
    buildEvacRoute();
    evacStartMs = millis();
    autoArrivals = manualArrivals = 0;
    openingArrivals = 0;
    ignoredMovements = 0;
    driftCorrected = 0;
    sendMessage("");
    sendMessage("!!! EVACUATION STARTED !!!");
    sendMessage("Checkpoints: " + String(manualCount));
  }
  evacResumable = false;
  if (!approachCorner) setupLegWatch();
  addTrailPoint(true);
  startAlarm(2);

  EvacInfo e = computeEvacInfo();
  progressAtLastPrint = e.progress;

  printPlan();
  printMap();
  sendGuidance();
  lastReportMs = millis();
}

void finishEvacuation() {
  evacuating = false;
  evacResumable = false;
  obstacleRelevant = false;

  unsigned long secs = (millis() - evacStartMs) / 1000;

  sendMessage("");
  sendMessage("*******************************");
  sendMessage("*** ORIGIN REACHED - YOU ARE OUT ***");
  sendMessage("*******************************");
  sendMessage("Time taken: " + String(secs) + " s");
  sendMessage("Checkpoints reached: " + String(autoArrivals) + " auto, " +
              String(manualArrivals) + " confirmed");
  sendMessage("Corners found by side sonar: " + String(openingArrivals));
  sendMessage("Drift corrected: " + String(driftCorrected, 2) + " m");
  sendMessage("Jitter ignored: " + String(ignoredMovements));
  printMap();
  startAlarm(3);
}

void cancelEvacuation() {
  evacuating = false;
  evacResumable = true;
  obstacleRelevant = false;
  alertCM = -1;
  if (alarmMode == 1) startAlarm(0);
  sendMessage("=== EVACUATION CANCELLED ===");
  sendMessage("Press RIGHT again to resume guidance.");
  startAlarm(3);
}

// ---------- checkpoint zones ----------
// A checkpoint counts as reached the moment you are inside its 1 m circle.
// Because that can be up to 1 m BEFORE the real corner, the guidance then
// says "go straight, then turn at the corner in x m" until the corner is
// really reached (side opening, you turn, distance, or LEFT button).

// metres still to walk to the pending corner, along the corridor you are in
float cornerAhead() {
  float a = approachHeading * DEG_TO_RAD;
  return (cornerX - posX) * cosf(a) + (cornerY - posY) * sinf(a);
}

void resolveCorner(bool snap, const String &why) {
  if (snap) {
    float err = distTo(cornerX, cornerY);
    driftCorrected += err;
    posX = cornerX;
    posY = cornerY;
    velX = velY = 0;
    addTrailPoint(true);
    if (why.length() > 0) {
      sendMessage("--- At the corner (" + why + "), position fixed " + String(err, 2) + " m ---");
    }
  }
  approachCorner = false;
  holdAnnounced = false;
  setupLegWatch();            // now watch for the turn at the end of the new leg
  instrState = 0;
  lastPrintedInstr = -1;
  progressAtLastPrint = computeEvacInfo().progress;
  sendGuidance();
  lastReportMs = millis();
}

void clearCheckpoint(bool manual, const String &why) {
  int cp = evacTargets[evacIdx];
  bool turnPt = isTurnPt[cp];
  cleared[cp] = true;
  if (!turnPt) {
    if (manual) manualArrivals++;
    else autoArrivals++;
  }

  if (evacIdx >= evacLen - 1) {   // that was the ORIGIN
    finishEvacuation();
    return;
  }

  // direction of the corridor we were in, and of the next one
  float lx = cps[cp].x - legStartX, ly = cps[cp].y - legStartY;
  float appr = (lx * lx + ly * ly > 0.0025) ? atan2f(ly, lx) * RAD_TO_DEG : navHeading();
  int nxt = evacTargets[evacIdx + 1];
  float next = atan2f(cps[nxt].y - cps[cp].y, cps[nxt].x - cps[cp].x) * RAD_TO_DEG;
  if (GRID_MODE) {
    appr = snap90(appr);
    next = snap90(next);
  }
  approachHeading = appr;
  cornerTurn = wrap180(next - appr);
  cornerX = cps[cp].x;
  cornerY = cps[cp].y;
  lastClearedCp = cp;

  if (!turnPt) {                  // hidden turn points: no beep, no message
    sendMessage("");
    sendMessage("*** " + cpName(cp) + " REACHED (" + why + ") - checkpoint removed ***");
    sendMessage("Checkpoints left: " + String(checkpointsLeft()));
    startAlarm(5);                // double beep = checkpoint reached
  }

  evacIdx++;
  legStartX = cornerX;            // next leg runs from that checkpoint
  legStartY = cornerY;
  instrState = 0;
  holdAnnounced = false;

  bool hasTurn = fabsf(cornerTurn) > 20;
  approachCorner = hasTurn && cornerAhead() > CORNER_NOW_M;
  if (!approachCorner) {
    resolveCorner(false, "");
    return;
  }
  sendGuidance();
  lastReportMs = millis();
}

// LEFT button during evacuation: "I am at the checkpoint / corner now"
void confirmCheckpoint() {
  if (!evacuating || evacLen == 0) return;

  if (approachCorner) {
    resolveCorner(true, "confirmed with LEFT");
    return;
  }

  int cp = evacTargets[evacIdx];
  float err = distTo(cps[cp].x, cps[cp].y);
  driftCorrected += err;
  posX = cps[cp].x;
  posY = cps[cp].y;
  velX = velY = 0;
  addTrailPoint(true);
  clearCheckpoint(true, "confirmed with LEFT");
}

void updateEvacuation() {
  if (evacLen == 0) return;

  EvacInfo e = computeEvacInfo();
  EvacInfo ob = e;                // what the obstacle filter compares against

  if (approachCorner) {
    // ---- checkpoint already cleared: walk up to the corner, then turn ----
    updateOpeningWatch(1.0);
    float ahead = cornerAhead();
    bool turnedOnto = fabsf(wrap180(navHeading() - e.desired)) < 20 && !turningNow();

    if (openingFound) {
      openingArrivals++;
      resolveCorner(true, String(sonars[watchSide].name) + " opening found");
      return;
    }
    if (turnedOnto) {             // you turned into the next corridor
      resolveCorner(true, "you turned");
      return;
    }
    if (ahead <= CORNER_NOW_M) {
      bool wallStill = watchSide >= 0 && wallSeen && openReads == 0 &&
                       sonars[watchSide].lastRaw > 0 && sonars[watchSide].lastRaw <= WALL_MAX_CM;
      if (wallStill && ahead > -CORNER_OVERSHOOT_M) {
        if (!holdAnnounced) {     // wall still beside you: corner not here yet
          holdAnnounced = true;
          sendGuidance();
          lastReportMs = millis();
        }
      } else {
        resolveCorner(false, "");
        return;
      }
    }
    ob.desired = approachHeading;
    ob.remaining = fmaxf(ahead, 0);
  } else {
    // ---- walking towards the next checkpoint ----
    updateOpeningWatch(e.legLen > 0.01 ? e.progress / e.legLen : 1.0);
    bool inCircle = distTo(cps[e.cp].x, cps[e.cp].y) <= CP_RADIUS_M;
    bool endOfLeg = (e.legLen < 0.05) || (e.progress >= e.legLen - ARRIVE_TOL_M);

    if (openingFound && !inCircle) {
      // the side wall ended before the circle: we are really at the corner
      float err = distTo(cps[e.cp].x, cps[e.cp].y);
      driftCorrected += err;
      posX = cps[e.cp].x;
      posY = cps[e.cp].y;
      addTrailPoint(true);
      openingArrivals++;
      clearCheckpoint(false, String(sonars[watchSide].name) + " sonar found the corner");
      return;
    }
    if (inCircle || endOfLeg) {
      clearCheckpoint(false, inCircle ? "inside its 1 m circle" : "end of leg");
      return;
    }
  }

  // ---- smart obstacle filter ----
  if (SMART_OBSTACLE_IN_EVAC) {
    bool was = obstacleRelevant;
    obstacleRelevant = obstacleBlocksRoute(ob);
    updateAlerts(obstacleRelevant);

    if (obstacleRelevant && !was && millis() - lastGuidanceMs >= MIN_GUIDANCE_GAP_MS) {
      sendGuidance();
      lastReportMs = millis();
    }
  } else {
    updateAlerts(sonars[S_FRONT].hits >= ALERT_CONFIRM_READS);
  }

  // ---- re-print immediately when the instruction changes ----
  // (not in the middle of a turn: the heading passes through other
  //  directions while you turn, which would flash wrong instructions)
  if (turningNow()) return;
  updateInstruction(approachCorner ? wrap180(approachHeading - navHeading()) : e.turn);
  if (instrState != lastPrintedInstr && millis() - lastGuidanceMs >= MIN_GUIDANCE_GAP_MS) {
    sendGuidance();
    lastReportMs = millis();
  }
}

// =====================================================
// RECORDING
// =====================================================

void startRecording() {
  if (sensorResponding) calibrateIMU(100);   // fresh gyro bias at the start point

  posX = posY = 0;
  velX = velY = 0;
  yawDeg = 0;
  gridHeading = 0;
  turnActive = false;
  cornerPending = false;
  pendingStep = false;
  stepFallback = false;
  stepCount = 0;

  cps[0].x = 0;
  cps[0].y = 0;
  cpCount = 1;
  manualCount = 0;
  for (int i = 0; i < MAX_NODES; i++) {
    isTurnPt[i] = false;
    cpLabel[i] = 0;
  }

  trailCount = 0;
  recording = true;
  evacuating = false;
  evacResumable = false;   // a new recording replaces any paused evacuation
  tracking = true;
  addTrailPoint(true);
  resetGraph();
  for (int i = 0; i < MAX_NODES; i++) cleared[i] = false;
  approachCorner = false;

  sendMessage("");
  sendMessage("=== RECORDING STARTED ===");
  sendMessage("This spot is the ORIGIN (exit).");
  sendMessage("Press LEFT to place a checkpoint (1 m zone).");
  sendMessage("Turns are remembered automatically for the way back.");
  startAlarm(4);
}

void saveCheckpoint() {
  addCheckpoint(false);
}

// isAuto = a turn detected by the gyro -> hidden TURN POINT (not a checkpoint)
// otherwise = LEFT button -> numbered checkpoint with a 1 m zone
void addCheckpoint(bool isAuto) {
  float fromLast = distTo(cps[lastNode].x, cps[lastNode].y);

  // a turn right next to the last point is the same place
  if (isAuto && fromLast < MIN_CORNER_LEG_M) return;

  addTrailPoint(true);

  // LEFT pressed at (or just after) a turn point: that turn becomes the checkpoint
  if (!isAuto && lastNode != 0 && isTurnPt[lastNode] && fromLast < MERGE_RADIUS_M) {
    promoteToCheckpoint(lastNode, fromLast);
    return;
  }

  // 1) pressed twice on the same spot -> ignore
  if (fromLast < DUPLICATE_RADIUS_M) {
    if (!isAuto) {
      sendMessage("Already at " + cpName(lastNode) + ".");
      startAlarm(4);
    }
    return;
  }

  // 2) walked past older points on the way here? link them
  int before = lastNode;
  scanForRevisits();
  bool justLinked = (lastNode != before);

  // 3) back at an existing point? link to it (nothing is removed)
  int k = nearestNode(posX, posY, MERGE_RADIUS_M, justLinked ? -1 : lastNode);
  if (k >= 0) {
    if (!isAuto && k != 0 && isTurnPt[k]) {   // LEFT at an old turn: make it a checkpoint
      visitNode(k);
      promoteToCheckpoint(k, distTo(cps[k].x, cps[k].y));
      return;
    }
    float err = distTo(cps[k].x, cps[k].y);
    posX = cps[k].x;
    posY = cps[k].y;
    velX = velY = 0;
    addTrailPoint(true);
    visitNode(k);

    if (!isAuto) {
      sendMessage("");
      sendMessage("Back at " + cpName(k) + " - route linked (no new checkpoint), drift fixed " +
                  String(err, 2) + " m");
      startAlarm(5);
      printMap();
    }
    return;
  }

  // 4) new point
  if (cpCount >= MAX_CHECKPOINTS + 1) {
    if (!isAuto) sendMessage("Maximum checkpoints reached.");
    return;
  }

  if (GRID_MODE) straightenLegGrid();   // a straight corridor is saved dead straight
  else snapLegToGrid();
  addTrailPoint(true);

  int idx = cpCount;
  cps[idx].x = posX;
  cps[idx].y = posY;
  isTurnPt[idx] = isAuto;
  cpLabel[idx] = isAuto ? 0 : ++manualCount;
  cpCount++;
  visitNode(idx);

  if (isAuto) return;                   // turn points are silent

  sendMessage("");
  sendMessage("Checkpoint " + String(cpLabel[idx]) + " placed at X " + String(posX, 2) +
              " m, Y " + String(posY, 2) + " m (" + tiles(posX) + ", " + tiles(posY) +
              " tiles) - 1 m zone set");
  startAlarm(4);
  printMap();
}

// a hidden turn point becomes a numbered checkpoint (you pressed LEFT there)
void promoteToCheckpoint(int k, float err) {
  posX = cps[k].x;
  posY = cps[k].y;
  velX = velY = 0;
  addTrailPoint(true);
  isTurnPt[k] = false;
  cpLabel[k] = ++manualCount;

  sendMessage("");
  sendMessage("Checkpoint " + String(cpLabel[k]) + " placed at the turn (X " + String(posX, 2) +
              " m, Y " + String(posY, 2) + " m) - 1 m zone set");
  startAlarm(4);
  printMap();
}

// GRID MODE: a leg between two checkpoints is one straight corridor.
// Small sideways jogs (a step taken just before or after a turn, a wobble)
// are removed, so the saved leg and the map line are perfectly straight.
void straightenLegGrid() {
  float sx = cps[lastNode].x, sy = cps[lastNode].y;
  float dx = posX - sx, dy = posY - sy;
  float ax = fabsf(dx), ay = fabsf(dy);
  float major = fmaxf(ax, ay), minor = fminf(ax, ay);

  if (major < 0.05 || minor < 0.01) return;          // already straight
  if (minor > STRAIGHTEN_MAX_RATIO * major) return;  // genuinely two directions: leave it

  bool alongX = (ax >= ay);
  if (alongX) posY = sy;
  else        posX = sx;

  for (int i = trailMark; i < trailCount; i++) {     // straighten the map line too
    if (alongX) trail[i].y = sy;
    else        trail[i].x = sx;
  }
  sendMessage("Leg straightened (" + String(minor, 2) + " m sideways jog removed)");
}

void handleRecordPress() {
  if (calMode == 2 || calMode == 3) {   // walk calibration start/stop
    walkCalCommand();
    return;
  }
  if (evacuating) {
    // during evacuation LEFT = "I am at the checkpoint now"
    confirmCheckpoint();
    return;
  }
  if (!recording) startRecording();
  else saveCheckpoint();
}

void handleEvacPress() {
  if (calMode != 0) {
    calMode = 0;
    sendMessage("Calibration cancelled.");
    startAlarm(3);
    return;
  }
  if (!evacuating) startEvacuation();
  else cancelEvacuation();
}

// =====================================================
// TELEMETRY
// =====================================================

String statusText() {
  if (evacuating) return "EVACUATION";
  if (recording)  return "RECORDING";
  return "READY";
}

void sendTelemetry() {
  sendMessage("");
  sendMessage("=== FIREFIGHTER NAVIGATION ===");
  sendMessage("Status: " + statusText());
  sendMessage("Distance: " + obstacleText());
  if (distanceCM > 0 && distanceCM <= OBSTACLE_START_CM) {
    sendMessage("WARNING: OBSTACLE DETECTED!");
  }
  sendMessage("Checkpoints: " + String(manualCount));

  sendMessage("Sonar: " + sonarLine());
  String sw = sideWarnText();
  if (sw.length() > 0) sendMessage("!! " + sw + " !!");

  if (tracking) {
    sendMessage("Position: X " + String(posX, 2) + " m, Y " + String(posY, 2) + " m");
    sendMessage("          (" + tiles(posX) + ", " + tiles(posY) + ") tiles");
  }
  sendMessage("Heading: " + headingText(navHeading()) + (GRID_MODE ? " [grid]" : ""));
  sendMessage(String("Moving: ") + (moving ? "YES" : "no") +
              "  Steps: " + String(stepCount) + (stepFallback ? " (time)" : ""));

  if (!sensorResponding) {
    sendMessage("Motion sensor data unavailable.");
  } else if (verbose) {
    sendMessage("Accel m/s^2: " + String(fAcc[0], 2) + ", " + String(fAcc[1], 2) + ", " + String(fAcc[2], 2));
    sendMessage("Gyro deg/s: " + String(fGyr[0], 2) + ", " + String(fGyr[1], 2) + ", " + String(fGyr[2], 2));
    sendMessage("Motion energy: " + String(motionEnergy, 2));
    sendMessage("Raw yaw: " + String(yawDeg, 1) + " deg  Bounce: " + String(vertF, 2));
  }
  sendMessage("==============================");
}

// =====================================================
// COMMANDS (Bluetooth terminal or Serial Monitor)
// =====================================================

// =====================================================
// CALIBRATION (saved in flash, survives power-off)
// =====================================================

String distModeName() {
  if (distanceMode == DIST_MODE_STEPS) return "STEPS";
  if (distanceMode == DIST_MODE_TIME)  return "TIME";
  return "IMU";
}

void saveCalibration() {
  prefs.begin("ffnav", false);
  prefs.putFloat("gscale", gyroScale);
  prefs.putFloat("speed", WALK_SPEED_MPS);
  prefs.putFloat("step", STEP_LENGTH_M);
  prefs.end();
}

void loadCalibration() {
  prefs.begin("ffnav", false);
  gyroScale      = prefs.getFloat("gscale", 1.0);
  WALK_SPEED_MPS = prefs.getFloat("speed", WALK_SPEED_MPS);
  STEP_LENGTH_M  = prefs.getFloat("step", STEP_LENGTH_M);
  prefs.end();

  if (gyroScale < 0.5 || gyroScale > 2.0)          gyroScale = 1.0;
  if (WALK_SPEED_MPS < 0.05 || WALK_SPEED_MPS > 3) WALK_SPEED_MPS = 0.40;
  if (STEP_LENGTH_M < 0.15 || STEP_LENGTH_M > 1.5) STEP_LENGTH_M = 0.60;
}

// 'k': measures how many degrees the gyro reports for one real full turn
void gyroCalCommand() {
  if (recording || evacuating || calMode == 2 || calMode == 3) {
    sendMessage("Finish recording / evacuation / walk calibration first.");
    return;
  }

  if (calMode == 0) {
    calMode = 1;
    calYaw = 0;
    sendMessage("");
    sendMessage("=== GYRO CALIBRATION ===");
    sendMessage("1) Line the device up with a table edge or tile line");
    sendMessage("2) Rotate it ONE full turn (360 deg), either way");
    sendMessage("3) Line it up again exactly, then send k");
    startAlarm(4);
    return;
  }

  // second 'k': finish
  calMode = 0;
  float measured = fabsf(calYaw);
  if (measured < 200 || measured > 600) {
    sendMessage("Measured " + String(measured, 0) + " deg - not a full turn. Send k to retry.");
    startAlarm(3);
    return;
  }

  float old = gyroScale;
  gyroScale = gyroScale * 360.0 / measured;
  if (gyroScale < 0.5) gyroScale = 0.5;
  if (gyroScale > 2.0) gyroScale = 2.0;
  saveCalibration();

  sendMessage("Gyro read " + String(measured, 1) + " deg for a real 360.");
  sendMessage("Gyro scale " + String(old, 3) + " -> " + String(gyroScale, 3) + " (saved)");
  startAlarm(5);
}

// 'w' (or LEFT button): walk exactly CAL_TILES tiles to learn
// your walking speed and step length
void walkCalCommand() {
  if (recording || evacuating || calMode == 1) {
    sendMessage("Finish recording / evacuation / gyro calibration first.");
    return;
  }

  float dist = CAL_TILES * TILE_SIZE_M;

  if (calMode == 0) {
    calMode = 2;
    sendMessage("");
    sendMessage("=== WALK CALIBRATION ===");
    sendMessage("Stand on a tile line facing straight ahead.");
    sendMessage("Press LEFT (or send w) to START, walk exactly " + String(CAL_TILES) +
                " tiles (" + String(dist, 2) + " m) at normal pace,");
    sendMessage("stop, then press LEFT (or send w) to FINISH.");
    sendMessage("RIGHT cancels.");
    return;
  }

  if (calMode == 2) {
    calMode = 3;
    calMoveTime = 0;
    calSteps = 0;
    motionPending = motionConfirmed = motionCredit = false;
    sendMessage(">>> GO - walk now <<<");
    startAlarm(4);
    return;
  }

  // calMode == 3: finish
  calMode = 0;
  if (calMoveTime < 1.0) {
    sendMessage("No walking detected (" + String(calMoveTime, 1) + " s). Cancelled.");
    startAlarm(3);
    return;
  }

  WALK_SPEED_MPS = dist / calMoveTime;
  if (WALK_SPEED_MPS < 0.1) WALK_SPEED_MPS = 0.1;
  if (WALK_SPEED_MPS > 2.5) WALK_SPEED_MPS = 2.5;

  sendMessage("Moving time: " + String(calMoveTime, 1) + " s -> speed " +
              String(WALK_SPEED_MPS, 2) + " m/s");

  if (calSteps >= 3) {
    STEP_LENGTH_M = dist / calSteps;
    if (STEP_LENGTH_M < 0.15) STEP_LENGTH_M = 0.15;
    if (STEP_LENGTH_M > 1.5)  STEP_LENGTH_M = 1.5;
    sendMessage("Steps: " + String(calSteps) + " -> step length " +
                String(STEP_LENGTH_M, 2) + " m");
  } else {
    sendMessage("Only " + String(calSteps) + " steps seen: STEPS mode will use time.");
  }
  saveCalibration();
  sendMessage("Saved.");
  startAlarm(5);
}

void printHelp() {
  sendMessage("");
  sendMessage("LEFT : start recording / save checkpoint");
  sendMessage("RIGHT: start / cancel evacuation");
  sendMessage("LEFT during evacuation: confirm checkpoint");
  sendMessage("POWER: double-click = switch off");
  sendMessage("m=map p=plan s=status c=calibrate");
  sendMessage("d=distance mode v=verbose h=help");
  sendMessage("n=confirm checkpoint (evacuation)");
  sendMessage("g=route graph (shortest-path links)");
  sendMessage("o=sonars k=gyro cal w=walk cal r=reset cal");
  sendMessage(String("Distance mode: ") + distModeName());
  sendMessage("Walk speed: " + String(WALK_SPEED_MPS, 2) + " m/s");
  sendMessage("Step length: " + String(STEP_LENGTH_M, 2) + " m");
  sendMessage("Gyro scale: " + String(gyroScale, 3));
  sendMessage(String("Heading: ") + (GRID_MODE ? "GRID (0/90/180/270)" : "free"));
}

void processCommand(char ch) {
  switch (tolower(ch)) {
    case 'm': printMap(); break;
    case 'p': printPlan(); break;
    case 's': sendTelemetry(); break;
    case 'h': printHelp(); break;

    case 'g': printGraph(); break;
    case 'o': sendMessage("Sonar: " + sonarLine()); break;
    case 'k': gyroCalCommand(); break;
    case 'w': walkCalCommand(); break;

    case 'r':
      if (recording || evacuating || calMode != 0) {
        sendMessage("Not now.");
      } else {
        gyroScale = 1.0;
        WALK_SPEED_MPS = 0.40;
        STEP_LENGTH_M = 0.60;
        saveCalibration();
        sendMessage("Calibration reset to defaults.");
      }
      break;

    case 'n':
      if (evacuating) confirmCheckpoint();
      else sendMessage("'n' works only during evacuation.");
      break;

    case 'c':
      if (recording || evacuating) {
        sendMessage("Can't recalibrate while recording/evacuating.");
      } else {
        calibrateIMU(200);
      }
      break;

    case 'd':
      if (distanceMode == DIST_MODE_STEPS)     distanceMode = DIST_MODE_TIME;
      else if (distanceMode == DIST_MODE_TIME) distanceMode = DIST_MODE_IMU;
      else                                     distanceMode = DIST_MODE_STEPS;
      velX = velY = 0;
      sendMessage(String("Distance mode: ") + distModeName());
      break;

    case 'v':
      verbose = !verbose;
      sendMessage(String("Verbose: ") + (verbose ? "ON" : "OFF"));
      break;

    default:
      break;   // ignore newlines etc.
  }
}

void handleCommands() {
  while (Serial.available())   processCommand((char)Serial.read());
  while (SerialBT.available()) processCommand((char)SerialBT.read());
}

// =====================================================
// POWER BUTTON (soft on/off with deep sleep)
// =====================================================
// OFF = ESP32 deep sleep: Bluetooth, sensors and logic stop and it draws
// very little. A single press on GPIO 32 wakes it (= switch ON).
// Note: the recorded route is cleared when switched off.

void enterDeepSleep() {
  digitalWrite(BUZZER_PIN, LOW);
  gpio_hold_en((gpio_num_t)BUZZER_PIN);     // keep buzzer silent while asleep
  gpio_deep_sleep_hold_en();
  for (int i = 0; i < 3; i++) digitalWrite(sonars[i].trig, LOW);

  Serial.flush();
  rtc_gpio_pullup_en((gpio_num_t)POWER_BUTTON);
  rtc_gpio_pulldown_dis((gpio_num_t)POWER_BUTTON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)POWER_BUTTON, 0);   // wake on press
  esp_deep_sleep_start();
}

void powerOff() {
  sendMessage("");
  sendMessage("=== SWITCHING OFF ===");
  sendMessage("Press POWER once to switch on again.");

  setBuzzer(true);            // long tone = off
  delay(600);
  setBuzzer(false);

  // wait until the button is released, otherwise it wakes straight away
  while (digitalRead(POWER_BUTTON) == LOW) delay(10);
  delay(80);
  enterDeepSleep();
}

void handlePowerButton() {
  unsigned long now = millis();

  if (buttonPressed(powerSwitch)) {
    if (powerFirstClick && now - powerFirstMs <= DOUBLE_CLICK_MS) {
      powerFirstClick = false;
      powerOff();
      return;
    }
    powerFirstClick = true;
    powerFirstMs = now;
  }

  if (powerFirstClick && now - powerFirstMs > DOUBLE_CLICK_MS) {
    powerFirstClick = false;
    sendMessage("Power: already ON (double-click to switch off)");
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);

  // ---- power button: decide whether to switch on ----
  gpio_hold_dis((gpio_num_t)BUZZER_PIN);
  rtc_gpio_deinit((gpio_num_t)POWER_BUTTON);  // back to a normal input after sleep
  pinMode(POWER_BUTTON, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  bool wokenByButton = (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0);
  if (START_IN_STANDBY && !wokenByButton) {
    Serial.println("OFF (standby). Press the POWER button once to switch on.");
    delay(100);
    enterDeepSleep();
  }

  // the click that woke us must not count as the first of a double-click
  powerSwitch.rawState = powerSwitch.stableState = digitalRead(POWER_BUTTON);

  for (int i = 0; i < 3; i++) {
    pinMode(sonars[i].trig, OUTPUT);
    pinMode(sonars[i].echo, INPUT);
    digitalWrite(sonars[i].trig, LOW);
  }
  pinMode(RECORD_BUTTON, INPUT_PULLUP);
  pinMode(EVAC_BUTTON, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  if (!SerialBT.begin(BT_NAME)) {
    Serial.println("Bluetooth initialization failed.");
    while (true) delay(1000);
  }
  sendMessage("Bluetooth started: Firefighter_Nav");

  loadCalibration();

  initializeMotionSensor();
  if (sensorResponding) calibrateIMU(200);

  sendMessage("=== SYSTEM ON - READY ===");
  printHelp();
  startAlarm(6);              // power-on beep

  lastImuUs = micros();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  handlePowerButton();
  if (buttonPressed(recordSwitch)) handleRecordPress();
  if (buttonPressed(evacSwitch))   handleEvacPress();

  handleCommands();
  updateIMU();

  // a turn was detected while recording -> corner checkpoint
  if (cornerPending) {
    cornerPending = false;
    if (recording) addCheckpoint(true);
  }

  updateSonar();

  if (evacuating) updateEvacuation();

  updateBuzzer();

  if (millis() - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = millis();
    if (evacuating) sendGuidance();
    else sendTelemetry();
  }
}
