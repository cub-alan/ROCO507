/*
  Vertical-farm harvester - ZERO, RECENTRE, then SCAN FOR TOMATOES (interruptible, resumes where it left off)
  ESP32 WROOM + 3x DRV8825 + PCA9685 + 2x MG996R + 3 limit switches
  + camera board (XIAO ESP32S3 Sense running harvester_vision or harvester_vision_web) on a serial wire.

  This is arm_zero (same zeroing, limits, recentring, jog commands and settings) with a scan pattern added.
  No stepper library: STEP and DIR pulses are made directly in this sketch. Servos: Adafruit PWM Servo Driver.
  Put this file in a folder called arm_scan.

  THE SCAN PATTERN (after zeroing and recentring, if SCAN_AFTER_ZERO = true, or type scan)
    At each height in SCAN_LEVELS_MM the arm visits each pose in VIEWS (as supplied: look RIGHT, then LEFT;
    J1, J2 and the wrist move together so the camera on the wrist faces each side in turn),
    stopping at each for DWELL_MS so the camera can look. Then Z moves up to the next height and it does the
    same, the other way round (right, then left), so it never swings across for nothing. After the top height
    it goes back to the start and repeats (SCAN_LOOP), or stops.
    The camera is watched the whole time, while moving and while stopped.

  WHEN A TOMATO IS SEEN
    1. The move slows to a stop (or the pause ends) and the arm stays still while the camera checks again
       (CONFIRM_FRAMES in a row). A false alarm is ignored for FALSE_ALARM_HOLDOFF_MS and the scan carries on.
    2. pickTomato() runs. FOR NOW IT IS A PLACEHOLDER: it reports what the camera sees and waits a moment.
       The real pick (centre on the fruit, approach, cut, drop) goes in there later.
    3. The arm goes back to exactly where it was stopped, then carries on with the pattern from there.
    4. If the same view keeps finding tomatoes it moves on after MAX_PICKS_PER_VIEW, so it never gets stuck.

  TESTING WITHOUT THE CAMERA: while it scans, type t (and Enter) to pretend a tomato has been seen.
  Any other key pauses the scan. Then: scan = carry on from where it paused, scan restart = start again.

  CAMERA WIRING: XIAO D1 (GPIO2) -> WROOM GPIO16 (RX2), GND <-> GND. Lines: V,<frame>,<found>,<dx>,<dy>,<size>,<red>
  If no camera data arrives, the scan still runs (and t still works); it says so at the start.

  ON RESET (after a 3 s pause so you can get a hand near the motor power switch)
  Each part is zeroed AND moved to its centre before the next part does anything, in SEQUENCE order.
  As supplied:
    1. Wrist     zero at 1500 us, swing to its min (750) and max (2250), then back to its centre (1500)
    2. Scissors  zero at 1500 us, then CLOSE (1800 us) and stay closed
    3. Joint 2   find its switch, back off, touch again slowly, back off 3 deg = zero; then go to its centre
    4. Joint 1   the same, then its centre
    5. Z         the same (3 mm), then stays at zero (CENTER_Z = false; true = go to the middle)
  If any part fails, everything after it is left alone. Positive = away from each switch:
         Z : zero at the base,              positive = up
         J1: zero at the anticlockwise end, positive = clockwise
         J2: zero at the clockwise end,     positive = anticlockwise
  Z goes last, so the arm swings at whatever height the carriage was left: make sure nothing is in its way.
  CENTER_AFTER_ZERO = false skips all the "then move" parts (each part just zeros).

  THEN TYPE IN THE SERIAL MONITOR (115200 baud, any line-ending setting works)
    zero           run the whole sequence again
    zero j2        zero (and centre) one part only: z, j1, j2, wrist or grip
    zero servos    zero (and move) both servos only
    center         move everything to the centre of its limits (center j1 / center wrist = one part)
    switches       show each limit switch live (PRESSED / released) until you type something.
                   Use it with the motor power off and move each joint onto its switch by hand.
    where          show what has been zeroed, the switch states and the servo positions
    scan           start the scan pattern, or carry on from where it was paused
    scan restart   start the scan pattern from the beginning
    camera         show what the camera board is reporting, live, until you type something
    go left        move J1, J2 and the wrist together to the "left" view (at the current height)
    view left      record where J1, J2 and the wrist are now as the "left" view (same for right)
    views          print the views as lines to paste into the settings
    help

  FINDING THE LIMITS (after zeroing)
    z 10   z -5    move Z up / down 10 / 5 mm         z to 120       go to 120 mm above zero
    j1 15  j1 -5   turn joint 1 by 15 / -5 deg        j1 to 90       go to 90 deg from zero
    j2 15          (same for joint 2)
    wrist 50       move the wrist 50 us                wrist to 1500  (same for grip)
    max z          record where Z is now as its maximum (same for j1, j2)
    min wrist      record where the wrist is now as its minimum   max wrist   its maximum
    min grip       record the scissors' widest open    max grip    fully closed (never above 1800)
                   (the scissors go to their max = closed after zeroing)
    limits         print the limits found so far, as lines to paste into the settings
  How: zero, then for each part creep towards its far end in small moves (z 5, j1 2, wrist 20 ...).
  Stop a few mm / degrees before anything hits a hard stop or the frame: there is no switch at that end.
  Type max (or min) there. When all are done, type limits, paste the lines over the ones in the settings,
  and upload. With CENTER_AFTER_ZERO = true each part moves to its centre straight after zeroing.
  Moves are allowed from zero up to each axis's full travel (Z 270 mm, joints 180 deg) and over each
  servo's whole range, so you can go past the limits while finding them. The limits set where "center" goes.

  TO STOP: send any character while a stepper is moving. It stops at once and the zeroing is cancelled
  (that axis is then NOT zeroed). Fix whatever was wrong, then type zero.

  SETTINGS TO CHECK FIRST
    - STEPPERS_ON / SERVOS_ON: turn a part off to zero only the other (its code stays in place).
    - MICROSTEPS (16 as supplied = M2 on each DRV8825 wired to 3.3 V) must match the wiring, same as in
      stepper_terminal_test. At full steps joint 2 moves in visible 1.8 deg jerks.
    - *_DIR_INVERT: each axis must move TOWARDS its switch while searching. If one runs away from it,
      cut the motor power and flip that flag. They match stepper_terminal_test (J2 flipped).
    - HOME_Z / HOME_J1 / HOME_J2: set only one true for the very first run, then the next.
    - SEQUENCE: the order the parts are done in. WRIST_SWEEP: false = the wrist just centres.
    If a switch is never found, the axis gives up after 1.5x its full travel (SEARCH_MARGIN) and says so.
    - Z_FAST / J1_FAST / J2_FAST set how quickly each axis searches for its switch.

  HARDWARE (same as the other harvester sketches)
    - DRV8825: RESET and SLEEP tied together AND to 3.3 V, ENABLE unconnected, VMOT 8.2-45 V with 100 uF,
      Vref about 0.4 V. Share GND between the ESP32, the drivers and the motor supply.
    - Limit switch boards: signal + GND only (VCC removed); the internal pull-ups do the rest.
    - Servos on their own 5-6 V supply to the PCA9685 V+ terminal. PCA9685 VCC to 3.3 V. Shared GND.
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ============================== SETTINGS ==============================

// ---- What to zero. Turning a part off keeps all its code; it just isn't used this run. ----
const bool STEPPERS_ON = true;
const bool SERVOS_ON   = true;
const bool HOME_Z = true, HOME_J1 = true, HOME_J2 = true;   // turn on one at a time for the very first run

// ---- Order the parts are done in, first to last. Each part zeros and moves before the next starts.
//      List each of P_WRIST, P_GRIP, AX_J2, AX_J1, AX_Z exactly once. ----
enum { AX_Z = 0, AX_J1 = 1, AX_J2 = 2, P_WRIST = 3, P_GRIP = 4 };
const int NUM_PARTS = 5;
const int SEQUENCE[NUM_PARTS] = {P_WRIST, P_GRIP, AX_J2, AX_J1, AX_Z};

const uint32_t START_DELAY_MS = 3000;   // pause before anything moves after reset

// ---- Pins (ESP32 GPIO numbers = the "D" numbers on the board) ----
const uint8_t PIN_Z_STEP  = 19, PIN_Z_DIR  = 18;   // driver 1: lead screw
const uint8_t PIN_J1_STEP = 27, PIN_J1_DIR = 26;   // driver 2: SCARA joint 1
const uint8_t PIN_J2_STEP = 4,  PIN_J2_DIR = 2;    // driver 3: SCARA joint 2

const uint8_t PIN_LIM_Z  = 14;   // switch 1: base
const uint8_t PIN_LIM_J1 = 13;   // joint 1 switch, anticlockwise end   (was 12: the J1/J2 pins were swapped)
const uint8_t PIN_LIM_J2 = 12;   // joint 2 switch, clockwise end       (was 13)
const uint8_t LIMIT_PRESSED_LEVEL = LOW;   // pin --- switch --- GND with the internal pull-up

// ---- Mechanics ----
// MICROSTEPS must match how M0-M2 are wired on ALL THREE DRV8825s. Set to 16 for smooth, quiet motion:
//   wire M2 to 3.3 V and leave M0 and M1 unconnected (they have internal pull-downs).
//   M0 M1 M2:  L L L = 1 (full, jerky)   H H L = 8   L L H = 16   H L H = 32
// If this number and the wiring disagree, every move is the wrong size (and zeroing gives up too early).
const int   MICROSTEPS         = 16;
const float FULL_STEPS_PER_REV = 200.0f;   // 1.8 degree motors
const float Z_LEAD_MM          = 8.0f;
const float J1_GEAR_RATIO      = 60.0f / 20.0f;
const float J2_GEAR_RATIO      = 1.0f;
// How far each axis could possibly be from its switch. The search gives up after SEARCH_MARGIN x this.
const float Z_RANGE_MM = 270.0f, J1_RANGE_DEG = 180.0f, J2_RANGE_DEG = 180.0f;
const float SEARCH_MARGIN = 1.5f;

// Positive = AWAY from the switch. Same values as stepper_terminal_test.
const bool Z_DIR_INVERT = false, J1_DIR_INVERT = false, J2_DIR_INVERT = true;

// ---- Zeroing speeds, in mm/s (Z) or deg/s of the joint (J1, J2). These do NOT depend on MICROSTEPS. ----
// FAST = the search for the switch, SLOW = the careful second touch. Raise FAST to zero quicker; if a motor
// stalls (buzzes without turning) or skips, lower it again. These are half the previous version's speeds.
const float Z_FAST  = 6.0f,  Z_SLOW  = 1.5f,  Z_BACKOFF_MM   = 3.0f;
const float J1_FAST = 30.0f, J1_SLOW = 7.5f,  J1_BACKOFF_DEG = 3.0f;
const float J2_FAST = 30.0f, J2_SLOW = 7.5f,  J2_BACKOFF_DEG = 3.0f;
const float BACKOFF_SPEED_FACTOR = 1.0f;   // the final back-off runs at FAST x this

// ---- Ramp (in FULL steps, multiplied by MICROSTEPS for you) ----
const float START_SPEED   = 40.0f;   // full steps/s: every move starts at no more than this
const float DEFAULT_ACCEL = 400.0f;  // full steps/s per second (was 200: reaches the fast speed sooner)

// ---- Pulse timing for the DRV8825 ----
const uint32_t STEP_PULSE_US = 5;    // STEP high time (needs at least 1.9 us)
const uint32_t DIR_SETUP_US  = 20;   // wait after changing DIR before the next step (needs 0.65 us)

// ---- Servos on the PCA9685 (microseconds, from the calibration sketch) ----
const uint8_t PIN_SDA = 21, PIN_SCL = 22;
const uint8_t PCA_ADDR = 0x40;
const uint8_t CH_WRIST = 0, CH_GRIP = 1;
const float SERVO_MIN_US   = 750.0f;
const float SERVO_MAX_US   = 2250.0f;
const float GRIP_CLOSED_US = 1800.0f;     // scissors fully closed. Never exceeded.
const float WRIST_ZERO_US  = 1500.0f;     // 90 deg = straight ahead
const float GRIP_ZERO_US   = 1500.0f;     // open
const float SERVO_SPEED_US_S = 750.0f;    // servo moves are ramped at this, about 90 deg per second

// ---- Limits: how far each part may move. Measured on the arm on 10 Dec 2026 with the jog commands.
//      To re-measure: jog, use max / min, type "limits" and paste the lines it prints over these. ----
const float Z_MAX_MM     = 250.0f;    // highest the carriage should go above zero
const float J1_MAX_DEG   = 180.0f;    // furthest joint 1 should turn (clockwise) from its zero
const float J2_MAX_DEG   = 175.0f;    // furthest joint 2 should turn (anticlockwise) from its zero
const float WRIST_MIN_US = 750.0f,  WRIST_MAX_US = 2250.0f;   // wrist servo travel (1500 -750 / +750)
const float GRIP_OPEN_US = 1120.0f;   // scissors widest open (1500 - 380). Closed end = GRIP_CLOSED_US above

// ---- Moving after zeroing ----
// Centre = halfway between zero and the max for each stepper, halfway between min and max for the wrist,
// and CLOSED (GRIP_CLOSED_US) for the scissors.
const bool CENTER_AFTER_ZERO = true;   // false = each part just zeros, nothing moves on to a centre
const bool WRIST_SWEEP       = true;   // after zeroing, the wrist swings to its min and max before centring  // true = recentre automatically after every successful zeroing
const bool CENTER_Z          = false;  // false = Z stays at zero after zeroing / recentring (joints and servos still move)

// ---- Scan pattern ----
const bool SCAN_AFTER_ZERO = true;    // start scanning by itself once zeroing (and recentring) has finished
const bool SCAN_LOOP       = true;    // after the top height, go back to the start and scan again
// Heights to scan at, in mm above zero, bottom first. Must be within 0 - Z_MAX_MM.
const float SCAN_LEVELS_MM[] = {20.0f, 75.0f, 130.0f, 185.0f, 240.0f};
// The poses at each height, in order. J1 / J2 in degrees from their zero, wrist in us.
// The plants are either side of the lead screw, so each view turns the whole arm AND the wrist until the
// camera (on the end of the wrist) faces sideways. J1, J2 and the wrist move together between views.
// These defaults come from the CAD kinematics (arm_kinematics.h): camera 180 mm in front of the lead screw,
// 250 mm out to the side, facing straight out. That file has two directions marked "check": which way J2 bends
// and which way the wrist turns. If a view doesn't point the camera sideways, TEACH IT instead:
//   jog with j1 / j2 / wrist until the camera faces the plants, type  view left  (or view right),
//   then  views  prints lines to paste over these. Add rows to look at more angles.
struct View { const char* name; float j1, j2, wristUs; };
const View VIEWS[] = {
  //  name      J1 deg   J2 deg   wrist us
  { "right",   70.0f,  166.7f,    750.0f },   // first side it goes to. J1 20 deg from its centre (90) - checked OK
  { "left",   100.0f,    7.2f,   2250.0f },   // J1 10 deg the other way (20 looked too wide on this side)
};
// To change how far J1 swings on a side, move that J1 number closer to (or further from) 90.
// If the wrist turns the camera AWAY from the plants (towards the lead screw), swap the two wrist numbers.
const bool     SERPENTINE   = true;   // true = every other height visits the views in reverse order
const uint32_t DWELL_MS     = 1500;   // how long to stop and look at each view
const bool     WATCH_WHILE_MOVING = true;   // false = only look for tomatoes while stopped at a view
const int      MAX_PICKS_PER_VIEW = 2;      // after this many picks at one view, move on to the next

// ---- Camera link (same settings as harvester_pick) ----
const bool     CAMERA_ON        = true;    // false = ignore the camera board (only t works)
const uint8_t  PIN_VISION_RX    = 16, PIN_VISION_TX = 17;   // UART2. Only RX needs a wire.
const long     VISION_BAUD      = 115200;
const uint32_t VISION_STALE_MS  = 400;     // a camera line older than this is ignored
const int      TRIGGER_FRAMES   = 2;       // frames in a row with a tomato that interrupt the scan
const int      CONFIRM_FRAMES   = 3;       // frames in a row, arm still, to accept it
const uint32_t SETTLE_MS        = 300;     // wait after stopping before trusting the camera
const uint32_t CONFIRM_TIMEOUT_MS     = 1500;
const uint32_t FALSE_ALARM_HOLDOFF_MS = 1500;   // after a false alarm, don't react again for this long
const uint32_t PLACEHOLDER_PICK_MS    = 2000;   // how long the placeholder "pick" waits

// ---- Speeds for jogging and recentring (not zeroing) ----
const float Z_MOVE_SPEED  = 10.0f;    // mm/s
const float J1_MOVE_SPEED = 45.0f;    // deg/s
const float J2_MOVE_SPEED = 45.0f;    // deg/s

// ============================ END SETTINGS ============================

const float STEPS_PER_MOTOR_REV = FULL_STEPS_PER_REV * MICROSTEPS;
const float startSpeed = START_SPEED * MICROSTEPS;     // driver steps/s
const float accel      = DEFAULT_ACCEL * MICROSTEPS;   // driver steps/s per s

struct Axis {
  const char* name;         // what you type
  const char* label;
  const char* unit;
  const char* invertFlag;   // name of the DIR_INVERT setting, for the hint messages
  uint8_t     stepPin, dirPin, limitPin;
  bool        dirInvert;
  bool        enabled;      // HOME_* setting
  float       stepsPerUnit;
  float       range;        // mm or deg
  float       fast, slow, backoff;
  bool        zeroed;
  float       maxUnits;     // limit (mm or deg from zero). Starts at the setting, changed by "max"
  float       moveSpeed;    // for jogging / recentring
  long        pos;          // steps from zero (only meaningful once zeroed)
};

const int NUM_AXES = 3;
Axis axes[NUM_AXES] = {
  {"z",  "Z lead screw", "mm",  "Z_DIR_INVERT",  PIN_Z_STEP,  PIN_Z_DIR,  PIN_LIM_Z,  Z_DIR_INVERT,  HOME_Z,
   STEPS_PER_MOTOR_REV / Z_LEAD_MM,              Z_RANGE_MM,   Z_FAST,  Z_SLOW,  Z_BACKOFF_MM,   false, Z_MAX_MM,   Z_MOVE_SPEED,  0},
  {"j1", "Joint 1",      "deg", "J1_DIR_INVERT", PIN_J1_STEP, PIN_J1_DIR, PIN_LIM_J1, J1_DIR_INVERT, HOME_J1,
   STEPS_PER_MOTOR_REV * J1_GEAR_RATIO / 360.0f, J1_RANGE_DEG, J1_FAST, J1_SLOW, J1_BACKOFF_DEG, false, J1_MAX_DEG, J1_MOVE_SPEED, 0},
  {"j2", "Joint 2",      "deg", "J2_DIR_INVERT", PIN_J2_STEP, PIN_J2_DIR, PIN_LIM_J2, J2_DIR_INVERT, HOME_J2,
   STEPS_PER_MOTOR_REV * J2_GEAR_RATIO / 360.0f, J2_RANGE_DEG, J2_FAST, J2_SLOW, J2_BACKOFF_DEG, false, J2_MAX_DEG, J2_MOVE_SPEED, 0},
};

Adafruit_PWMServoDriver pwm(PCA_ADDR);
bool  pcaFound = false;

struct ServoCh {
  const char* name;         // what you type
  const char* label;
  uint8_t     ch;
  float       hardMin, hardMax;   // never sent outside these
  float       zeroUs;
  float       minUs, maxUs;       // limits found with min / max (start at the settings)
  int8_t      centreMode;         // where "centre" is: 0 = halfway, -1 = the min, +1 = the max
  bool        sweep;              // after zeroing, swing to min and max before going to the centre
  float       us;                 // last position sent
  bool        zeroed;
};

const int NUM_SERVOS = 2;
ServoCh servos[NUM_SERVOS] = {
  {"wrist", "Wrist",    CH_WRIST, SERVO_MIN_US, SERVO_MAX_US,   WRIST_ZERO_US, WRIST_MIN_US, WRIST_MAX_US,    0, WRIST_SWEEP, WRIST_ZERO_US, false},
  {"grip",  "Scissors", CH_GRIP,  SERVO_MIN_US, GRIP_CLOSED_US, GRIP_ZERO_US,  GRIP_OPEN_US, GRIP_CLOSED_US, +1, false,       GRIP_ZERO_US,  false},
};

// An arm position: Z in mm, J1 / J2 in degrees from zero, wrist in us.
// (Defined up here, before any function, because the Arduino IDE adds function declarations near the top.)
struct Pose { float z, j1, j2, wristUs; };

// ---- scan / camera state ----
enum { STOP_NONE = 0, STOP_USER = 1, STOP_TOMATO = 2 };
int  stopWhy  = STOP_NONE;   // why the last move or dwell ended early
bool watching = false;       // true while the scan wants tomato sightings to interrupt it
bool simTomato = false;      // set by typing t during a scan
bool scanning  = false;      // true while runScan is in charge (keeps the printout short)

struct Vision {
  uint32_t rxMs;       // millis() when the last camera line arrived
  bool     found;
  int      dx, dy, size, red;
  int      consec;     // frames in a row with found
  bool     everSeen;
};
Vision   vis = {};
char     visLine[64];
uint8_t  visLen = 0;
uint32_t ignoreUntilMs = 0;

const int NUM_LEVELS    = sizeof(SCAN_LEVELS_MM) / sizeof(SCAN_LEVELS_MM[0]);
const int NUM_VIEWS     = sizeof(VIEWS) / sizeof(VIEWS[0]);
View views[NUM_VIEWS];       // working copy of VIEWS (changed by the view command), filled in setup()
const int NUM_WAYPOINTS = NUM_LEVELS * NUM_VIEWS;
int  scanIdx   = 0;          // the waypoint the scan is heading to / looking from (where it resumes)
int  pickedCount = 0;

char     line[64];
uint8_t  lineLen = 0;
uint32_t lastCharMs = 0;

// defined further down
void printWhere();
void centerAll();
bool moveAxisTo(Axis& a, float units);
bool moveServoTo(int si, float us);
float centreOf(const ServoCh& sv);

// ------------------------------ helpers ------------------------------

long toSteps(const Axis& a, float units) { return lroundf(units * a.stepsPerUnit); }

bool limitRaw(const Axis& a) { return digitalRead(a.limitPin) == LIMIT_PRESSED_LEVEL; }

// Debounced: must read pressed twice in a row.
bool limitHit(const Axis& a) {
  if (!limitRaw(a)) return false;
  delayMicroseconds(30);
  return limitRaw(a);
}

// Throws away anything waiting on the serial port. Returns true if it held a real character.
bool stopRequested() {
  bool stop = false;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c != '\r' && c != '\n') stop = true;
  }
  return stop;
}

int findAxis(const char* name) {
  for (int i = 0; i < NUM_AXES; i++) if (!strcmp(name, axes[i].name)) return i;
  return -1;
}

// ------------------------------ stepping ------------------------------

// Why the last move ended early (nullptr = it didn't).
const char* abortReason = nullptr;

void stepPulse(const Axis& a) {
  digitalWrite(a.stepPin, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(a.stepPin, LOW);
}

void setDirection(const Axis& a, bool positive) {
  digitalWrite(a.dirPin, (positive != a.dirInvert) ? HIGH : LOW);
  delayMicroseconds(DIR_SETUP_US);
}

// Runs one way at up to `unitsPerSec` (ramping up from the start speed) until the switch reaches the
// wanted state. Returns the steps travelled, or -1 if it went maxSteps without getting there, or if you
// typed something (abortReason says which).
long jogUntil(const Axis& a, bool positive, float unitsPerSec, bool wantPressed, long maxSteps) {
  abortReason = nullptr;
  const float vTarget = unitsPerSec * a.stepsPerUnit;
  const float v0      = fminf(startSpeed, vTarget);
  setDirection(a, positive);
  long n = 0;
  uint32_t nextStep = micros();

  while (limitHit(a) != wantPressed) {
    if (n >= maxSteps) { abortReason = "travelled too far"; return -1; }
    if (Serial.available() && stopRequested()) { abortReason = "stopped by you"; return -1; }
    const float v = fminf(vTarget, sqrtf(v0 * v0 + 2.0f * accel * (float)n));
    // Keep watching the switch the whole time it waits for the next step, not just once per step,
    // so even a very short press is caught.
    while ((int32_t)(micros() - nextStep) < 0) {
      if (limitHit(a) == wantPressed) return n;
    }
    stepPulse(a);
    n++;
    nextStep += (uint32_t)(1000000.0f / v);
  }
  return n;
}

// Moves a fixed number of steps away from the switch with a ramp up and down. The switch is not checked
// (this is only used to back off it). Returns false if you typed something.
bool moveAway(const Axis& a, long steps, float unitsPerSec) {
  abortReason = nullptr;
  const float vMax = unitsPerSec * a.stepsPerUnit;
  const float v0   = fminf(startSpeed, vMax);
  setDirection(a, true);
  uint32_t nextStep = micros();
  for (long i = 0; i < steps; i++) {
    const float vUp   = sqrtf(v0 * v0 + 2.0f * accel * (float)i);
    const float vDown = sqrtf(v0 * v0 + 2.0f * accel * (float)(steps - 1 - i));
    const float v     = fminf(vMax, fminf(vUp, vDown));
    while ((int32_t)(micros() - nextStep) < 0) { }
    stepPulse(a);
    nextStep += (uint32_t)(1000000.0f / v);
    if (Serial.available() && stopRequested()) { abortReason = "stopped by you"; return false; }
  }
  return true;
}

// ------------------------------- zeroing -------------------------------

bool failAxis(Axis& a, const char* what) {
  a.zeroed = false;
  Serial.printf("!! %s NOT zeroed: %s", a.label, what);
  if (abortReason) Serial.printf(" (%s)", abortReason);
  Serial.println();
  Serial.println("   The motors are still holding. Cut the motor supply if anything looks wrong,");
  Serial.println("   fix the problem, then type zero (or press reset).");
  stopRequested();
  return false;
}

bool zeroAxis(Axis& a) {
  const long maxTravel   = toSteps(a, a.range * SEARCH_MARGIN);
  const long clearTravel = toSteps(a, a.backoff * 5.0f);
  a.zeroed = false;
  Serial.printf("Zeroing %s ...\n", a.label);

  // 1. Already on the switch: step clear of it first (away = positive).
  if (limitHit(a)) {
    Serial.println("  switch already pressed, backing off first");
    if (jogUntil(a, true, a.slow, false, clearTravel) < 0)
      return failAxis(a, "switch stays pressed - check the wiring or LIMIT_PRESSED_LEVEL");
  }

  // 2. Fast search towards the switch.
  Serial.printf("  searching - if it moves AWAY from its switch, cut the power and flip %s\n", a.invertFlag);
  const uint32_t searchStart = millis();
  const long found = jogUntil(a, false, a.fast, true, maxTravel);
  if (found < 0) {
    if (abortReason && !strcmp(abortReason, "travelled too far")) {
      // Say how far the sketch THINKS it went, so it can be compared with how far the arm really moved.
      Serial.printf("  searched %.0f %s in %.1f s without finding the switch\n",
                    maxTravel / a.stepsPerUnit, a.unit, (millis() - searchStart) / 1000.0f);
      Serial.println("  If the arm really moved much LESS than that, MICROSTEPS doesn't match the M0-M2 wiring.");
      Serial.println("  If it moved the right distance the wrong way, flip its DIR_INVERT flag.");
    }
    return failAxis(a, "switch never triggered - check the wiring, the DIR_INVERT flag, or the range");
  }
  Serial.printf("  switch found after %.1f %s\n", found / a.stepsPerUnit, a.unit);

  // 3. Back off until it releases, then touch it again slowly so the zero is repeatable.
  if (jogUntil(a, true, a.slow, false, clearTravel) < 0)
    return failAxis(a, "switch did not release when backing off");
  if (jogUntil(a, false, a.slow, true, clearTravel * 2) < 0)
    return failAxis(a, "switch did not re-trigger on the slow approach");

  // 4. Back off a fixed distance and call that zero.
  const long backoffSteps = toSteps(a, a.backoff);
  if (!moveAway(a, backoffSteps, a.fast * BACKOFF_SPEED_FACTOR))
    return failAxis(a, "stopped while backing off");

  if (limitRaw(a)) Serial.println("  WARNING: still touching the switch after backing off - check it releases cleanly");
  a.zeroed = true;
  a.pos = 0;
  // The real clearance is a whole number of steps, so it can differ a little from the setting.
  Serial.printf("  %s zeroed (%.2f %s clear of the switch)\n", a.label, backoffSteps / a.stepsPerUnit, a.unit);
  return true;
}

// Sends one servo straight to its zero (a jump: a servo can't report where it is), then waits for it.
bool zeroServo(int si) {
  ServoCh& sv = servos[si];
  sv.zeroed = false;
  if (!pcaFound) {
    Serial.printf("!! %s NOT zeroed: PCA9685 not found at 0x%02X (check SDA D%d / SCL D%d, its 3.3 V and GND)\n",
                  sv.label, PCA_ADDR, PIN_SDA, PIN_SCL);
    return false;
  }
  sv.us = constrain(sv.zeroUs, sv.hardMin, sv.hardMax);
  pwm.writeMicroseconds(sv.ch, (uint16_t)(sv.us + 0.5f));
  delay(600);                   // give it time to get there
  sv.zeroed = true;
  Serial.printf("%s zeroed at %.0f us (channel %d)\n", sv.label, sv.us, sv.ch);
  return true;
}

// The move a servo makes straight after zeroing: an optional sweep to both limits, then its centre.
bool servoAfterZero(int si) {
  ServoCh& sv = servos[si];
  if (sv.sweep) {
    Serial.printf("  %s sweeping to its limits\n", sv.label);
    if (!moveServoTo(si, sv.minUs)) return false;
    if (!moveServoTo(si, sv.maxUs)) return false;
  }
  return moveServoTo(si, centreOf(sv));
}

// One part of the sequence: zero it, then (if CENTER_AFTER_ZERO) move it to its centre.
// Returns false if it failed or you stopped it.
bool doPart(int p) {
  if (p >= P_WRIST) {
    const int si = p - P_WRIST;
    if (!SERVOS_ON) { Serial.printf("Skipping %s (SERVOS_ON = false)\n", servos[si].label); return true; }
    Serial.printf("\n%s\n", servos[si].label);
    if (!zeroServo(si)) return false;
    return !CENTER_AFTER_ZERO || servoAfterZero(si);
  }
  Axis& a = axes[p];
  if (!STEPPERS_ON) { Serial.printf("Skipping %s (STEPPERS_ON = false)\n", a.label); return true; }
  if (!a.enabled)   { Serial.printf("Skipping %s (turned off in the settings)\n", a.label); return true; }
  Serial.println();
  if (!zeroAxis(a)) return false;
  if (!CENTER_AFTER_ZERO) return true;
  if (p == AX_Z && !CENTER_Z) { Serial.println("  Z stays at zero (CENTER_Z = false)"); return true; }
  return moveAxisTo(a, 0.5f * a.maxUnits);
}

// Runs SEQUENCE: each part zeros and moves before the next one starts.
// Stops at the first part that fails, so nothing moves with an earlier part in an unknown place.
void zeroAll() {
  Serial.println("\nZEROING");
  for (int k = 0; k < NUM_PARTS; k++) {
    if (!doPart(SEQUENCE[k])) {
      Serial.println("Sequence stopped - the parts after this one were not touched.");
      printWhere();
      return;
    }
  }
  Serial.println("\nZEROING DONE.");
  printWhere();
}

// --------------------------- moving, limits, centre ---------------------------

int findServo(const char* name) {
  for (int i = 0; i < NUM_SERVOS; i++) if (!strcmp(name, servos[i].name)) return i;
  return -1;
}

float usToDeg(float us) { return (us - SERVO_MIN_US) * 180.0f / (SERVO_MAX_US - SERVO_MIN_US); }

bool parseFloat(const char* s, float& out) {
  char* end;
  out = strtof(s, &end);
  return end != s && *end == 0;
}

// ------------------------------ camera link ------------------------------

void parseVisionLine() {
  unsigned long seq;
  int f, dx, dy, sz, rd;
  if (sscanf(visLine, "V,%lu,%d,%d,%d,%d,%d", &seq, &f, &dx, &dy, &sz, &rd) != 6) return;   // garbage: ignore
  vis.rxMs = millis();
  vis.found = (f != 0);
  vis.dx = dx; vis.dy = dy; vis.size = sz; vis.red = rd;
  vis.consec = vis.found ? vis.consec + 1 : 0;
  vis.everSeen = true;
}

// Reads whatever the camera board has sent. Cheap: called on every motor step.
void visionPoll() {
  if (!CAMERA_ON) return;
  while (Serial2.available()) {
    const char c = (char)Serial2.read();
    if (c == '\n') { visLine[visLen] = 0; parseVisionLine(); visLen = 0; }
    else if (c != '\r') {
      if (visLen < sizeof(visLine) - 1) visLine[visLen++] = c;
      else visLen = 0;                          // overlong line: start over
    }
  }
}

// Throws away camera lines that queued up while the arm was busy, so old sightings can't trigger anything.
void visionFlush() {
  if (!CAMERA_ON) return;
  while (Serial2.available()) Serial2.read();
  visLen = 0;
  vis.consec = 0;
  vis.found = false;
}

bool visionFresh() { return vis.everSeen && (int32_t)(millis() - vis.rxMs) < (int32_t)VISION_STALE_MS; }

// True when a tomato should interrupt the scan: typed t, or the camera has seen one in TRIGGER_FRAMES frames.
bool tomatoSeen() {
  if (simTomato) return true;
  return CAMERA_ON && (int32_t)(millis() - ignoreUntilMs) >= 0 && visionFresh() && vis.found &&
         vis.consec >= TRIGGER_FRAMES;
}

// Called on every step of every move and during dwells. Reads the camera and the keyboard.
// Returns true if the current move should stop (stopWhy says why).
bool checkStop() {
  visionPoll();
  while (Serial.available()) {
    const char c = (char)tolower(Serial.read());
    if (c == '\r' || c == '\n') continue;
    if (watching && c == 't') simTomato = true;
    else if (stopWhy == STOP_NONE) stopWhy = STOP_USER;
  }
  if (stopWhy == STOP_NONE && watching && tomatoSeen()) stopWhy = STOP_TOMATO;
  return stopWhy != STOP_NONE;
}

const char* stopText() {
  return stopWhy == STOP_TOMATO ? " (TOMATO SEEN)" : (stopWhy == STOP_USER ? " (stopped by you)" : "");
}

// Moves a zeroed stepper to `units` (mm or deg from zero), with a ramp up and down.
// Allowed from 0 to the axis's full travel. Stops early if you type something, or if it touches its
// switch on the way down (then the position is lost and the axis has to be zeroed again).
bool moveAxisTo(Axis& a, float units) {
  if (!a.zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", a.label, a.name); return false; }
  const float wanted = units;
  units = constrain(units, 0.0f, a.range);
  if (units != wanted)
    Serial.printf("  limited: %s can only go from 0 to %.0f %s from zero\n", a.label, a.range, a.unit);

  stopWhy = STOP_NONE;
  long total = labs(toSteps(a, units) - a.pos);
  if (total == 0) {
    if (!scanning) Serial.printf("  %s already at %.2f %s from zero\n", a.label, a.pos / a.stepsPerUnit, a.unit);
    return true;
  }
  const bool positive = toSteps(a, units) > a.pos;
  setDirection(a, positive);

  const float vMax = a.moveSpeed * a.stepsPerUnit;
  const float v0   = fminf(startSpeed, vMax);
  bool slowing = false, hitSwitch = false;
  uint32_t nextStep = micros();

  for (long i = 0; i < total; i++) {
    const float vUp   = sqrtf(v0 * v0 + 2.0f * accel * (float)i);
    const float vDown = sqrtf(v0 * v0 + 2.0f * accel * (float)(total - 1 - i));
    const float v     = fminf(vMax, fminf(vUp, vDown));
    while ((int32_t)(micros() - nextStep) < 0) {
      if (!positive && limitHit(a)) { hitSwitch = true; break; }
    }
    if (hitSwitch) break;
    stepPulse(a);
    a.pos += positive ? 1 : -1;
    nextStep += (uint32_t)(1000000.0f / v);
    if (!slowing && checkStop()) {                              // slow down and stop
      const long stopIn = (long)((v * v - v0 * v0) / (2.0f * accel));
      if (i + 1 + stopIn < total) total = i + 1 + stopIn;
      slowing = true;
    }
  }
  if (stopWhy != STOP_TOMATO) stopRequested();   // throw away anything typed (but keep watching the camera)

  if (hitSwitch) {
    a.zeroed = false;
    Serial.printf("!! %s touched its limit switch - its position is lost. Type zero %s.\n", a.label, a.name);
    return false;
  }
  const float now = a.pos / a.stepsPerUnit;
  Serial.printf("  %s at %.2f %s from zero%s   (max set to %.2f %s)%s\n", a.label, now, a.unit,
                stopText(), a.maxUnits, a.unit,
                now > a.maxUnits + 0.01f ? "  <- beyond the max currently set" : "");
  return !slowing;
}

// Ramps a servo to `us`, kept inside its hard limits. Returns false if you typed something to stop it.
bool moveServoTo(int si, float us) {
  ServoCh& sv = servos[si];
  if (!pcaFound) { Serial.println("PCA9685 not found - no servo output"); return false; }
  const float wanted = us;
  us = constrain(us, sv.hardMin, sv.hardMax);
  if (us != wanted) Serial.printf("  limited: %s is never sent outside %.0f-%.0f us\n", sv.label, sv.hardMin, sv.hardMax);
  if (scanning && sv.us == us) return true;      // already there: nothing to say
  const float step = SERVO_SPEED_US_S * 0.02f;   // per 20 ms
  bool stopped = false;
  stopWhy = STOP_NONE;
  while (sv.us != us) {
    if (fabsf(us - sv.us) <= step) sv.us = us;
    else sv.us += (us > sv.us) ? step : -step;
    pwm.writeMicroseconds(sv.ch, (uint16_t)(sv.us + 0.5f));
    for (int t = 0; t < 20; t++) { delay(1); if (checkStop()) break; }   // keep reading the camera while waiting
    if (stopWhy != STOP_NONE) { stopped = true; break; }
  }
  if (stopWhy != STOP_TOMATO) stopRequested();
  const bool outside = sv.us < sv.minUs - 0.5f || sv.us > sv.maxUs + 0.5f;
  Serial.printf("  %s at %.0f us (about %.0f deg)%s   (limits set to %.0f-%.0f us)%s\n", sv.label, sv.us,
                usToDeg(sv.us), stopped ? stopText() : "", sv.minUs, sv.maxUs,
                outside ? "  <- outside the limits currently set" : "");
  return !stopped;
}

float centreOf(const ServoCh& sv) {
  if (sv.centreMode < 0) return sv.minUs;
  if (sv.centreMode > 0) return sv.maxUs;
  return 0.5f * (sv.minUs + sv.maxUs);
}

// Moves every part to its centre, one at a time in SEQUENCE order (no wrist sweep).
// Parts that aren't zeroed are skipped.
void centerAll() {
  Serial.println("RECENTRING");
  for (int k = 0; k < NUM_PARTS; k++) {
    const int p = SEQUENCE[k];
    bool ok = true;
    if (p >= P_WRIST) {
      const int si = p - P_WRIST;
      if (!SERVOS_ON || !pcaFound) continue;
      if (!servos[si].zeroed) { Serial.printf("  %s skipped - not zeroed\n", servos[si].label); continue; }
      ok = moveServoTo(si, centreOf(servos[si]));
    } else {
      Axis& a = axes[p];
      if (!STEPPERS_ON) continue;
      if (p == AX_Z && !CENTER_Z) { Serial.println("  Z stays at zero (CENTER_Z = false)"); continue; }
      if (!a.zeroed) { Serial.printf("  %s skipped - not zeroed\n", a.label); continue; }
      ok = moveAxisTo(a, 0.5f * a.maxUnits);
    }
    if (!ok) { Serial.println("Recentring stopped."); return; }
  }
}

// Prints the limits as lines ready to paste over the ones in the settings.
void printLimits() {
  Serial.println("LIMITS - paste these over the matching lines in the settings, then upload:");
  Serial.printf("const float Z_MAX_MM     = %.1ff;    // highest the carriage should go above zero\n", axes[AX_Z].maxUnits);
  Serial.printf("const float J1_MAX_DEG   = %.1ff;    // furthest joint 1 should turn (clockwise) from its zero\n", axes[AX_J1].maxUnits);
  Serial.printf("const float J2_MAX_DEG   = %.1ff;    // furthest joint 2 should turn (anticlockwise) from its zero\n", axes[AX_J2].maxUnits);
  Serial.printf("const float WRIST_MIN_US = %.1ff,  WRIST_MAX_US = %.1ff;   // wrist servo travel\n", servos[0].minUs, servos[0].maxUs);
  Serial.printf("const float GRIP_OPEN_US = %.1ff;   // scissors widest open (GRIP_CLOSED_US above is the closed end)\n", servos[1].minUs);
  if (servos[1].maxUs < GRIP_CLOSED_US - 0.5f)
    Serial.printf("const float GRIP_CLOSED_US = %.1ff;     // scissors fully closed. Never exceeded.\n", servos[1].maxUs);
  Serial.printf("Centres: Z %.1f mm, J1 %.1f deg, J2 %.1f deg, wrist %.0f us, scissors %.0f us (closed)\n",
                0.5f * axes[AX_Z].maxUnits, 0.5f * axes[AX_J1].maxUnits, 0.5f * axes[AX_J2].maxUnits,
                centreOf(servos[0]), centreOf(servos[1]));
}

// "max X" / "min X": records the current position as that limit.
void setLimit(bool isMax, const char* what) {
  const int ax = findAxis(what);
  if (ax >= 0) {
    Axis& a = axes[ax];
    if (!isMax) { Serial.printf("%s's minimum is its zero - only max can be set\n", a.label); return; }
    if (!a.zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", a.label, a.name); return; }
    a.maxUnits = a.pos / a.stepsPerUnit;
    Serial.printf("%s max = %.2f %s from zero (centre will be %.2f %s)\n", a.label, a.maxUnits, a.unit,
                  0.5f * a.maxUnits, a.unit);
    return;
  }
  const int si = findServo(what);
  if (si >= 0) {
    ServoCh& sv = servos[si];
    if (isMax) {
      if (sv.us <= sv.minUs) { Serial.printf("can't: that is below %s's min (%.0f us)\n", sv.label, sv.minUs); return; }
      sv.maxUs = sv.us;
    } else {
      if (sv.us >= sv.maxUs) { Serial.printf("can't: that is above %s's max (%.0f us)\n", sv.label, sv.maxUs); return; }
      sv.minUs = sv.us;
    }
    Serial.printf("%s %s = %.0f us  (limits now %.0f-%.0f us, centre %.0f us)\n", sv.label, isMax ? "max" : "min",
                  sv.us, sv.minUs, sv.maxUs, centreOf(sv));
    return;
  }
  Serial.println("usage: max z|j1|j2|wrist|grip   or   min wrist|grip");
}

// ------------------------------ scan pattern ------------------------------

Pose currentPose() {
  return { axes[AX_Z].pos / axes[AX_Z].stepsPerUnit, axes[AX_J1].pos / axes[AX_J1].stepsPerUnit,
           axes[AX_J2].pos / axes[AX_J2].stepsPerUnit, servos[0].us };
}

// Waypoint k -> which height and which view (every other height runs the views backwards if SERPENTINE).
int levelOf(int k) { return k / NUM_VIEWS; }
int viewOf(int k) {
  const int v = k % NUM_VIEWS;
  return (SERPENTINE && (levelOf(k) % 2 == 1)) ? NUM_VIEWS - 1 - v : v;
}
Pose waypointPose(int k) {
  const View& v = views[viewOf(k)];
  return { SCAN_LEVELS_MM[levelOf(k)], v.j1, v.j2, v.wristUs };
}

// Moves J1, J2 and the wrist TOGETHER: they start and finish at the same moment, so the camera sweeps
// smoothly from one side to the other instead of one joint at a time. Each one stays within its own speed,
// and the whole move ramps up and down. Stops (smoothly) if a tomato is seen or you type something.
bool moveArmTogether(float j1, float j2, float wristUs) {
  Axis* ax[2] = { &axes[AX_J1], &axes[AX_J2] };
  const float target[2] = { j1, j2 };
  long start[2], dist[2];
  float vs = 1.0e9f, as = 1.0e9f;      // speed and acceleration as "fraction of the whole move" per second
  stopWhy = STOP_NONE;

  for (int i = 0; i < 2; i++) {
    if (!ax[i]->zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", ax[i]->label, ax[i]->name); return false; }
    const float units = constrain(target[i], 0.0f, ax[i]->range);
    start[i] = ax[i]->pos;
    dist[i]  = toSteps(*ax[i], units) - start[i];
    if (dist[i] != 0) {
      vs = fminf(vs, ax[i]->moveSpeed * ax[i]->stepsPerUnit / labs(dist[i]));
      as = fminf(as, accel / labs(dist[i]));
    }
  }
  ServoCh& w = servos[0];
  const bool useWrist = SERVOS_ON && pcaFound;
  const float w0 = w.us;
  const float wd = useWrist ? constrain(wristUs, w.hardMin, w.hardMax) - w0 : 0.0f;
  if (wd != 0.0f) {
    vs = fminf(vs, SERVO_SPEED_US_S / fabsf(wd));
    as = fminf(as, 4.0f * SERVO_SPEED_US_S / fabsf(wd));
  }
  if (dist[0] == 0 && dist[1] == 0 && wd == 0.0f) return true;     // already there

  for (int i = 0; i < 2; i++) if (dist[i] != 0) setDirection(*ax[i], dist[i] > 0);

  // Trapezoid profile for the fraction done, s = 0 -> 1.
  float vp, ta, tc;
  if (vs * vs / as >= 1.0f) { vp = sqrtf(as); ta = vp / as; tc = 0.0f; }     // too short to reach full speed
  else                      { vp = vs; ta = vs / as; tc = (1.0f - vp * ta) / vp; }
  const float T = 2.0f * ta + tc;
  auto sAt = [&](float t) -> float {
    if (t <= 0.0f) return 0.0f;
    if (t < ta)      return 0.5f * as * t * t;
    if (t < ta + tc) return 0.5f * as * ta * ta + vp * (t - ta);
    if (t < T)       { const float d = T - t; return 1.0f - 0.5f * as * d * d; }
    return 1.0f;
  };
  auto vAt = [&](float t) -> float {
    if (t <= 0.0f || t >= T) return 0.0f;
    if (t < ta)      return as * t;
    if (t < ta + tc) return vp;
    return as * (T - t);
  };

  bool stopping = false, hitSwitch = false;
  float ts = 0.0f, ss = 0.0f, vstop = 0.0f, endT = T;
  const uint32_t t0 = micros();
  uint32_t lastServo = 0;

  while (true) {
    const float t = (micros() - t0) * 1.0e-6f;
    float s;
    if (!stopping) s = sAt(t);
    else { const float d = fminf(t, endT) - ts; s = ss + vstop * d - 0.5f * as * d * d; }
    const bool done = t >= endT;

    for (int i = 0; i < 2 && !hitSwitch; i++) {
      const long want = start[i] + lroundf(s * dist[i]);
      while (ax[i]->pos != want) {
        const bool up = want > ax[i]->pos;
        if (!up && limitHit(*ax[i])) { hitSwitch = true; break; }
        stepPulse(*ax[i]);
        delayMicroseconds(3);                         // low time between pulses
        ax[i]->pos += up ? 1 : -1;
      }
    }
    if (hitSwitch) break;
    if (useWrist && wd != 0.0f && (millis() - lastServo >= 20 || done)) {
      lastServo = millis();
      w.us = w0 + s * wd;
      pwm.writeMicroseconds(w.ch, (uint16_t)(w.us + 0.5f));
    }
    if (done) break;
    if (!stopping && checkStop()) {                   // slow down from the current speed, then stop
      stopping = true;
      ts = t; ss = sAt(t); vstop = vAt(t);
      endT = ts + vstop / as;
    }
  }
  if (stopWhy != STOP_TOMATO) stopRequested();

  if (hitSwitch) {
    for (int i = 0; i < 2; i++) {
      if (limitRaw(*ax[i])) {
        ax[i]->zeroed = false;
        Serial.printf("!! %s touched its limit switch - its position is lost. Type zero %s.\n", ax[i]->label, ax[i]->name);
      }
    }
    return false;
  }
  Serial.printf("  arm at J1 %.1f, J2 %.1f deg, wrist %.0f us%s\n", ax[0]->pos / ax[0]->stepsPerUnit,
                ax[1]->pos / ax[1]->stepsPerUnit, w.us, stopping ? stopText() : "");
  return !stopping;
}

// Moves to a pose: Z first on its own (so the arm keeps its pose while it rises), then J1, J2 and the wrist
// together. Returns false if a move was stopped (stopWhy says why).
bool goToPose(const Pose& p) {
  if (!moveAxisTo(axes[AX_Z], p.z)) return false;
  return moveArmTogether(p.j1, p.j2, p.wristUs);
}

int findView(const char* name) {
  for (int v = 0; v < NUM_VIEWS; v++) if (!strcmp(name, views[v].name)) return v;
  return -1;
}

// Prints the views as lines to paste over VIEWS in the settings.
void printViews() {
  Serial.println("VIEWS - paste these over the rows in  const View VIEWS[] = { ... }  in the settings:");
  for (int v = 0; v < NUM_VIEWS; v++)
    Serial.printf("  { \"%s\",%*s%6.1ff,  %6.1ff,   %6.1ff },\n", views[v].name, (int)(8 - strlen(views[v].name)), "",
                  views[v].j1, views[v].j2, views[v].wristUs);
}

// Stands still and looks. Returns false if a tomato is seen or you type something (stopWhy says which).
bool dwell(uint32_t ms) {
  stopWhy = STOP_NONE;
  const uint32_t end = millis() + ms;
  while ((int32_t)(end - millis()) > 0) {
    if (checkStop()) return false;
    delay(1);
  }
  return true;
}

// The arm has stopped because of a sighting. Wait for it to settle, then the camera must keep seeing the tomato.
bool confirmTomato() {
  if (simTomato) { Serial.println("  (typed t - treating it as a real tomato)"); return true; }
  Serial.printf("  possible tomato (dx %d, dy %d, size %d) - checking with the arm still\n", vis.dx, vis.dy, vis.size);
  const uint32_t settleEnd = millis() + SETTLE_MS;
  while ((int32_t)(settleEnd - millis()) > 0) visionPoll();
  vis.consec = 0;                                     // only count frames from now on
  const uint32_t giveUp = millis() + CONFIRM_TIMEOUT_MS;
  while ((int32_t)(giveUp - millis()) > 0) {
    visionPoll();
    if (visionFresh() && vis.found && vis.consec >= CONFIRM_FRAMES) { Serial.println("  confirmed"); return true; }
  }
  Serial.println("  false alarm - carrying on");
  ignoreUntilMs = millis() + FALSE_ALARM_HOLDOFF_MS;
  return false;
}

// ============ PLACEHOLDER - the real pick goes here ============
// Called with the arm stopped and a tomato in view (vis.dx / dy / size say where it is in the picture).
// The real version will centre on the fruit, approach, cut and drop it. It may move the arm anywhere,
// as long as every axis is still zeroed afterwards: the scan then drives back to where it stopped.
// Return false to stop the scan (e.g. something went wrong).
bool pickTomato() {
  Serial.printf("  PICK (placeholder): tomato at dx %d, dy %d, size %d - waiting %lu ms\n",
                vis.dx, vis.dy, vis.size, (unsigned long)PLACEHOLDER_PICK_MS);
  delay(PLACEHOLDER_PICK_MS);
  return true;
}

void describeWaypoint(int k) {
  const Pose p = waypointPose(k);
  Serial.printf("[%d/%d] height %d of %d (%.0f mm), looking %s\n", k + 1, NUM_WAYPOINTS, levelOf(k) + 1, NUM_LEVELS,
                p.z, views[viewOf(k)].name);
}

// Every view and height must be inside the limits, and everything must be zeroed.
bool scanReady() {
  for (int i = 0; i < NUM_AXES; i++)
    if (!axes[i].zeroed) { Serial.printf("Can't scan: %s is not zeroed (type zero)\n", axes[i].label); return false; }
  for (int l = 0; l < NUM_LEVELS; l++)
    if (SCAN_LEVELS_MM[l] < 0.0f || SCAN_LEVELS_MM[l] > axes[AX_Z].maxUnits) {
      Serial.printf("Can't scan: height %.0f mm is outside 0 - %.0f mm (SCAN_LEVELS_MM)\n", SCAN_LEVELS_MM[l], axes[AX_Z].maxUnits);
      return false;
    }
  for (int v = 0; v < NUM_VIEWS; v++) {
    const View& w = views[v];
    if (w.j1 < 0.0f || w.j1 > axes[AX_J1].maxUnits || w.j2 < 0.0f || w.j2 > axes[AX_J2].maxUnits ||
        w.wristUs < servos[0].minUs || w.wristUs > servos[0].maxUs) {
      Serial.printf("Can't scan: view \"%s\" is outside the limits (J1 0-%.0f, J2 0-%.0f, wrist %.0f-%.0f)\n", w.name,
                    axes[AX_J1].maxUnits, axes[AX_J2].maxUnits, servos[0].minUs, servos[0].maxUs);
      return false;
    }
  }
  return true;
}

// Runs the scan from scanIdx until it finishes (SCAN_LOOP = false) or you pause it.
void runScan() {
  if (!scanReady()) return;
  scanning = true;
  visionFlush();
  Serial.printf("\nSCANNING: %d heights x %d views. Type t = pretend tomato, any other key = pause.\n", NUM_LEVELS, NUM_VIEWS);
  if (CAMERA_ON) {                                    // give the camera board a moment to send a fresh line
    vis.everSeen = false;
    const uint32_t until = millis() + 600;
    while (!vis.everSeen && (int32_t)(until - millis()) > 0) visionPoll();
    if (!visionFresh()) Serial.println("  (no data from the camera board - only t will find tomatoes)");
  }
  int picksHere = 0;

  while (true) {
    if (scanIdx >= NUM_WAYPOINTS) {
      if (!SCAN_LOOP) { Serial.printf("SCAN COMPLETE - %d picked. Type scan to go again.\n", pickedCount); scanIdx = 0; scanning = false; return; }
      Serial.printf("Pass complete (%d picked so far) - starting again from the bottom\n", pickedCount);
      scanIdx = 0;
    }

    // Head for the waypoint, then stop and look.
    describeWaypoint(scanIdx);
    watching = WATCH_WHILE_MOVING;
    bool ok = goToPose(waypointPose(scanIdx));
    if (ok) { watching = true; ok = dwell(DWELL_MS); }
    watching = false;
    if (ok) { scanIdx++; picksHere = 0; continue; }

    if (stopWhy == STOP_USER) {
      Serial.printf("SCAN PAUSED at step %d. Type scan to carry on from here, scan restart to start again.\n", scanIdx + 1);
      scanning = false;
      return;
    }

    // ---- a tomato interrupted the scan ----
    const Pose stoppedAt = currentPose();
    Serial.printf("TOMATO SPOTTED at Z %.0f mm, J1 %.1f, J2 %.1f deg\n", stoppedAt.z, stoppedAt.j1, stoppedAt.j2);
    const bool real = confirmTomato();
    simTomato = false;
    if (!real) continue;                                  // false alarm: carry on to the same waypoint
    if (picksHere >= MAX_PICKS_PER_VIEW) {
      Serial.printf("  already picked %d here - moving on so it doesn't get stuck\n", picksHere);
      ignoreUntilMs = millis() + FALSE_ALARM_HOLDOFF_MS;
      scanIdx++; picksHere = 0;
      continue;
    }
    picksHere++;
    const bool pickOk = pickTomato();
    visionFlush();                                        // forget anything the camera sent during the pick
    simTomato = false;
    if (!pickOk) { Serial.println("Pick reported a problem - scan stopped. Type scan to carry on."); scanning = false; return; }
    pickedCount++;

    // Back to exactly where it was stopped (not watching, so it isn't distracted on the way), then carry on.
    Serial.println("  returning to where it left off");
    if (!goToPose(stoppedAt)) {
      Serial.println("SCAN PAUSED on the way back. Type scan to carry on.");
      scanning = false;
      return;
    }
    visionFlush();                                        // start looking afresh from here
  }
}

// Shows what the camera board is sending until you type something.
void watchCamera() {
  if (!CAMERA_ON) { Serial.println("CAMERA_ON is false"); return; }
  Serial.println("CAMERA - send any character to stop.");
  stopRequested();
  uint32_t lastPrint = 0;
  while (!(Serial.available() && stopRequested())) {
    visionPoll();
    if (millis() - lastPrint >= 250) {
      lastPrint = millis();
      if (!visionFresh()) Serial.println("  no data (check the camera board, D1 -> GPIO16 and GND)");
      else if (vis.found) Serial.printf("  TOMATO  dx %5d  dy %5d  size %4d  red %3d  (%d frames in a row)\n",
                                        vis.dx, vis.dy, vis.size, vis.red, vis.consec);
      else Serial.println("  nothing ripe in view");
    }
  }
}

// Prints every change of every limit switch until you type something. Use it with the motor power off:
// move each joint by hand onto its switch and check the right one says PRESSED.
void watchSwitches() {
  Serial.println("WATCHING THE LIMIT SWITCHES - press each one (or move the joint onto it). Send any character to stop.");
  bool last[NUM_AXES];
  for (int i = 0; i < NUM_AXES; i++) {
    last[i] = limitRaw(axes[i]);
    Serial.printf("  %-13s (D%d) %s\n", axes[i].label, axes[i].limitPin, last[i] ? "PRESSED" : "released");
  }
  stopRequested();
  while (!(Serial.available() && stopRequested())) {
    for (int i = 0; i < NUM_AXES; i++) {
      const bool now = limitRaw(axes[i]);
      if (now != last[i]) {
        last[i] = now;
        Serial.printf("  %-13s (D%d) %s\n", axes[i].label, axes[i].limitPin, now ? "PRESSED" : "released");
      }
    }
    delay(5);
  }
  Serial.println("Stopped watching.");
}

// ------------------------------ commands ------------------------------

void printHelp() {
  Serial.println("Commands:  scan | scan restart | camera | go VIEW | view VIEW | views");
  Serial.println("           zero | zero z|j1|j2|wrist|grip|servos | center | center PART");
  Serial.println("           switches | where | help");
  Serial.println("  move:    z MM | j1 DEG | j2 DEG | wrist US | grip US   (relative)   or   PART to VALUE");
  Serial.println("  limits:  max z|j1|j2|wrist|grip | min wrist|grip | limits");
  Serial.println("Send any character while a stepper is moving to stop it.");
}

void printWhere() {
  if (STEPPERS_ON) {
    for (int i = 0; i < NUM_AXES; i++) {
      const Axis& a = axes[i];
      if (a.zeroed)
        Serial.printf("  %-13s zeroed, at %7.2f %-3s  max %7.2f %-3s  switch %s\n", a.label, a.pos / a.stepsPerUnit,
                      a.unit, a.maxUnits, a.unit, limitRaw(a) ? "PRESSED" : "released");
      else
        Serial.printf("  %-13s %-38s switch %s\n", a.label, a.enabled ? "NOT zeroed" : "off in the settings",
                      limitRaw(a) ? "PRESSED" : "released");
    }
  } else {
    Serial.println("  steppers: turned off in the settings (STEPPERS_ON = false)");
  }
  if (!SERVOS_ON)      Serial.println("  servos:   turned off in the settings (SERVOS_ON = false)");
  else if (!pcaFound)  Serial.println("  servos:   PCA9685 not found");
  else {
    for (int i = 0; i < NUM_SERVOS; i++)
      Serial.printf("  %-13s %-10s at %4.0f us   limits %4.0f-%4.0f us\n", servos[i].label,
                    servos[i].zeroed ? "zeroed," : "NOT zeroed", servos[i].us, servos[i].minUs, servos[i].maxUs);
  }
}

void runCommand(const char* text) {
  char cmd[12] = "", arg1[16] = "", arg2[16] = "";
  const int n = sscanf(text, "%11s %15s %15s", cmd, arg1, arg2);
  if (n < 1) return;

  // Moving one part: "j1 15" (relative) or "j1 to 90" (absolute). Same for z, j2, wrist, grip.
  const int mAx = findAxis(cmd), mSv = findServo(cmd);
  if (mAx >= 0 || mSv >= 0) {
    if (mAx >= 0 && !STEPPERS_ON) { Serial.println("steppers are turned off in the settings (STEPPERS_ON = false)"); return; }
    if (mSv >= 0 && !SERVOS_ON)   { Serial.println("servos are turned off in the settings (SERVOS_ON = false)");     return; }
    float v;
    const bool absolute = (n == 3 && !strcmp(arg1, "to") && parseFloat(arg2, v));
    const bool relative = (n == 2 && parseFloat(arg1, v));
    if (!absolute && !relative) {
      Serial.printf("usage: %s N  (move by N %s)   or   %s to N\n", cmd, mAx >= 0 ? axes[mAx].unit : "us", cmd);
      return;
    }
    if (mAx >= 0) {
      Axis& a = axes[mAx];
      moveAxisTo(a, absolute ? v : a.pos / a.stepsPerUnit + v);
    } else {
      moveServoTo(mSv, absolute ? v : servos[mSv].us + v);
    }
    return;
  }

  if (!strcmp(cmd, "zero")) {
    if (n == 1) { zeroAll(); return; }
    if (!strcmp(arg1, "servos")) {
      for (int k = 0; k < NUM_PARTS; k++)
        if (SEQUENCE[k] >= P_WRIST && !doPart(SEQUENCE[k])) break;
      return;
    }
    const int ax = findAxis(arg1), sv = findServo(arg1);
    if (ax >= 0)      doPart(ax);
    else if (sv >= 0) doPart(P_WRIST + sv);
    else Serial.println("usage: zero   or   zero z|j1|j2|wrist|grip|servos");
  }
  else if (!strcmp(cmd, "max") && n == 2) setLimit(true, arg1);
  else if (!strcmp(cmd, "min") && n == 2) setLimit(false, arg1);
  else if (!strcmp(cmd, "limits")) printLimits();
  else if (!strcmp(cmd, "center") || !strcmp(cmd, "centre")) {
    if (n == 1) { centerAll(); printWhere(); return; }
    const int ca = findAxis(arg1), cs = findServo(arg1);
    if (ca >= 0 && STEPPERS_ON)    moveAxisTo(axes[ca], 0.5f * axes[ca].maxUnits);
    else if (cs >= 0 && SERVOS_ON) moveServoTo(cs, centreOf(servos[cs]));
    else Serial.println("usage: center   or   center z|j1|j2|wrist|grip");
  }
  else if (!strcmp(cmd, "scan")) {
    if (n == 2 && !strcmp(arg1, "restart")) scanIdx = 0;
    else if (n == 2) { Serial.println("usage: scan   or   scan restart"); return; }
    runScan();
  }
  else if (!strcmp(cmd, "camera")) watchCamera();
  else if (!strcmp(cmd, "views")) printViews();
  else if (!strcmp(cmd, "view") && n == 2) {               // record the arm's current pose as a view
    const int v = findView(arg1);
    if (v < 0) { Serial.print("no view called that. Views:"); for (int k = 0; k < NUM_VIEWS; k++) Serial.printf(" %s", views[k].name); Serial.println(); return; }
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    views[v].j1 = axes[AX_J1].pos / axes[AX_J1].stepsPerUnit;
    views[v].j2 = axes[AX_J2].pos / axes[AX_J2].stepsPerUnit;
    views[v].wristUs = servos[0].us;
    Serial.printf("view %s = J1 %.1f, J2 %.1f deg, wrist %.0f us (type views to print all of them for pasting)\n",
                  views[v].name, views[v].j1, views[v].j2, views[v].wristUs);
  }
  else if (!strcmp(cmd, "go") && n == 2) {                 // move J1, J2, wrist to a view at the current height
    const int v = findView(arg1);
    if (v < 0) { Serial.println("usage: go left   (or any view name)"); return; }
    moveArmTogether(views[v].j1, views[v].j2, views[v].wristUs);
  }
  else if (!strcmp(cmd, "switches")) watchSwitches();
  else if (!strcmp(cmd, "where")) printWhere();
  else printHelp();
}

// Collects one typed line. Works with any "line ending" setting in the Serial Monitor.
bool readLine() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    lastCharMs = millis();
    if (c == '\r' || c == '\n') {
      if (lineLen > 0) { line[lineLen] = 0; lineLen = 0; return true; }
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = (char)tolower(c);
    }
  }
  if (lineLen > 0 && millis() - lastCharMs > 100) { line[lineLen] = 0; lineLen = 0; return true; }
  return false;
}

// ------------------------------ setup / loop ------------------------------

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nHarvester: zero, recentre, scan (no stepper library)");
  if (CAMERA_ON) Serial2.begin(VISION_BAUD, SERIAL_8N1, PIN_VISION_RX, PIN_VISION_TX);
  for (int v = 0; v < NUM_VIEWS; v++) views[v] = VIEWS[v];

  for (int i = 0; i < NUM_AXES; i++) {
    Axis& a = axes[i];
    if (STEPPERS_ON) {
      pinMode(a.stepPin, OUTPUT);
      pinMode(a.dirPin, OUTPUT);
      digitalWrite(a.stepPin, LOW);
      digitalWrite(a.dirPin, LOW);
    }
    pinMode(a.limitPin, INPUT_PULLUP);
  }

  if (SERVOS_ON) {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.beginTransmission(PCA_ADDR);
    pcaFound = (Wire.endTransmission() == 0);
    if (pcaFound) {
      pwm.begin();
      pwm.setPWMFreq(50);        // same setup as the calibration sketch, so the microsecond values match
      delay(10);
    }
  }

  uint8_t listed = 0;            // every part must appear in SEQUENCE exactly once
  for (int k = 0; k < NUM_PARTS; k++) listed |= (uint8_t)(1 << SEQUENCE[k]);
  if (listed != 0x1F) {
    Serial.println("!! SEQUENCE must list P_WRIST, P_GRIP, AX_J2, AX_J1 and AX_Z exactly once each. Nothing will move.");
    while (true) delay(1000);
  }

  if (STEPPERS_ON) {
    Serial.printf("Microstepping %d = %.0f steps per motor turn. Search speeds:\n", MICROSTEPS, STEPS_PER_MOTOR_REV);
    for (int i = 0; i < NUM_AXES; i++) {
      const Axis& a = axes[i];
      const float rate = a.fast * a.stepsPerUnit;
      const long  give = toSteps(a, a.range * SEARCH_MARGIN);
      Serial.printf("  %-13s %.0f %s/s = %.0f steps/s, gives up after %.0f %s (about %.0f s)\n",
                    a.label, a.fast, a.unit, rate, give / a.stepsPerUnit, a.unit, give / rate);
    }
  }
  Serial.printf("Starting in %lu s - keep a hand near the motor power switch.\n", (unsigned long)(START_DELAY_MS / 1000));
  delay(START_DELAY_MS);
  stopRequested();               // ignore anything typed during the pause

  zeroAll();
  printHelp();
  bool allZeroed = true;
  for (int i = 0; i < NUM_AXES; i++) if (!axes[i].zeroed) allZeroed = false;
  if (SCAN_AFTER_ZERO && allZeroed) runScan();
}

void loop() {
  if (readLine()) runCommand(line);
}