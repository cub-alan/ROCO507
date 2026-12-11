/*
  Vertical-farm harvester - ZERO, SCAN, then TRACK THE TOMATO, MOVE UP TO IT AND CUT (wireless camera link)
  ESP32 WROOM + 3x DRV8825 + PCA9685 + 2x MG996R + 3 limit switches
  + camera board (XIAO ESP32S3 Sense running tomato_vision_wireless) over the air (ESP-NOW). No camera wire.

  This is arm_scan (same zeroing, limits, recentring, jog commands, scan pattern and settings) with:
    - the serial wire from the camera replaced by ESP-NOW radio packets,
    - the placeholder pick replaced by a real one.
  No stepper library: STEP and DIR pulses are made directly in this sketch. Servos: Adafruit PWM Servo Driver.
  Put this file in a folder called arm_track_cut.

  THE SWEEP
    At each height in SCAN_LEVELS_MM: J1 centred, J2 and the wrist at their limits to look at the RIGHT side, hold
    DWELL_MS (3 s) while the camera checks for red; then the same for the LEFT side. Then the arm centres, Z moves up
    to the next height, and both sides are checked again. After the top height: all joints centred, scissors closed,
    Z back down to zero, wait PASS_PAUSE_MS, and the next pass starts.

  WHEN RED IS SPOTTED (or when you type pick)
    1. The arm stops, checks the red is really there, and OPENS the scissors.
    2. Look, move, look, move ... using Z, J1, J2 and the wrist, it brings the blades over and above the tomato:
       each look the camera measures where the tomato is (its known size, BALL_DIAMETER_MM, is the ruler), the arm
       model works out a camera position nearer to it and pointing at it, and the joints move a small step there.
       J1 swings the whole arm out, so it does most of the reaching. While still far off, the blades are kept
       APPROACH_LIFT_MM higher than the cut point, so they come in above the fruit.
       At the very first pick it nudges J1 and the wrist to find which way the wrist turns and whether the picture
       is mirrored (it prints two lines to paste into WRIST_TURN / LATERAL_SIGN to skip that next time).
    3. The camera board sends the CUT command when the tomato sits on the TAUGHT cut point. The blades only reach a
       little past the camera, so that point is taught CUT_PUSH_MM short of the stem (see below). The arm then
       pushes CUT_PUSH_MM straight in (blades onto the stem), CLOSES the scissors, RELEASES them, and backs out
       CUT_PUSH_MM again.
    4. It checks for red where the tomato was. Still there = not cut: it lines up and cuts again, up to three cuts
       in all (CUT_RETRIES = 2). Gone = cut.
    5. Then the arm goes back to exactly where it was in the sweep and carries on.
    It also gives up on a tomato (and carries on) if it loses sight of it, it is out of reach, or PICK_TIMEOUT_MS
    passes. The last line printed says why.

  TEACHING THE CUT POINT (once, with the camera page open)
    1. Hang the tomato the way it will hang. Jog the arm (z, j1, j2, wrist) until the OPEN blades are round the
       stem just above the fruit, the stem deep in the blades.
    2. Type  back 25  (the same number as CUT_PUSH_MM): the camera moves 25 mm straight back.
    3. Press "Set cut point here" on the camera page.
    From then on the arm lines up on that spot and pushes the last 25 mm in to cut.

  FIRST TIME: CHECK IN THIS ORDER (hand near the motor power switch)
    1. Both boards on. This one prints "Camera link: hearing the camera board on channel N" within a few seconds.
       If not: same LINK_ID in both sketches? ESPNOW_ENABLED true on the camera board?
    2. Type camera. Move the tomato: ex goes + when it moves right, ey goes + when it moves down, size grows as it
       comes closer. The printed distance should roughly match a ruler: if not, measure BALL_DIAMETER_MM properly,
       then adjust CAMERA_HFOV_DEG (distance too SHORT -> lower it).
    3. MEASURE STRAIGHT (the pick works everything out from it): type straight. The arm goes to what the model
       calls dead straight out from the lead screw. If it isn't (look from above), jog j1 / j2 / wrist until link 1,
       link 2 and the camera are in one straight line, then type set straight and paste the three lines it prints.
       Then go right / go left and type where each time: the direction it prints for the camera should match where
       the camera really points (0 = straight out, +90 = left, -90 = right). If not, the pick will steer badly.
    4. Jog the arm so the camera faces the tomato about 20 cm away, then type pick. The first time it nudges J1
       and the wrist and prints which way the wrist turns and whether the picture is mirrored, with the two lines
       to paste in to skip that next time. Then one line per look with the J1 / J2 / wrist move it chose.
       Tomato low but Z goes up? flip VERTICAL_SIGN. If it stops, the last line says why.
    5. Then scan (or reset: it scans by itself after zeroing).

  THE ZEROING, THE COMMANDS AND THE LIMITS work exactly as in arm_scan.

  ON RESET (after a 3 s pause): wrist, scissors (closed), joint 2, joint 1, Z are zeroed and moved, in SEQUENCE
  order. Positive = away from each switch:
         Z : zero at the base,              positive = up
         J1: zero at the anticlockwise end, positive = clockwise
         J2: zero at the anticlockwise end, positive = clockwise   (checked on the arm, seen from above)

  COMMANDS (Serial Monitor, 115200 baud, any line-ending setting)
    scan / scan restart    start or carry on scanning / start from the beginning
    pick                   track, approach and cut the tomato the camera sees now, from where the arm is
    camera                 show what the camera board reports, live (ex, ey, size, distance, cut, channel)
    where                  what is zeroed, switches, servos, and where the camera is and which way it points
    back MM / forward MM   move the camera straight back / forward (used when teaching the cut point)
    straight / set straight   check / measure the arm's straight position (the pick's geometry depends on it)
    go left / view left / views     move to / teach / print the scan views
    zero, zero j2, zero servos, center, center j1, switches, help
    z 10, j1 15, j2 -5, wrist 50, grip 20 (relative) or  j1 to 90 (absolute)
    max z, min wrist, limits ...    finding the limits, as in arm_zero
  While it scans: t = pretend a tomato was seen, any other key = pause.
  TO STOP: send any character while something is moving.

  HARDWARE (same as the other harvester sketches)
    - DRV8825: RESET and SLEEP tied together AND to 3.3 V, ENABLE unconnected, VMOT 8.2-45 V with 100 uF,
      Vref about 0.4 V. MICROSTEPS 16 = M2 to 3.3 V. Share GND between the ESP32, the drivers and the motor supply.
    - Limit switch boards: signal + GND only (VCC removed); the internal pull-ups do the rest.
    - Servos on their own 5-6 V supply to the PCA9685 V+ terminal. PCA9685 VCC to 3.3 V. Shared GND.
    - The radio makes the WROOM draw short current peaks: power it from a supply that can take them (USB is fine).
    - No wire is needed between the two boards any more (GPIO16 is free).

  BOARD: "ESP32 Dev Module" (ESP32 board package 2.x or 3.x). LIBRARY: Adafruit PWM Servo Driver Library.
*/

#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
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
const uint8_t PIN_LIM_J1 = 13;   // joint 1 switch, anticlockwise end
const uint8_t PIN_LIM_J2 = 12;   // joint 2 switch, clockwise end
const uint8_t LIMIT_PRESSED_LEVEL = LOW;   // pin --- switch --- GND with the internal pull-up

// ---- Mechanics ----
// MICROSTEPS must match how M0-M2 are wired on ALL THREE DRV8825s (16 = M2 to 3.3 V, M0 and M1 unconnected).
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
const float Z_FAST  = 6.0f,  Z_SLOW  = 1.5f,  Z_BACKOFF_MM   = 3.0f;
const float J1_FAST = 30.0f, J1_SLOW = 7.5f,  J1_BACKOFF_DEG = 3.0f;
const float J2_FAST = 30.0f, J2_SLOW = 7.5f,  J2_BACKOFF_DEG = 3.0f;
const float BACKOFF_SPEED_FACTOR = 1.0f;   // the final back-off runs at FAST x this

// ---- Ramp (in FULL steps, multiplied by MICROSTEPS for you) ----
const float START_SPEED   = 40.0f;   // full steps/s: every move starts at no more than this
const float DEFAULT_ACCEL = 400.0f;  // full steps/s per second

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

// ---- Limits: how far each part may move. Measured on the arm on 10 Dec 2026 with the jog commands. ----
const float Z_MAX_MM     = 250.0f;    // highest the carriage should go above zero
const float J1_MAX_DEG   = 180.0f;    // furthest joint 1 should turn (clockwise) from its zero
const float J2_MAX_DEG   = 175.0f;    // furthest joint 2 should turn (clockwise) from its zero
const float WRIST_MIN_US = 750.0f,  WRIST_MAX_US = 2250.0f;   // wrist servo travel (1500 -750 / +750)
const float GRIP_OPEN_US = 1120.0f;   // scissors widest open (1500 - 380). Closed end = GRIP_CLOSED_US above

// ---- Moving after zeroing ----
const bool CENTER_AFTER_ZERO = true;   // false = each part just zeros, nothing moves on to a centre
const bool WRIST_SWEEP       = true;   // after zeroing, the wrist swings to its min and max before centring
const bool CENTER_Z          = false;  // false = Z stays at zero after zeroing / recentring

// ---- Scan pattern ----
const bool SCAN_AFTER_ZERO = true;    // start scanning by itself once zeroing (and recentring) has finished
const bool SCAN_LOOP       = true;    // after the top height, go back to the start and scan again
const uint32_t PASS_PAUSE_MS = 3000;   // after a pass: back to the base, every joint centred, wait this long, go again
const float SCAN_LEVELS_MM[] = {Z_MAX_MM * 1.0f / 3.0f, Z_MAX_MM * 2.0f / 3.0f, Z_MAX_MM};
struct View { const char* name; float j1, j2, wristUs; };
const float J1_SCAN_DEG = J1_MAX_DEG * 0.5f;   // J1's centre (90 deg with J1_MAX_DEG = 180)
// The two sides of the sweep: J1 centred, J2 and the wrist at their LIMITS (the measured J2_MAX_DEG / zero and
// WRIST_MIN_US / WRIST_MAX_US). If a side points the camera away from the plants, swap the two wrist values.
// To fine-tune: go right, jog, view right (same for left), then views prints lines to paste here.
const View VIEWS[] = {
  //  name      J1 deg        J2 deg        wrist us
  { "right",  J1_SCAN_DEG,  J2_MAX_DEG,   WRIST_MIN_US },   // first side it looks at, at every height
  { "left",   J1_SCAN_DEG,  0.0f,         WRIST_MAX_US },
};
const uint32_t DWELL_MS     = 3000;   // how long to hold each side while the camera checks for red
const bool     WATCH_WHILE_MOVING = false;  // true = also react to red seen while swinging / moving up
const int      MAX_PICKS_PER_VIEW = 2;      // after this many picks at one view, move on to the next

// ---- Wireless camera link (ESP-NOW) ----
const bool     CAMERA_ON       = true;    // false = ignore the camera board (only t works)
const uint8_t  LINK_ID         = 7;       // must match LINK_ID in tomato_vision_wireless
const uint8_t  LINK_CHANNEL    = 0;       // 0 = find the camera board's Wi-Fi channel by itself. 1-13 = always use that one.
const uint32_t LINK_HOP_MS     = 150;     // while searching: how long to listen on each channel
const uint32_t LINK_LOST_MS    = 1500;    // nothing heard for this long = link lost, search again
const uint32_t LINK_WAIT_MS    = 3000;    // at the start of a scan, wait up to this long for the camera board
const uint32_t VISION_STALE_MS = 400;     // a camera packet older than this is ignored
const int      TRIGGER_FRAMES  = 2;       // frames with red among the last 5 that stop the sweep (copes with flicker)
const int      CONFIRM_FRAMES  = 3;       // frames with red, arm still, to accept it (not necessarily in a row)
const uint32_t SETTLE_MS       = 300;     // wait after stopping before trusting the camera
const uint32_t CONFIRM_TIMEOUT_MS     = 1500;
const uint32_t FALSE_ALARM_HOLDOFF_MS = 1500;   // after a false alarm, don't react again for this long

// ---- The pick: track the tomato, move up to it, cut on the camera board's command ----
const bool  CUT_ENABLED       = true;     // false = everything except actually closing the scissors on the tomato
const float BALL_DIAMETER_MM  = 50.0f;    // MEASURE your fake tomato: the camera uses it as a ruler
const float CAMERA_HFOV_DEG   = 60.0f;    // camera's left-to-right view angle. Only used to judge distance (see camera)
const float VERTICAL_SIGN     = +1.0f;    // -1 if Z moves AWAY from the tomato (up when it is low)
const float CENTRE_TOL_MM      = 4.0f;    // "lined up" = within this, sideways and up/down
const float APPROACH_CENTRE_MM = 12.0f;   // only move forwards once lined up within this
const float CENTRE_GAIN        = 0.6f;    // fraction of the measured offset corrected per look (1 = all of it, overshoots)
const float MAX_Z_STEP_MM      = 10.0f;   // biggest up/down correction in one go
const float PICK_SPEED_SCALE   = 0.5f;    // joints and Z move at this fraction of their normal speed during a pick
// Steering J1, J2 and the wrist (see "steering by the camera")
const float LATERAL_SIGN       = 0.0f;    // picture mirrored left/right? 0 = find out at the first pick, +1 = no, -1 = yes
const float PROBE_J1_DEG       = 4.0f;    // nudges used to find the directions at the first pick. Bigger = clearer, but
const float PROBE_WRIST_DEG    = 8.0f;    // the tomato must stay in view. (Wrist in servo degrees: 8 deg = about 67 us)
const float PROBE_J1_TAKEUP_DEG = 1.5f;   // J1 is belt driven: a small move first takes up the belt's slack (0 = off)
const float MAX_JOINT_STEP_DEG = 5.0f;    // biggest single joint move per look (the rest follows on the next looks)
const float HEADING_SEARCH_DEG = 45.0f;   // how far off the straight line to the tomato it may come in, to stay inside limits
const float MAX_PLAN_SWING_DEG = 60.0f;   // never plan a J1 / J2 swing bigger than this in one look (elbow flip guard)
const int   MEASURE_FRAMES     = 3;       // camera frames averaged per look (steadier numbers)
const float APPROACH_GAIN        = 0.5f;  // fraction of the remaining distance moved forwards per look
const float APPROACH_MIN_STEP_MM = 3.0f;
const float APPROACH_MAX_STEP_MM = 20.0f; // biggest step nearer per look (smaller = slower but no overshoot)
const float APPROACH_MAX_MM      = 200.0f;   // never go further forwards than this in one pick
const float APPROACH_LIFT_MM     = 15.0f; // while far off, keep the blades this much higher than the cut point, so they
                                          // come in above the fruit. 0 = straight in.
const float LIFT_UNTIL_FACTOR    = 1.4f;  // drop to the cut height once closer than this x the cut distance
const int      PICK_MAX_LOOKS    = 40;
const int      PICK_LOST_LIMIT   = 3;     // looks in a row without the tomato before giving up
const uint32_t PICK_TIMEOUT_MS   = 30000;
const uint32_t LOOK_TIMEOUT_MS   = 1500;  // no camera packet for this long during a pick = give up
const uint32_t CUT_WAIT_MS       = 800;   // looks close enough to us: wait this long for the cut command
const uint32_t CUT_HOLD_MS       = 600;   // keep the scissors shut this long before backing out
// The blades only reach a little past the camera, so the last part is done blind: the camera lines up on the
// taught spot from where it can still see the whole tomato, then the arm pushes CUT_PUSH_MM straight in (blades onto
// the stem), cuts, releases and comes back out by the same amount. Teach the cut point CUT_PUSH_MM back from the stem
// (see "TEACHING THE CUT POINT" at the top).
const float    CUT_PUSH_MM       = 25.0f;
const uint32_t AFTER_PICK_IGNORE_MS = 3000;  // after a pick, ignore sightings for this long

// ---- Checking the cut worked ----
// After each cut (close, release, back out to the lined-up spot) the camera checks for red where the tomato was.
// Still there = not cut: line up and cut again, up to CUT_RETRIES more times (3 cuts in all), then move on.
const int      CUT_RETRIES          = 2;      // extra attempts after the first (2 = up to 3 cuts on one tomato)
const uint32_t VERIFY_SETTLE_MS     = 700;    // after backing out: let a missed tomato stop swinging before looking
const uint32_t VERIFY_WATCH_MS      = 600;    // then watch for this long
const int      VERIFY_MOVE_PERMILLE = 150;    // within this of where it was, and about the same size = still there

// ---- Arm geometry, seen from above: used by the pick to steer, and by the where command. Small errors are corrected
//      by the camera look by look; the wrist direction and picture mirroring are found by the camera if left at 0. ----
// Lengths from arm_kinematics.h (the CAD). Units below are THIS sketch's: degrees from each joint's zero, wrist in us.
const float LINK1_MM  = 103.7f;           // J1 to J2
const float LINK2_MM  = 108.6f;           // J2 to J3 (the wrist)
const float CAMERA_MM = 92.0f;            // J3 to the camera lens
// MEASURE THESE with the straight / set straight commands: everything the pick does is worked out from them.
const float J1_STRAIGHT_DEG   = 90.0f;    // J1 reading when link 1 points straight out from the lead screw
const float J2_STRAIGHT_DEG   = 90.0f;    // J2 reading when link 2 is in line with link 1
const float WRIST_STRAIGHT_US = 1500.0f;  // wrist when the camera is in line with link 2
// Which way each joint turns as its number goes UP, seen from above: +1 = anticlockwise, -1 = clockwise.
const float J1_TURN    = -1.0f;           // J1 positive = clockwise (checked on the arm)
const float J2_TURN    = -1.0f;           // J2 positive = clockwise (checked on the arm: j2 10 turns it clockwise)
const float WRIST_TURN = 0.0f;            // more wrist us = +1 anticlockwise / -1 clockwise. 0 = find out at the first pick

// ---- Speeds for jogging, recentring and the pick (not zeroing) ----
const float Z_MOVE_SPEED  = 10.0f;    // mm/s
const float J1_MOVE_SPEED = 45.0f;    // deg/s
const float J2_MOVE_SPEED = 45.0f;    // deg/s

// ============================ END SETTINGS ============================

const float STEPS_PER_MOTOR_REV = FULL_STEPS_PER_REV * MICROSTEPS;
const float startSpeed = START_SPEED * MICROSTEPS;     // driver steps/s
const float accel      = DEFAULT_ACCEL * MICROSTEPS;   // driver steps/s per s
const float WRIST_US_PER_DEG = (SERVO_MAX_US - SERVO_MIN_US) / 180.0f;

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
enum { S_WRIST = 0, S_GRIP = 1 };
ServoCh servos[NUM_SERVOS] = {
  {"wrist", "Wrist",    CH_WRIST, SERVO_MIN_US, SERVO_MAX_US,   WRIST_ZERO_US, WRIST_MIN_US, WRIST_MAX_US,    0, WRIST_SWEEP, WRIST_ZERO_US, false},
  {"grip",  "Scissors", CH_GRIP,  SERVO_MIN_US, GRIP_CLOSED_US, GRIP_ZERO_US,  GRIP_OPEN_US, GRIP_CLOSED_US, +1, false,       GRIP_ZERO_US,  false},
};

// Types used by functions below. (Defined up here, before any function, because the Arduino IDE adds function
// declarations near the top.)
struct Pose    { float z, j1, j2, wristUs; };   // an arm position: Z mm, J1 / J2 deg from zero, wrist us
struct ArmQ    { float j1, j2, wristUs; };      // the three joints that swing the camera round
struct CamPose { float x, y, h; };              // camera seen from above: mm from J1 (x ahead, y left), h radians (+ = left)
struct TomatoSeen { float rightMm, downMm, dist, size; bool clipped, cut; };   // what the camera measured (mm)
enum { MEAS_OK = 0, MEAS_NOT_FOUND = 1, MEAS_NO_CAMERA = 2, MEAS_USER = 3, MEAS_MOVE_FAILED = 4 };

// The radio packet from the camera board. MUST be identical in tomato_vision_wireless (same fields, same order).
const uint32_t LINK_MAGIC   = 0x544F4D41;       // "TOMA"
const uint8_t  LINK_VERSION = 2;
enum { PKT_FOUND = 1, PKT_CUT = 2, PKT_CLIPPED = 4, PKT_HELD = 8 };   // HELD: lost a moment ago, last position sent
struct __attribute__((packed)) VisionPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  linkId;
  uint8_t  flags;        // PKT_FOUND, PKT_CUT, PKT_CLIPPED (fruit runs off the edge of the picture)
  uint8_t  channel;      // Wi-Fi channel the camera board is on (information only)
  uint32_t frame;
  int16_t  ex, ey;       // tomato centre from the aim point, +right / +down, permille of half the picture width
  int16_t  size;         // tomato width, permille of the picture width
  int16_t  red;          // how red, 0-255
  int16_t  cutSize;      // cut window: at least this big ...
  int16_t  cutSizeMax;   // ... and no bigger than this
};

float speedScale = 1.0f;     // the pick slows the joints down (PICK_SPEED_SCALE)

// ---- scan / camera state ----
enum { STOP_NONE = 0, STOP_USER = 1, STOP_TOMATO = 2, STOP_CUT = 3 };
int  stopWhy  = STOP_NONE;   // why the last move or dwell ended early
bool watching = false;       // true while the scan wants tomato sightings to interrupt it
bool watchingCut = false;    // true while a pick wants the cut command to interrupt moves
bool simTomato = false;      // set by typing t during a scan
bool scanning  = false;      // true while runScan is in charge (keeps the printout short)

// What the radio receive function last got. Written on the Wi-Fi task, read through visionPoll() under the lock.
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
struct RxState {
  VisionPacket pkt;
  uint32_t     rxMs;
  uint32_t     count;        // packets accepted since boot
  int          consec;       // packets in a row with a tomato
  uint8_t      hist;         // found / not found of the last 8 packets, newest in bit 0
  uint8_t      mac[6];       // the camera board it listens to (the first one heard)
  bool         haveMac;
};
RxState rx = {};

// The copy the rest of the sketch uses.
struct Vision {
  uint32_t rxMs;       // millis() when the last camera packet arrived
  bool     found;      // a tomato is in view
  bool     cut;        // the camera board says: close the scissors
  bool     held;       // lost for a frame or two: last known position (counts for spotting, never for steering)
  bool     clipped;    // the fruit runs off the edge of the picture (measurements less certain)
  int      ex, ey;     // from the aim point, +right / +down, permille of half the picture width
  int      size;       // permille of the picture width (bigger = closer)
  int      red;
  int      cutSize, cutSizeMax;   // the cut window
  int      consec;     // packets in a row with found
  int      recent;     // packets with found among the last 5
  int      camChannel;
  uint32_t frame;
  uint32_t lastCount;  // rx.count when last copied
  bool     everSeen;
};
Vision   vis = {};
uint32_t ignoreUntilMs = 0;

volatile uint8_t linkChannel = 1;   // channel this board is listening on
volatile bool    linkLocked  = false;
volatile int     linkEvent   = 0;   // 1 = just found the camera board, 2 = just lost it (printed by visionPoll)

const int NUM_LEVELS    = sizeof(SCAN_LEVELS_MM) / sizeof(SCAN_LEVELS_MM[0]);
const int NUM_VIEWS     = sizeof(VIEWS) / sizeof(VIEWS[0]);
View views[NUM_VIEWS];       // working copy of VIEWS (changed by the view command), filled in setup()
const int NUM_WAYPOINTS = NUM_LEVELS * NUM_VIEWS;
int  scanIdx   = 0;          // the waypoint the scan is heading to / looking from (where it resumes)
int  pickedCount = 0;

enum { PICK_CUT = 0, PICK_MISSED = 1, PICK_ABORT = 2, PICK_GAVE_UP = 3 };   // GAVE_UP = cut tried, tomato still there

char     line[64];
uint8_t  lineLen = 0;
uint32_t lastCharMs = 0;

// defined further down
void printWhere();
void centerAll();
bool moveAxisTo(Axis& a, float units);
bool moveServoTo(int si, float us);
float centreOf(const ServoCh& sv);
ArmQ currentArmQ();
CamPose camForward(const ArmQ& q);
void visionPoll();
bool lookAfterSettle();
bool moveArmTogether(float j1, float j2, float wristUs);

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

bool allZeroed() {
  for (int i = 0; i < NUM_AXES; i++) if (!axes[i].zeroed) return false;
  return true;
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

// ------------------------------ wireless camera link ------------------------------

// Runs on the Wi-Fi task for every packet heard. Kept short: check it, copy it, count it.
void onCameraPacket(const uint8_t* mac, const uint8_t* data, int len) {
  if (len != (int)sizeof(VisionPacket)) return;
  VisionPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != LINK_MAGIC || p.version != LINK_VERSION || p.linkId != LINK_ID) return;   // not ours
  portENTER_CRITICAL(&rxMux);
  if (!rx.haveMac) { memcpy(rx.mac, mac, 6); rx.haveMac = true; }
  if (memcmp(mac, rx.mac, 6) == 0) {                         // only the camera board it locked on to
    rx.pkt    = p;
    rx.rxMs   = millis();
    rx.count++;
    rx.consec = (p.flags & PKT_FOUND) ? rx.consec + 1 : 0;
    rx.hist   = (uint8_t)((rx.hist << 1) | ((p.flags & (PKT_FOUND | PKT_HELD)) ? 1 : 0));   // flicker-filled
  }
  portEXIT_CRITICAL(&rxMux);
}

void setChannel(uint8_t ch) {
  if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) linkChannel = ch;
}

// Background task: while nothing is heard, step through channels 1-13 until the camera board turns up.
void linkTask(void*) {
  uint32_t lastHop = 0;
  for (;;) {
    uint32_t last, count;
    portENTER_CRITICAL(&rxMux);
    last = rx.rxMs;
    count = rx.count;
    portEXIT_CRITICAL(&rxMux);
    const uint32_t now = millis();
    const bool heard = count > 0 && (now - last) < LINK_LOST_MS;
    if (heard) {
      if (!linkLocked) { linkLocked = true; linkEvent = 1; }
    } else {
      if (linkLocked) { linkLocked = false; linkEvent = 2; }
      if (LINK_CHANNEL == 0 && now - lastHop >= LINK_HOP_MS) {
        lastHop = now;
        setChannel(linkChannel % 13 + 1);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void linkStart() {
  if (!CAMERA_ON) return;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);              // radio on, but never joins a network
  WiFi.setAutoReconnect(false);
  WiFi.disconnect();
  WiFi.setSleep(false);             // power saving would make it miss packets
  if (esp_now_init() != ESP_OK) {
    Serial.println("!! ESP-NOW did not start - no camera link (scan still runs, only t finds tomatoes)");
    return;
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_now_register_recv_cb([](const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    onCameraPacket(info->src_addr, data, len);
  });
#else
  esp_now_register_recv_cb([](const uint8_t* mac, const uint8_t* data, int len) {
    onCameraPacket(mac, data, len);
  });
#endif
  setChannel(LINK_CHANNEL ? LINK_CHANNEL : 1);
  xTaskCreatePinnedToCore(linkTask, "cameraLink", 3072, nullptr, 1, nullptr, 0);
  Serial.printf("Camera link: ESP-NOW, link id %d, %s. This board's MAC: %s\n", LINK_ID,
                LINK_CHANNEL ? "fixed channel" : "searching channels 1-13", WiFi.macAddress().c_str());
}

// Copies the newest camera packet (if there is a new one) into vis. Cheap: called on every motor step.
void visionPoll() {
  if (!CAMERA_ON) return;
  portENTER_CRITICAL(&rxMux);
  if (rx.count != vis.lastCount) {
    const VisionPacket& p = rx.pkt;
    vis.lastCount  = rx.count;
    vis.rxMs       = rx.rxMs;
    vis.found      = (p.flags & PKT_FOUND) != 0;
    vis.cut        = (p.flags & PKT_CUT) != 0;
    vis.held       = (p.flags & PKT_HELD) != 0;
    vis.clipped    = (p.flags & PKT_CLIPPED) != 0;
    vis.ex         = p.ex;
    vis.ey         = p.ey;
    vis.size       = p.size;
    vis.red        = p.red;
    vis.cutSize    = p.cutSize;
    vis.cutSizeMax = p.cutSizeMax;
    vis.frame      = p.frame;
    vis.camChannel = p.channel;
    vis.consec     = rx.consec;
    vis.recent     = __builtin_popcount(rx.hist & 0x1F);
    vis.everSeen   = true;
  }
  portEXIT_CRITICAL(&rxMux);

  if (linkEvent) {
    const int e = linkEvent;
    linkEvent = 0;
    if (e == 1) Serial.printf("Camera link: hearing the camera board on channel %d (%02X:%02X:%02X:%02X:%02X:%02X)\n",
                              linkChannel, rx.mac[0], rx.mac[1], rx.mac[2], rx.mac[3], rx.mac[4], rx.mac[5]);
    else        Serial.println("Camera link: lost - searching the channels again");
  }
}

// Start counting "frames in a row" from now.
void resetConsec() {
  portENTER_CRITICAL(&rxMux);
  rx.consec = 0;
  rx.hist = 0;
  portEXIT_CRITICAL(&rxMux);
  vis.consec = 0;
  vis.recent = 0;
}

// Forgets the last packet, so only packets that arrive from now on can trigger anything.
void visionFlush() {
  if (!CAMERA_ON) return;
  portENTER_CRITICAL(&rxMux);
  rx.consec = 0;
  rx.hist = 0;
  vis.lastCount = rx.count;
  portEXIT_CRITICAL(&rxMux);
  vis.consec = 0;
  vis.recent = 0;
  vis.found = false;
  vis.cut = false;
}

bool visionFresh() { return vis.everSeen && (int32_t)(millis() - vis.rxMs) < (int32_t)VISION_STALE_MS; }

// Distance to the tomato from its size in the picture (needs BALL_DIAMETER_MM and CAMERA_HFOV_DEG).
float distanceFromSize(float sizePermille) {
  const float k = 2.0f * tanf(0.5f * CAMERA_HFOV_DEG * DEG_TO_RAD);
  return BALL_DIAMETER_MM * 1000.0f / (k * fmaxf(sizePermille, 1.0f));
}

// True when a tomato should interrupt the scan: typed t, or the camera has seen red in TRIGGER_FRAMES of the last
// 5 frames (not necessarily in a row: detection often flickers in and out, especially at the edge of the picture).
bool tomatoSeen() {
  if (simTomato) return true;
  return CAMERA_ON && (int32_t)(millis() - ignoreUntilMs) >= 0 && visionFresh() && vis.recent >= TRIGGER_FRAMES;
}

bool cutCommanded() { return CAMERA_ON && visionFresh() && vis.cut; }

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
  if (stopWhy == STOP_NONE && watchingCut && cutCommanded()) stopWhy = STOP_CUT;
  return stopWhy != STOP_NONE;
}

const char* stopText() {
  switch (stopWhy) {
    case STOP_TOMATO: return " (TOMATO SEEN)";
    case STOP_CUT:    return " (CUT COMMAND)";
    case STOP_USER:   return " (stopped by you)";
    default:          return "";
  }
}

// Moves a zeroed stepper to `units` (mm or deg from zero), with a ramp up and down.
// Allowed from 0 to the axis's full travel. Stops early (smoothly) if checkStop() says so, or if it touches its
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

  const float vMax = a.moveSpeed * a.stepsPerUnit * speedScale;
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

// Ramps a servo to `us`, kept inside its hard limits. Returns false if checkStop() stopped it.
bool moveServoTo(int si, float us) {
  ServoCh& sv = servos[si];
  if (!pcaFound) { Serial.println("PCA9685 not found - no servo output"); return false; }
  const float wanted = us;
  us = constrain(us, sv.hardMin, sv.hardMax);
  if (us != wanted) Serial.printf("  limited: %s is never sent outside %.0f-%.0f us\n", sv.label, sv.hardMin, sv.hardMax);
  stopWhy = STOP_NONE;
  if (scanning && sv.us == us) return true;      // already there: nothing to say
  const float step = SERVO_SPEED_US_S * 0.02f;   // per 20 ms
  bool stopped = false;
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
  Serial.printf("const float J2_MAX_DEG   = %.1ff;    // furthest joint 2 should turn (clockwise) from its zero\n", axes[AX_J2].maxUnits);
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

// Waypoint k -> which height and which side. Every height: each side in the listed order.
int levelOf(int k) { return k / NUM_VIEWS; }
int viewOf(int k)  { return k % NUM_VIEWS; }
Pose waypointPose(int k) {
  const View& v = views[viewOf(k)];
  return { SCAN_LEVELS_MM[levelOf(k)], v.j1, v.j2, v.wristUs };
}

// Moves J1, J2 and the wrist TOGETHER: they start and finish at the same moment, so the camera sweeps
// smoothly instead of one joint at a time. Each one stays within its own speed, and the whole move ramps up and
// down. Stops (smoothly) if checkStop() says so.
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
      vs = fminf(vs, ax[i]->moveSpeed * ax[i]->stepsPerUnit * speedScale / labs(dist[i]));
      as = fminf(as, accel / labs(dist[i]));
    }
  }
  ServoCh& w = servos[0];
  const bool useWrist = SERVOS_ON && pcaFound;
  const float w0 = w.us;
  const float wd = useWrist ? constrain(wristUs, w.hardMin, w.hardMax) - w0 : 0.0f;
  if (wd != 0.0f) {
    vs = fminf(vs, SERVO_SPEED_US_S * speedScale / fabsf(wd));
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

// Moves to a pose: Z first on its own, then J1, J2 and the wrist together. False if a move was stopped.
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
// The look always lasts a full `ms` of REAL watching: if sightings are being ignored for a moment (just after a false
// alarm or a pick), the look is made longer by that much, so no view is ever skipped.
bool dwell(uint32_t ms) {
  stopWhy = STOP_NONE;
  const uint32_t start = (int32_t)(ignoreUntilMs - millis()) > 0 ? ignoreUntilMs : millis();
  const uint32_t end = start + ms;
  uint32_t last = vis.lastCount, nextReport = millis() + 1000;
  int frames = 0, red = 0;
  while ((int32_t)(end - millis()) > 0) {
    if (checkStop()) return false;
    if (vis.lastCount != last) { last = vis.lastCount; frames++; if (vis.found || vis.held) red++; }
    if (scanning && (int32_t)(millis() - nextReport) >= 0) {   // once a second: is the camera talking, does it see red?
      nextReport += 1000;
      if (frames == 0) Serial.printf("    looking: NO camera packets (link %s, channel %d) - type camera after pausing to check\n",
                                     linkLocked ? "was receiving" : "searching", linkChannel);
      else             Serial.printf("    looking: %d frames this second, red in %d%s\n", frames, red,
                                     (int32_t)(millis() - ignoreUntilMs) < 0 ? " (ignoring sightings for a moment)" : "");
      frames = red = 0;
    }
    delay(1);
  }
  return true;
}

// Waits without reacting to tomatoes. False if you type something.
bool dwellQuiet(uint32_t ms) {
  const uint32_t end = millis() + ms;
  while ((int32_t)(end - millis()) > 0) {
    visionPoll();
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return false; }
    delay(5);
  }
  return true;
}

// The arm has stopped because of a sighting. Wait for it to settle, then the camera must keep seeing the tomato.
bool confirmTomato() {
  if (simTomato) { Serial.println("  (typed t - treating it as a real tomato)"); return true; }
  Serial.printf("  possible tomato (ex %d, ey %d, size %d) - checking with the arm still\n", vis.ex, vis.ey, vis.size);
  const uint32_t settleEnd = millis() + SETTLE_MS;
  while ((int32_t)(settleEnd - millis()) > 0) visionPoll();
  visionFlush();                                      // only count frames from now on
  uint32_t last = vis.lastCount;
  int frames = 0, red = 0;
  const uint32_t giveUp = millis() + CONFIRM_TIMEOUT_MS;
  while ((int32_t)(giveUp - millis()) > 0 && frames < 3 * CONFIRM_FRAMES) {
    visionPoll();
    if (vis.lastCount != last) {
      last = vis.lastCount;
      frames++;
      if (vis.found || vis.held) red++;
      if (red >= CONFIRM_FRAMES) { Serial.printf("  confirmed (red in %d of %d frames)\n", red, frames); return true; }
    }
  }
  Serial.printf("  false alarm (red in only %d of %d frames%s) - carrying on\n", red, frames,
                frames == 0 ? ": NO camera packets arriving" : "");
  ignoreUntilMs = millis() + FALSE_ALARM_HOLDOFF_MS;
  return false;
}

// ------------------------------ camera geometry (seen from above) ------------------------------

ArmQ currentArmQ() {
  return { axes[AX_J1].pos / axes[AX_J1].stepsPerUnit, axes[AX_J2].pos / axes[AX_J2].stepsPerUnit, servos[S_WRIST].us };
}

static float wrapRad(float a) { return atan2f(sinf(a), cosf(a)); }

// Which way the wrist turns (+1 / -1) and whether the picture is mirrored left/right (+1 = not mirrored, -1 =
// mirrored). 0 = not known yet: found by findDirections() at the first pick. Set WRIST_TURN / LATERAL_SIGN to skip that.
float wristTurn = WRIST_TURN;
float imageLat  = LATERAL_SIGN;
float j1Straight = J1_STRAIGHT_DEG, j2Straight = J2_STRAIGHT_DEG, wristStraightUs = WRIST_STRAIGHT_US;   // set straight changes these
bool directionsKnown() { return wristTurn != 0.0f && imageLat != 0.0f; }

// Joint positions -> where the camera is and which way it points, for a given wrist direction.
CamPose camForwardW(const ArmQ& q, float wt) {
  const float t1 = J1_TURN * (q.j1 - j1Straight) * DEG_TO_RAD;
  const float t2 = J2_TURN * (q.j2 - j2Straight) * DEG_TO_RAD;
  const float t3 = wt * (q.wristUs - wristStraightUs) / WRIST_US_PER_DEG * DEG_TO_RAD;
  CamPose c;
  c.x = LINK1_MM * cosf(t1) + LINK2_MM * cosf(t1 + t2) + CAMERA_MM * cosf(t1 + t2 + t3);
  c.y = LINK1_MM * sinf(t1) + LINK2_MM * sinf(t1 + t2) + CAMERA_MM * sinf(t1 + t2 + t3);
  c.h = wrapRad(t1 + t2 + t3);
  return c;
}

CamPose camForward(const ArmQ& q) { return camForwardW(q, wristTurn != 0.0f ? wristTurn : 1.0f); }

// Wanted camera position and direction -> joint positions. Of the two elbow choices it takes the one nearest
// `from`. False if out of reach or a joint would go past its limit.
bool camInverse(const CamPose& c, const ArmQ& from, ArmQ& out) {
  const float wt = wristTurn != 0.0f ? wristTurn : 1.0f;
  const float wx = c.x - CAMERA_MM * cosf(c.h);       // step back from the camera to the wrist
  const float wy = c.y - CAMERA_MM * sinf(c.h);
  float c2 = (wx * wx + wy * wy - LINK1_MM * LINK1_MM - LINK2_MM * LINK2_MM) / (2.0f * LINK1_MM * LINK2_MM);
  if (c2 > 1.0f || c2 < -1.0f) return false;
  const float bend = acosf(c2);

  bool found = false;
  float bestCost = 1.0e9f;
  for (int side = -1; side <= 1; side += 2) {
    const float t2 = side * bend;
    const float t1 = wrapRad(atan2f(wy, wx) - atan2f(LINK2_MM * sinf(t2), LINK1_MM + LINK2_MM * cosf(t2)));
    const float t3 = wrapRad(c.h - t1 - t2);
    ArmQ q;
    q.j1      = j1Straight + t1 * RAD_TO_DEG / J1_TURN;
    q.j2      = j2Straight + t2 * RAD_TO_DEG / J2_TURN;
    q.wristUs = wristStraightUs + t3 * RAD_TO_DEG / wt * WRIST_US_PER_DEG;
    const float e = 0.05f;
    if (q.j1 < -e || q.j1 > axes[AX_J1].maxUnits + e) continue;
    if (q.j2 < -e || q.j2 > axes[AX_J2].maxUnits + e) continue;
    if (q.wristUs < servos[S_WRIST].minUs - 0.5f || q.wristUs > servos[S_WRIST].maxUs + 0.5f) continue;
    q.j1      = constrain(q.j1, 0.0f, axes[AX_J1].maxUnits);
    q.j2      = constrain(q.j2, 0.0f, axes[AX_J2].maxUnits);
    q.wristUs = constrain(q.wristUs, servos[S_WRIST].minUs, servos[S_WRIST].maxUs);
    // A big swing for a small move means the elbow would flip over: not wanted.
    if (fabsf(q.j1 - from.j1) > MAX_PLAN_SWING_DEG || fabsf(q.j2 - from.j2) > MAX_PLAN_SWING_DEG) continue;
    const float cost = fabsf(q.j1 - from.j1) + fabsf(q.j2 - from.j2) + fabsf(q.wristUs - from.wristUs) / WRIST_US_PER_DEG;
    if (cost < bestCost) { bestCost = cost; out = q; found = true; }
  }
  return found;
}

// ------------------------------ steering by the camera ------------------------------
// Each look the camera measures the tomato: how far away it is and how far right of / below the aim point, in mm
// (its known size is the ruler). With the arm model above that gives where the tomato is, seen from above. The arm
// then works out a camera position nearer to it, ON THE LINE TO THE TOMATO AND POINTING AT IT, and the J1, J2 and
// wrist angles for that. J1 is what swings the whole arm out towards a plant at the side, so it does most of the
// approaching. If that exact heading can't be reached (a joint or the wrist at its limit), headings either side are
// tried until one fits. After every move it measures again, so small errors in the model are corrected as it goes.
// The model can't know which way the wrist turns or whether the picture is mirrored: at the first pick it nudges
// J1 and the wrist and works that out from how the tomato moved (findDirections). Set WRIST_TURN / LATERAL_SIGN to
// the values it prints to skip that next time.

// Where the tomato is (seen from above, mm from J1), from a measurement taken at pose q.
void tomatoXY(const ArmQ& q, const TomatoSeen& t, float lat, float wt, float& tx, float& ty) {
  const CamPose c = camForwardW(q, wt);
  tx = c.x + t.dist * cosf(c.h) + lat * t.rightMm * sinf(c.h);
  ty = c.y + t.dist * sinf(c.h) - lat * t.rightMm * cosf(c.h);
}

// What the camera would measure, from pose q, of a tomato at (tx, ty).
void predictSeen(const ArmQ& q, float lat, float wt, float tx, float ty, float& right, float& dist) {
  const CamPose c = camForwardW(q, wt);
  const float dx = tx - c.x, dy = ty - c.y;
  dist  = dx * cosf(c.h) + dy * sinf(c.h);
  right = lat * (dx * sinf(c.h) - dy * cosf(c.h));
}

// J1, J2 in degrees from zero; i = 2 is the wrist, in servo degrees.
void jointLimits(int i, float& lo, float& hi) {
  if (i == 0)      { lo = 0.0f; hi = axes[AX_J1].maxUnits; }
  else if (i == 1) { lo = 0.0f; hi = axes[AX_J2].maxUnits; }
  else             { lo = servos[S_WRIST].minUs / WRIST_US_PER_DEG; hi = servos[S_WRIST].maxUs / WRIST_US_PER_DEG; }
}

// Waits for the arm to settle, then averages up to MEASURE_FRAMES fresh frames.
int measureTomato(TomatoSeen& t) {
  if (!lookAfterSettle()) return stopWhy == STOP_USER ? MEAS_USER : MEAS_NO_CAMERA;
  float ex = 0.0f, ey = 0.0f, size = 0.0f;
  int found = 0, frames = 0;
  t.clipped = false;
  t.cut = false;
  uint32_t last = vis.lastCount;
  bool fresh = true;                                    // the frame lookAfterSettle just got counts as the first
  const uint32_t giveUp = millis() + LOOK_TIMEOUT_MS;
  while (found < MEASURE_FRAMES && frames < 3 * MEASURE_FRAMES) {   // copes with detection flickering in and out
    visionPoll();
    if (fresh || vis.lastCount != last) {
      fresh = false;
      last = vis.lastCount;
      frames++;
      if (vis.cut) { t.cut = true; return MEAS_OK; }
      if (vis.found) { ex += vis.ex; ey += vis.ey; size += vis.size; found++; if (vis.clipped) t.clipped = true; }
    }
    if ((int32_t)(millis() - giveUp) >= 0) break;
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return MEAS_USER; }
  }
  if (found == 0) return MEAS_NOT_FOUND;
  size = fmaxf(size / found, 1.0f);
  const float mmPer = BALL_DIAMETER_MM / (2.0f * size);
  t.size    = size;
  t.rightMm = (ex / found) * mmPer;
  t.downMm  = VERTICAL_SIGN * (ey / found) * mmPer;
  t.dist    = distanceFromSize(size);
  return MEAS_OK;
}

int moveAndMeasure(const ArmQ& q, TomatoSeen& t) {
  if (!moveArmTogether(q.j1, q.j2, q.wristUs)) return stopWhy == STOP_USER ? MEAS_USER : MEAS_MOVE_FAILED;
  return measureTomato(t);
}

// First pick only: nudge J1, then the wrist, and see which wrist direction and picture orientation explain how the
// tomato moved. t is the measurement before; afterwards it holds the latest one. Returns a MEAS_ code.
int findDirections(TomatoSeen& t) {
  Serial.println("  finding which way the wrist turns and whether the picture is mirrored (first pick only) ...");
  const bool wasWatching = watchingCut;
  watchingCut = false;                                   // don't stop a nudge half way
  int m = MEAS_OK;
  float lo, hi;

  ArmQ qa = currentArmQ();
  TomatoSeen ta = t, tb, tc;
  jointLimits(0, lo, hi);
  const float s1 = (hi - qa.j1 >= qa.j1 - lo) ? 1.0f : -1.0f;
  if (PROBE_J1_TAKEUP_DEG > 0.0f) {                      // J1 is belt driven: take up the slack first
    ArmQ qt = qa;
    qt.j1 += s1 * PROBE_J1_TAKEUP_DEG;
    m = moveAndMeasure(qt, ta);
    if (m != MEAS_OK || ta.cut) { t = ta; watchingCut = wasWatching; return m; }
    qa = currentArmQ();
  }
  ArmQ qb = qa;
  qb.j1 += s1 * PROBE_J1_DEG;
  m = moveAndMeasure(qb, tb);
  if (m != MEAS_OK || tb.cut) { t = tb; watchingCut = wasWatching; return m; }
  qb = currentArmQ();

  jointLimits(2, lo, hi);
  const float wdeg = qb.wristUs / WRIST_US_PER_DEG;
  const float s3 = (hi - wdeg >= wdeg - lo) ? 1.0f : -1.0f;
  ArmQ qc = qb;
  qc.wristUs += s3 * PROBE_WRIST_DEG * WRIST_US_PER_DEG;
  m = moveAndMeasure(qc, tc);
  if (m != MEAS_OK || tc.cut) { t = tc; watchingCut = wasWatching; return m; }
  qc = currentArmQ();
  watchingCut = wasWatching;
  Serial.printf("    J1 %+.0f deg: tomato moved %+.1f mm sideways, %+.1f mm nearer/further\n", s1 * PROBE_J1_DEG,
                tb.rightMm - ta.rightMm, tb.dist - ta.dist);
  Serial.printf("    wrist %+.0f us: tomato moved %+.1f mm sideways, %+.1f mm nearer/further\n",
                s3 * PROBE_WRIST_DEG * WRIST_US_PER_DEG, tc.rightMm - tb.rightMm, tc.dist - tb.dist);

  float best = 1.0e9f, second = 1.0e9f, bestLat = 1.0f, bestWt = 1.0f;
  for (int a = 0; a < 2; a++) {
    const float lat = a ? -1.0f : 1.0f;
    if (LATERAL_SIGN != 0.0f && lat != LATERAL_SIGN) continue;
    for (int b = 0; b < 2; b++) {
      const float wt = b ? -1.0f : 1.0f;
      if (WRIST_TURN != 0.0f && wt != WRIST_TURN) continue;
      float tx, ty, r, d, e = 0.0f;
      tomatoXY(qa, ta, lat, wt, tx, ty);
      predictSeen(qb, lat, wt, tx, ty, r, d);
      e += (r - tb.rightMm) * (r - tb.rightMm) + 0.3f * (d - tb.dist) * (d - tb.dist);
      predictSeen(qc, lat, wt, tx, ty, r, d);
      e += (r - tc.rightMm) * (r - tc.rightMm) + 0.3f * (d - tc.dist) * (d - tc.dist);
      e = sqrtf(e);
      if (e < best) { second = best; best = e; bestLat = lat; bestWt = wt; }
      else if (e < second) second = e;
    }
  }
  wristTurn = bestWt;
  imageLat  = bestLat;
  Serial.printf("  found: more wrist us turns the camera %s, picture %s (fits to %.1f mm; next best %.1f mm)\n",
                wristTurn > 0.0f ? "ANTICLOCKWISE" : "CLOCKWISE", imageLat > 0.0f ? "NOT mirrored" : "MIRRORED", best, second);
  if (second < 1.5f * best)
    Serial.println("  (not a clear answer - if the steering goes wrong, set WRIST_TURN and LATERAL_SIGN by hand)");
  Serial.printf("  to skip this check next time:  const float WRIST_TURN = %+.0ff;   const float LATERAL_SIGN = %+.0ff;\n",
                wristTurn, imageLat);
  t = tc;
  return MEAS_OK;
}

// A camera pose at distance D from the tomato (tx, ty) pointing straight at it. The heading h0 is tried first, then
// headings either side in 5 degree steps up to HEADING_SEARCH_DEG, until J1, J2 and the wrist can all reach it.
bool planLook(float tx, float ty, float D, float h0, const ArmQ& from, ArmQ& out, float& hUsed) {
  const int n = (int)(HEADING_SEARCH_DEG / 5.0f);
  for (int k = 0; k <= n; k++) {
    for (int s = 1; s >= -1; s -= 2) {
      if (k == 0 && s < 0) continue;
      const float h = h0 + s * k * 5.0f * DEG_TO_RAD;
      const CamPose c = { tx - D * cosf(h), ty - D * sinf(h), h };
      if (camInverse(c, from, out)) { hUsed = h; return true; }
    }
  }
  return false;
}

// Moves the camera mm straight back from where it points (negative = forwards). True unless you stopped it.
bool moveAwayFromTomato(float mm) {
  const ArmQ q = currentArmQ();
  const CamPose c = camForward(q);
  const float L = 200.0f;                                  // a point ahead of the camera to keep pointing at
  ArmQ goal;
  float hUsed;
  if (!planLook(c.x + L * cosf(c.h), c.y + L * sinf(c.h), L + mm, c.h, q, goal, hUsed)) return true;
  return moveArmTogether(goal.j1, goal.j2, goal.wristUs) || stopWhy != STOP_USER;
}

// ------------------------------ the pick ------------------------------

// Waits for the first camera packet that arrived at least SETTLE_MS after now (so it shows the arm at rest).
// False if the camera goes quiet or you type something (then stopWhy = STOP_USER).
bool lookAfterSettle() {
  stopWhy = STOP_NONE;
  const uint32_t want   = millis() + SETTLE_MS;
  const uint32_t giveUp = want + LOOK_TIMEOUT_MS;
  while (true) {
    visionPoll();
    if (vis.everSeen && (int32_t)(vis.rxMs - want) >= 0) return true;
    if ((int32_t)(millis() - giveUp) >= 0) return false;
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return false; }
  }
}

// Holds still for up to ms, waiting for the camera board's cut command.
bool waitForCut(uint32_t ms) {
  const uint32_t end = millis() + ms;
  while ((int32_t)(end - millis()) > 0) {
    visionPoll();
    if (cutCommanded()) return true;
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return false; }
  }
  return false;
}

// Look, move, look, move ... until the camera board sends the cut command (returns STEER_READY), or it gives up
// (STEER_FAILED, why says why), or you press a key (STEER_USER). `approached` adds up the forward moves of the
// whole pick, so APPROACH_MAX_MM holds across retries.
enum { STEER_READY = 0, STEER_FAILED = 1, STEER_USER = 2 };

int steerToCut(uint32_t deadline, float& approached, const char*& why) {
  bool  waitedForCut = false, rechecked = false, steppedNearer = false;
  int   lost = 0, wrongWay = 0, stuck = 0, notNearer = 0, outOfReach = 0;
  float prevErr = -1.0f, rangeBefore = 0.0f, stepBefore = 0.0f;
  TomatoSeen t;
  why = "ran out of looks (PICK_MAX_LOOKS)";

  for (int look = 1; look <= PICK_MAX_LOOKS; look++) {
    if ((int32_t)(millis() - deadline) >= 0) { why = "time limit (PICK_TIMEOUT_MS)"; return STEER_FAILED; }
    int m = measureTomato(t);
    if (m == MEAS_USER) return STEER_USER;
    if (m == MEAS_NO_CAMERA) { why = "the camera board stopped sending"; return STEER_FAILED; }
    if (m == MEAS_NOT_FOUND) {
      Serial.printf("  look %d: no tomato in view\n", look);
      steppedNearer = false;
      if (++lost >= PICK_LOST_LIMIT) { why = "lost sight of the tomato"; return STEER_FAILED; }
      continue;
    }
    if (t.cut) return STEER_READY;
    lost = 0;

    if (!directionsKnown()) {
      m = findDirections(t);
      if (m == MEAS_USER) return STEER_USER;
      if (m == MEAS_NO_CAMERA)   { why = "the camera board stopped sending"; return STEER_FAILED; }
      if (m == MEAS_NOT_FOUND)   { why = "lost sight of the tomato while checking the directions (make PROBE_J1_DEG / PROBE_WRIST_DEG smaller)"; return STEER_FAILED; }
      if (m == MEAS_MOVE_FAILED) { why = "a joint touched its switch"; return STEER_FAILED; }
      if (t.cut) return STEER_READY;
    }

    // Where the tomato is, seen from above.
    const ArmQ    qNow = currentArmQ();
    const CamPose c    = camForward(qNow);
    float tx, ty;
    tomatoXY(qNow, t, imageLat, wristTurn, tx, ty);
    const float range = hypotf(tx - c.x, ty - c.y);

    const float cutSize  = vis.cutSize > 0 ? (float)vis.cutSize : 400.0f;
    const float cutMax   = vis.cutSizeMax > vis.cutSize ? (float)vis.cutSizeMax : 1.25f * cutSize;
    const float cutDist  = distanceFromSize(0.5f * (cutSize + cutMax));   // aim for the middle of the cut window
    // While still far off, hold the blades APPROACH_LIFT_MM above the cut point, so they come in above the fruit:
    // steer as if the fruit were that much higher than it is.
    const float lift     = t.dist > LIFT_UNTIL_FACTOR * cutDist ? APPROACH_LIFT_MM : 0.0f;
    const float rightMm  = t.rightMm;                    // as seen in the picture
    const float downMm   = t.downMm - lift;
    const bool  inWindow = t.size >= cutSize && t.size <= cutMax;
    Serial.printf("  look %d: %.0f mm %s, %.0f mm %s%s, about %.0f mm away (cuts at about %.0f)%s%s\n", look,
                  fabsf(rightMm), rightMm >= 0.0f ? "right" : "left", fabsf(downMm), downMm >= 0.0f ? "low" : "high",
                  lift > 0.0f ? " (of the raised approach line)" : "", t.dist, cutDist,
                  t.clipped ? "  - runs off the edge of the picture" : "", t.size > cutMax ? "  - TOO CLOSE" : "");

    // Moving nearer must bring the tomato nearer. If it doesn't, the arm model is off.
    if (steppedNearer) {
      if (rangeBefore - range < 0.3f * stepBefore) {
        if (++notNearer >= 2) {
          why = "moving nearer didn't bring the tomato nearer: check J1_STRAIGHT_DEG / J2_STRAIGHT_DEG / J1_TURN / J2_TURN (where command)";
          return STEER_FAILED;
        }
      } else {
        notNearer = 0;
      }
    }
    steppedNearer = false;

    const bool centred = fabsf(rightMm) <= CENTRE_TOL_MM && fabsf(downMm) <= CENTRE_TOL_MM;
    if (centred && inWindow && !t.clipped) {             // in the cut window by our own measure: hold still for the command
      waitedForCut = true;
      if (waitForCut(CUT_WAIT_MS)) return STEER_READY;
      if (stopWhy == STOP_USER) return STEER_USER;
    }

    // A growing error: the directions found may be wrong. Find them again once, then give up.
    const float err = hypotf(rightMm, downMm);
    if (prevErr >= 0.0f && err > 1.3f * prevErr && err > 2.0f * CENTRE_TOL_MM) {
      if (++wrongWay >= 2) {
        if (rechecked) { why = "the tomato keeps getting further off: check VERTICAL_SIGN, and that the tomato is not swinging"; return STEER_FAILED; }
        Serial.println("  the error keeps growing - checking the directions again");
        wristTurn = WRIST_TURN;
        imageLat  = LATERAL_SIGN;
        rechecked = true;
        wrongWay  = 0;
        prevErr   = -1.0f;
        continue;
      }
    } else {
      wrongWay = 0;
    }
    prevErr = err;

    // This look's move: up/down with Z; nearer (or further, if too close) and re-aimed with J1, J2 and the wrist.
    const float up = constrain(-CENTRE_GAIN * downMm, -MAX_Z_STEP_MM, MAX_Z_STEP_MM);   // low in the picture = Z down
    float fwd = 0.0f;
    // Moving nearer needs the tomato roughly lined up sideways. Up/down is corrected by Z at the same time, so it
    // only holds the approach back when the blades are too LOW (they could hit the fruit); too high is safe.
    const bool linedUp = fabsf(rightMm) <= APPROACH_CENTRE_MM && downMm >= -APPROACH_CENTRE_MM;
    if (t.size > cutMax)                                  // too close: the blades could be past the stem - back off
      fwd = -constrain(APPROACH_GAIN * (cutDist - t.dist), APPROACH_MIN_STEP_MM, APPROACH_MAX_STEP_MM);
    else if (t.clipped)                                   // part of the fruit is out of view: recentre before going closer
      fwd = 0.0f;
    else if (linedUp && t.size < cutSize)                 // lined up (on the raised line while far off): move in
      fwd = constrain(APPROACH_GAIN * (t.dist - cutDist), APPROACH_MIN_STEP_MM, APPROACH_MAX_STEP_MM);
    if (approached + fwd > APPROACH_MAX_MM) { why = "went APPROACH_MAX_MM forwards without getting close enough"; return STEER_FAILED; }

    bool moved = false;

    // Up / down: the carriage.
    if (fabsf(up) >= 0.3f) {
      const float zNow = axes[AX_Z].pos / axes[AX_Z].stepsPerUnit;
      const float zNew = constrain(zNow + up, 0.0f, axes[AX_Z].maxUnits);
      if (fabsf(zNew - zNow) >= 0.1f) {
        moveAxisTo(axes[AX_Z], zNew);
        if (stopWhy == STOP_CUT)  return STEER_READY;
        if (stopWhy == STOP_USER) return STEER_USER;
        if (!axes[AX_Z].zeroed)   { why = "Z touched its switch"; return STEER_FAILED; }
        moved = true;
      } else {
        Serial.printf("  Z is at the end of its travel (%.0f mm) - can't go %s\n", zNow, up > 0.0f ? "higher" : "lower");
      }
    }

    // Nearer, pointing at the tomato: J1, J2 and the wrist.
    if (fabsf(rightMm) > CENTRE_TOL_MM * 0.5f || fwd != 0.0f) {
      // Turn only part of the way towards the line to the tomato each look (CENTRE_GAIN): turning all the way at
      // once overshoots, because the model is never perfect. The next look measures again.
      const float hLine = atan2f(ty - c.y, tx - c.x);     // the line from the camera to the tomato
      const float h0    = c.h + CENTRE_GAIN * wrapRad(hLine - c.h);
      ArmQ  goal;
      float hUsed;
      bool  ok = planLook(tx, ty, range - fwd, h0, qNow, goal, hUsed);
      if (!ok && fwd > 0.0f) {
        ok = planLook(tx, ty, range, h0, qNow, goal, hUsed);
        if (ok) Serial.println("    can't get nearer from here (reach or joint limits) - only re-aiming");
        fwd = 0.0f;
        if (++outOfReach >= 3) {
          why = "the tomato is out of the arm's reach (the arm can't get the camera close enough - the plant needs to be nearer the arm)";
          return STEER_FAILED;
        }
      } else if (ok && fwd > 0.0f) {
        outOfReach = 0;
      }
      if (ok) {
        const float dq[3] = {goal.j1 - qNow.j1, goal.j2 - qNow.j2, (goal.wristUs - qNow.wristUs) / WRIST_US_PER_DEG};
        float biggest = 0.0f;
        for (int i = 0; i < 3; i++) biggest = fmaxf(biggest, fabsf(dq[i]));
        const float f = biggest > MAX_JOINT_STEP_DEG ? MAX_JOINT_STEP_DEG / biggest : 1.0f;   // part of the way: re-measured next look
        Serial.printf("    move: J1 %+.1f deg, J2 %+.1f deg, wrist %+.0f us  (%.0f mm nearer%s)\n", f * dq[0], f * dq[1],
                      f * dq[2] * WRIST_US_PER_DEG, f * fwd,
                      fabsf(hUsed - h0) > 0.01f ? ", coming in at an angle to stay inside the joint limits" : "");
        if (!moveArmTogether(qNow.j1 + f * dq[0], qNow.j2 + f * dq[1], qNow.wristUs + f * dq[2] * WRIST_US_PER_DEG)) {
          if (stopWhy == STOP_CUT)  return STEER_READY;
          if (stopWhy == STOP_USER) return STEER_USER;
          why = "a joint touched its switch";
          return STEER_FAILED;
        }
        moved = true;
        approached += f * fwd;
        if (fwd > 0.0f) { steppedNearer = true; rangeBefore = range; stepBefore = f * fwd; }
      } else {
        Serial.println("    no J1 / J2 / wrist position reaches the tomato from here (joint limits or out of reach)");
      }
    }

    if (moved) stuck = 0;
    else if (++stuck >= 3) {
      why = waitedForCut ? "lined up and inside the cut window, but no cut command came (is the fruit off the camera board's aim point? re-teach the cut point)"
                         : "can't get any closer from here (edge of the arm's reach or a joint limit)";
      return STEER_FAILED;
    }
  }
  return STEER_FAILED;
}

// The scissors have just closed. Did the tomato drop? A cut tomato falls (out of view, or well down the picture);
// a missed one is still hanging in the same place, the same size.
enum { VERIFY_GONE = 0, VERIFY_STILL_THERE = 1, VERIFY_UNKNOWN = 2 };

int verifyCut(int ex0, int ey0, int size0) {
  Serial.println("  checking for red where the tomato was ...");
  const uint32_t settleEnd = millis() + VERIFY_SETTLE_MS;     // let it fall, or stop swinging
  while ((int32_t)(settleEnd - millis()) > 0) {
    visionPoll();
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return VERIFY_UNKNOWN; }
  }
  visionFlush();                                              // only judge on frames from now on
  uint32_t last = vis.lastCount;
  int frames = 0, still = 0;
  const uint32_t watchEnd = millis() + VERIFY_WATCH_MS;
  while ((int32_t)(watchEnd - millis()) > 0) {
    visionPoll();
    if (vis.lastCount != last) {
      last = vis.lastCount;
      frames++;
      const bool same = vis.found && abs(vis.ex - ex0) <= VERIFY_MOVE_PERMILLE && abs(vis.ey - ey0) <= VERIFY_MOVE_PERMILLE &&
                        vis.size >= 0.7f * size0 && vis.size <= 1.4f * size0;
      if (same) still++;
    }
    if (Serial.available() && stopRequested()) { stopWhy = STOP_USER; return VERIFY_UNKNOWN; }
  }
  if (frames < 2) { Serial.println("  (no camera frames to check with)"); return VERIFY_UNKNOWN; }
  Serial.printf("  tomato still in the same place in %d of %d frames\n", still, frames);
  return (still * 2 > frames) ? VERIFY_STILL_THERE : VERIFY_GONE;
}

// Called with the arm stopped and a tomato in view. Opens the scissors, steers onto the tomato, moves up to it,
// closes the scissors on the camera board's cut command, checks the tomato dropped (and if not opens, backs off
// and tries again, up to CUT_RETRIES times), then backs out. The scan then returns to where it stopped.
int pickTomato() {
  watching = false;
  watchingCut = false;
  Serial.printf("  PICK: tomato at ex %d, ey %d, size %d (about %.0f mm away)\n", vis.ex, vis.ey, vis.size,
                distanceFromSize(vis.size));

  // 1. Tomato found: open the scissors.
  if (SERVOS_ON && pcaFound) {
    Serial.println("  opening the scissors");
    if (!moveServoTo(S_GRIP, servos[S_GRIP].minUs)) return PICK_ABORT;    // only a key press can stop this
  }

  const Pose    startPose = currentPose();
  float approached = 0.0f;
  const char* why = "";
  int result = PICK_MISSED;

  for (int attempt = 1; attempt <= 1 + CUT_RETRIES; attempt++) {
    if (attempt > 1) Serial.printf("  CUT ATTEMPT %d of %d\n", attempt, 1 + CUT_RETRIES);

    // 2. Line up on the stem until the camera board says cut.
    watchingCut = true;
    speedScale = PICK_SPEED_SCALE;
    const int s = steerToCut(millis() + PICK_TIMEOUT_MS, approached, why);
    watchingCut = false;
    speedScale = 1.0f;
    if (s == STEER_USER) { Serial.println("  PICK stopped by you - the arm stays where it is"); return PICK_ABORT; }
    if (s == STEER_FAILED) { Serial.printf("  no cut: %s\n", why); break; }

    // 3. Cut.
    if (!(CUT_ENABLED && SERVOS_ON && pcaFound)) {
      Serial.println("  CUT command from the camera board (CUT_ENABLED = false: scissors stay open, nothing to check)");
      result = PICK_CUT;
      break;
    }
    // Lined up: remember how the tomato looks from here, to compare with after the cut.
    const int ex0 = vis.ex, ey0 = vis.ey, size0 = max(vis.size, 1);
    speedScale = PICK_SPEED_SCALE;
    if (CUT_PUSH_MM > 0.0f) {                             // the blades onto the stem (blind: too close for the camera)
      Serial.printf("  CUT command from the camera board - pushing %.0f mm in, blades onto the stem\n", CUT_PUSH_MM);
      if (!moveAwayFromTomato(-CUT_PUSH_MM)) { speedScale = 1.0f; Serial.println("  PICK stopped by you"); return PICK_ABORT; }
    }
    Serial.println("  closing the scissors");
    moveServoTo(S_GRIP, GRIP_CLOSED_US);
    delay(CUT_HOLD_MS);
    Serial.println("  releasing the scissors");
    moveServoTo(S_GRIP, servos[S_GRIP].minUs);
    if (CUT_PUSH_MM > 0.0f) {                             // back to the lined-up spot, where the camera sees properly
      Serial.printf("  backing out %.0f mm to check\n", CUT_PUSH_MM);
      if (!moveAwayFromTomato(CUT_PUSH_MM)) { speedScale = 1.0f; Serial.println("  PICK stopped by you"); return PICK_ABORT; }
    }
    speedScale = 1.0f;

    // 4. Is there still red where the tomato was?
    const int v = verifyCut(ex0, ey0, size0);
    if (stopWhy == STOP_USER) { Serial.println("  PICK stopped by you - the arm stays where it is"); return PICK_ABORT; }
    if (v == VERIFY_GONE)    { Serial.println("  CUT CONFIRMED - the tomato has dropped"); result = PICK_CUT; break; }
    if (v == VERIFY_UNKNOWN) { Serial.println("  could not check the cut - counting it as done"); result = PICK_CUT; break; }

    // Still there.
    if (attempt > CUT_RETRIES) {
      Serial.printf("  still not cut after %d attempts - leaving this tomato and carrying on\n", attempt);
      result = PICK_GAVE_UP;
      break;
    }
    Serial.println("  red is still there - lining up and cutting again");
    visionFlush();                                         // line up again on fresh frames only
  }

  // 5. Back out: pull away from the plant first, then J1, J2 and the wrist back to where the pick started, then Z.
  watchingCut = false;
  if (approached > 1.0f && !moveAwayFromTomato(fminf(approached, 40.0f))) return PICK_ABORT;
  if (axes[AX_J1].zeroed && axes[AX_J2].zeroed) {
    Serial.println("  backing out to where the pick started");
    if (!moveArmTogether(startPose.j1, startPose.j2, startPose.wristUs) && stopWhy == STOP_USER) return PICK_ABORT;
  }
  if (axes[AX_Z].zeroed) moveAxisTo(axes[AX_Z], startPose.z);
  if (stopWhy == STOP_USER) return PICK_ABORT;
  if (SERVOS_ON && pcaFound && servos[S_GRIP].us != GRIP_CLOSED_US) moveServoTo(S_GRIP, GRIP_CLOSED_US);  // carried closed
  return result;
}

void describeWaypoint(int k) {
  const Pose p = waypointPose(k);
  Serial.printf("[%d/%d] height %d of %d (%.0f mm), checking %s for %lu s\n", k + 1, NUM_WAYPOINTS, levelOf(k) + 1,
                NUM_LEVELS, p.z, views[viewOf(k)].name, (unsigned long)(DWELL_MS / 1000));
}

// J1, J2 and the wrist to their centres (Z stays where it is).
bool centreArm() {
  return moveArmTogether(0.5f * axes[AX_J1].maxUnits, 0.5f * axes[AX_J2].maxUnits, centreOf(servos[S_WRIST]));
}

// End of a pass: every joint to its centre and the scissors closed, then the carriage right down to the base.
bool returnToBase() {
  Serial.println("Back to the base: joints centred, then Z down to zero");
  watching = false;
  if (SERVOS_ON && pcaFound && !moveServoTo(S_GRIP, centreOf(servos[S_GRIP]))) return false;
  if (!centreArm()) return false;
  return moveAxisTo(axes[AX_Z], 0.0f);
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
  Serial.printf("\nSCANNING: %d heights x %d views. Type t = pretend tomato, any other key = pause.\n", NUM_LEVELS, NUM_VIEWS);
  if (CAMERA_ON) {                                    // give the camera link a moment to find the camera board
    const uint32_t until = millis() + LINK_WAIT_MS;
    while (!visionFresh() && (int32_t)(until - millis()) > 0) visionPoll();
    if (!visionFresh()) Serial.println("  (no packets from the camera board yet - it keeps searching; meanwhile only t finds tomatoes)");
  }
  visionFlush();
  int picksHere = 0;

  while (true) {
    if (scanIdx >= NUM_WAYPOINTS) {
      Serial.printf("PASS COMPLETE - %d picked so far\n", pickedCount);
      scanIdx = 0;
      if (!returnToBase()) {
        Serial.println("SCAN PAUSED on the way back to the base. Type scan to carry on.");
        scanning = false;
        return;
      }
      if (!SCAN_LOOP) { Serial.println("SCAN COMPLETE. Type scan to go again."); scanning = false; return; }
      Serial.printf("Starting the next pass in %lu s (any key = pause)\n", (unsigned long)(PASS_PAUSE_MS / 1000));
      if (!dwellQuiet(PASS_PAUSE_MS)) {
        Serial.println("SCAN PAUSED at the base. Type scan to carry on.");
        scanning = false;
        return;
      }
      visionFlush();
    }

    // Both sides done at this height: centre the arm before moving up to the next one.
    if (scanIdx % NUM_VIEWS == 0 && levelOf(scanIdx) > 0 &&
        fabsf(axes[AX_Z].pos / axes[AX_Z].stepsPerUnit - SCAN_LEVELS_MM[levelOf(scanIdx)]) > 0.5f) {
      Serial.printf("Height %d done - centring the arm, then up to height %d\n", levelOf(scanIdx), levelOf(scanIdx) + 1);
      watching = false;
      if (!centreArm()) {
        Serial.println("SCAN PAUSED. Type scan to carry on.");
        scanning = false;
        return;
      }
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
    const int result = pickTomato();
    visionFlush();                                        // forget anything the camera sent during the pick
    simTomato = false;
    if (result == PICK_ABORT) { Serial.println("Pick stopped - scan paused. Type scan to carry on."); scanning = false; return; }
    if (result == PICK_CUT) pickedCount++;
    if (result == PICK_GAVE_UP) picksHere = MAX_PICKS_PER_VIEW;   // seen again from this view = move on, don't retry it
    ignoreUntilMs = millis() + AFTER_PICK_IGNORE_MS;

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
  uint32_t lastPrint = 0, lastCount = vis.lastCount;
  while (!(Serial.available() && stopRequested())) {
    visionPoll();
    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      const int rate = (int)((vis.lastCount - lastCount) * 2);    // packets per second
      lastCount = vis.lastCount;
      if (!visionFresh())
        Serial.printf("  no packets (listening on channel %d). Camera board on? ESPNOW_ENABLED true? LINK_ID %d in both?\n",
                      linkChannel, LINK_ID);
      else if (vis.found)
        Serial.printf("  TOMATO  ex %5d  ey %5d  size %4d (cuts at %d-%d)  about %3.0f mm away%s%s   [ch %d, %d packets/s]\n",
                      vis.ex, vis.ey, vis.size, vis.cutSize, vis.cutSizeMax, distanceFromSize(vis.size),
                      vis.clipped ? "  OFF EDGE" : "", vis.cut ? "  CUT" : "", linkChannel, rate);
      else
        Serial.printf("  nothing ripe in view   [ch %d, %d packets/s]\n", linkChannel, rate);
    }
  }
}

// Prints every change of every limit switch until you type something.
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
  Serial.println("Commands:  scan | scan restart | pick | camera | go VIEW | view VIEW | views");
  Serial.println("           zero | zero z|j1|j2|wrist|grip|servos | center | center PART");
  Serial.println("           switches | where | straight | set straight | back MM | forward MM | help");
  Serial.println("  move:    z MM | j1 DEG | j2 DEG | wrist US | grip US   (relative)   or   PART to VALUE");
  Serial.println("  limits:  max z|j1|j2|wrist|grip | min wrist|grip | limits");
  Serial.println("Send any character while something is moving to stop it.");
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
  if (axes[AX_J1].zeroed && axes[AX_J2].zeroed) {
    const CamPose c = camForward(currentArmQ());
    Serial.printf("  camera        %.0f mm ahead of / %.0f mm left of joint 1, pointing %.0f deg (0 = straight ahead, +90 = left, -90 = right)\n",
                  c.x, c.y, c.h * RAD_TO_DEG);
  }
  if (CAMERA_ON) Serial.printf("  camera link   %s (channel %d)\n", linkLocked ? "receiving" : "searching", linkChannel);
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
  else if (!strcmp(cmd, "pick")) {                         // track, approach and cut from where the arm is now
    if (!allZeroed()) { Serial.println("zero the arm first"); return; }
    visionPoll();
    if (!visionFresh()) { Serial.println("no packets from the camera board - type camera to check the link"); return; }
    if (!vis.found) Serial.println("the camera sees no tomato right now - trying anyway (it gives up after a few looks)");
    const int r = pickTomato();
    visionFlush();
    Serial.printf("pick result: %s\n", r == PICK_CUT ? "CUT" : r == PICK_MISSED ? "no cut" :
                                       r == PICK_GAVE_UP ? "tried, but the tomato is still there" : "stopped");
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
  else if ((!strcmp(cmd, "back") || !strcmp(cmd, "forward")) && n == 2) {   // camera straight back / forward, mm
    float mm;
    if (!parseFloat(arg1, mm)) { Serial.println("usage: back 25   or   forward 25   (mm)"); return; }
    if (!allZeroed()) { Serial.println("zero the arm first"); return; }
    moveAwayFromTomato(!strcmp(cmd, "back") ? mm : -mm);
    printWhere();
  }
  else if (!strcmp(cmd, "straight")) {                     // where the arm model thinks "dead straight out" is
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    Serial.println("Moving to what the model calls STRAIGHT: link 1, link 2 and the camera in one straight line, pointing");
    Serial.println("straight out from the lead screw. Look from above. If it isn't dead straight, jog j1 / j2 / wrist until");
    Serial.println("it is, then type  set straight.");
    moveArmTogether(j1Straight, j2Straight, wristStraightUs);
  }
  else if (!strcmp(cmd, "set") && n == 2 && !strcmp(arg1, "straight")) {
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    j1Straight      = axes[AX_J1].pos / axes[AX_J1].stepsPerUnit;
    j2Straight      = axes[AX_J2].pos / axes[AX_J2].stepsPerUnit;
    wristStraightUs = servos[S_WRIST].us;
    Serial.println("STRAIGHT SET (used from now on). Paste these over the matching lines in the settings to keep it:");
    Serial.printf("const float J1_STRAIGHT_DEG   = %.1ff;\n", j1Straight);
    Serial.printf("const float J2_STRAIGHT_DEG   = %.1ff;\n", j2Straight);
    Serial.printf("const float WRIST_STRAIGHT_US = %.0ff;\n", wristStraightUs);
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
  Serial.println("\nHarvester: zero, scan, track and cut (wireless camera, no stepper library)");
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

  linkStart();                   // starts listening now, so the camera board is found during the zeroing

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
  const uint32_t startAt = millis() + START_DELAY_MS;
  while ((int32_t)(startAt - millis()) > 0) { visionPoll(); delay(5); }   // prints when the camera board is found
  stopRequested();               // ignore anything typed during the pause

  zeroAll();
  printHelp();
  if (SCAN_AFTER_ZERO && allZeroed()) runScan();
}

void loop() {
  visionPoll();                  // keeps the link messages coming while idle
  if (readLine()) runCommand(line);
}