//Jacob Holwill 10859926
//this file runs the harvester arm: it zeros the joints, scans the plants, then tracks, moves up to and cuts any tomato the camera sees

#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Adafruit_PWMServoDriver.h>

// settings

// what to zero. turning a part off keeps all its code; it just isn't used this run
const bool Steppers_On = true;
const bool Servos_On   = true;
const bool Home_Z = true, Home_J1 = true, Home_J2 = true;   // turn on one at a time for the very first run

// order the parts are done in, first to last. each part zeros and moves before the next starts
// list each of P_WRIST, P_GRIP, AX_J2, AX_J1, AX_Z exactly once
enum { AX_Z = 0, AX_J1 = 1, AX_J2 = 2, P_WRIST = 3, P_GRIP = 4 };
const int Num_Parts = 5;
const int Part_Sequence[Num_Parts] = {P_WRIST, P_GRIP, AX_J2, AX_J1, AX_Z};

const uint32_t Start_Delay_ms = 3000;   // pause before anything moves after reset

// pins (ESP32 GPIO numbers = the "D" numbers on the board)
const uint8_t Z_Step_Pin  = 19, Z_Dir_Pin  = 18;   // driver 1: lead screw
const uint8_t J1_Step_Pin = 27, J1_Dir_Pin = 26;   // driver 2: SCARA joint 1
const uint8_t J2_Step_Pin = 4,  J2_Dir_Pin = 2;    // driver 3: SCARA joint 2

const uint8_t Z_Limit_Pin  = 14;   // switch 1: base
const uint8_t J1_Limit_Pin = 13;   // joint 1 switch, anticlockwise end
const uint8_t J2_Limit_Pin = 12;   // joint 2 switch, clockwise end
const uint8_t Limit_Pressed_Level = LOW;   // pin --- switch --- GND with the internal pull-up

// mechanics
// Microsteps must match how M0-M2 are wired on all three DRV8825s (16 = M2 to 3.3 V, M0 and M1 unconnected)
const int   Microsteps         = 16;
const float Full_Steps_Per_Rev = 200.0f;   // 1.8 degree motors
const float Z_Lead_mm          = 8.0f;
const float J1_Gear_Ratio      = 60.0f / 20.0f;
const float J2_Gear_Ratio      = 1.0f;
// how far each axis could possibly be from its switch. the search gives up after Search_Margin x this
const float Z_Range_mm = 270.0f, J1_Range_deg = 180.0f, J2_Range_deg = 180.0f;
const float Search_Margin = 1.5f;

// positive = away from the switch. same values as stepper_terminal_test
const bool Z_Dir_Invert = false, J1_Dir_Invert = false, J2_Dir_Invert = true;

// zeroing speeds, in mm/s (Z) or deg/s of the joint (J1, J2). these do not depend on Microsteps
const float Z_Fast  = 6.0f,  Z_Slow  = 1.5f,  Z_Backoff_mm   = 3.0f;
const float J1_Fast = 30.0f, J1_Slow = 7.5f,  J1_Backoff_deg = 3.0f;
const float J2_Fast = 30.0f, J2_Slow = 7.5f,  J2_Backoff_deg = 3.0f;
const float Backoff_Speed_Factor = 1.0f;   // the final back-off runs at the fast speed x this

// ramp (in full steps, multiplied by Microsteps for you)
const float Start_Speed   = 40.0f;   // full steps/s: every move starts at no more than this
const float Default_Accel = 400.0f;  // full steps/s per second

// pulse timing for the DRV8825
const uint32_t Step_Pulse_us = 5;    // step high time (needs at least 1.9 us)
const uint32_t Dir_Setup_us  = 20;   // wait after changing DIR before the next step (needs 0.65 us)

// servos on the PCA9685 (microseconds, from the calibration sketch)
const uint8_t SDA_Pin = 21, SCL_Pin = 22;
const uint8_t PCA_Addr = 0x40;
const uint8_t Ch_Wrist = 0, Ch_Grip = 1;
const float Servo_Min_us   = 750.0f;
const float Servo_Max_us   = 2250.0f;
const float Grip_Closed_us = 1800.0f;     // scissors fully closed. never exceeded
const float Wrist_Zero_us  = 1500.0f;     // 90 deg = straight ahead
const float Grip_Zero_us   = 1500.0f;     // open
const float Servo_Speed_us_s = 750.0f;    // servo moves are ramped at this, about 90 deg per second

// limits: how far each part may move. measured on the arm on 10 Dec 2026 with the jog commands
const float Z_Max_mm     = 250.0f;    // highest the carriage should go above zero
const float J1_Max_deg   = 180.0f;    // furthest joint 1 should turn (clockwise) from its zero
const float J2_Max_deg   = 175.0f;    // furthest joint 2 should turn (clockwise) from its zero
const float Wrist_Min_us = 750.0f,  Wrist_Max_us = 2250.0f;   // wrist servo travel (1500 -750 / +750)
const float Grip_Open_us = 1120.0f;   // scissors widest open (1500 - 380). closed end = Grip_Closed_us above

// moving after zeroing
const bool Center_After_Zero = true;   // false = each part just zeros, nothing moves on to a centre
const bool Wrist_Sweep       = true;   // after zeroing, the wrist swings to its min and max before centring
const bool Center_Z          = false;  // false = Z stays at zero after zeroing / recentring

// scan pattern
const bool Scan_After_Zero = true;    // start scanning by itself once zeroing (and recentring) has finished
const bool Scan_Loop       = true;    // after the top height, go back to the start and scan again
const uint32_t Pass_Pause_ms = 3000;   // after a pass: back to the base, every joint centred, wait this long, go again
const float Scan_Levels_mm[] = {Z_Max_mm * 1.0f / 3.0f, Z_Max_mm * 2.0f / 3.0f, Z_Max_mm};
struct View { const char* name; float j1, j2, wrist_us; };
const float J1_Scan_deg = J1_Max_deg * 0.5f;   // J1's centre (90 deg with J1_Max_deg = 180)
// the two sides of the sweep: J1 centred, J2 and the wrist at their limits (the measured J2_Max_deg / zero and
// Wrist_Min_us / Wrist_Max_us). if a side points the camera away from the plants, swap the two wrist values
// to fine-tune: go right, jog, view right (same for left), then views prints lines to paste here
const View Scan_Views[] = {
  //  name      J1 deg        J2 deg        wrist us
  { "right",  J1_Scan_deg,  J2_Max_deg,   Wrist_Min_us },   // first side it looks at, at every height
  { "left",   J1_Scan_deg,  0.0f,         Wrist_Max_us },
};
const uint32_t Dwell_ms     = 3000;   // how long to hold each side while the camera checks for red
const bool     Watch_While_Moving = false;  // true = also react to red seen while swinging / moving up
const int      Max_Picks_Per_View = 2;      // after this many picks at one view, move on to the next

// wireless camera link (ESP-NOW)
const bool     Camera_On       = true;    // false = ignore the camera board (only t works)
const uint8_t  Link_ID         = 7;       // must match Link_ID in tomato_vision_wireless
const uint8_t  Link_Channel    = 0;       // 0 = find the camera board's Wi-Fi channel by itself. 1-13 = always use that one
const uint32_t Link_Hop_ms     = 150;     // while searching: how long to listen on each channel
const uint32_t Link_Lost_ms    = 1500;    // nothing heard for this long = link lost, search again
const uint32_t Link_Wait_ms    = 3000;    // at the start of a scan, wait up to this long for the camera board
const uint32_t Vision_Stale_ms = 400;     // a camera packet older than this is ignored
const int      Trigger_Frames  = 2;       // frames with red among the last 5 that stop the sweep (copes with flicker)
const int      Confirm_Frames  = 3;       // frames with red, arm still, to accept it (not necessarily in a row)
const uint32_t Settle_ms       = 300;     // wait after stopping before trusting the camera
const uint32_t Confirm_Timeout_ms     = 1500;
const uint32_t False_Alarm_Holdoff_ms = 1500;   // after a false alarm, don't react again for this long

// the pick: track the tomato, move up to it, cut on the camera board's command
const bool  Cut_Enabled       = true;     // false = everything except actually closing the scissors on the tomato
const float Ball_Diameter_mm  = 50.0f;    // measure your fake tomato: the camera uses it as a ruler
const float Camera_HFOV_deg   = 60.0f;    // camera's left-to-right view angle. only used to judge distance (see camera)
const float Vertical_Sign     = +1.0f;    // -1 if Z moves away from the tomato (up when it is low)
const float Centre_Tol_mm      = 4.0f;    // "lined up" = within this, sideways and up/down
const float Approach_Centre_mm = 12.0f;   // only move forwards once lined up within this
const float Centre_Gain        = 0.6f;    // fraction of the measured offset corrected per look (1 = all of it, overshoots)
const float Max_Z_Step_mm      = 10.0f;   // biggest up/down correction in one go
const float Pick_Speed_Scale   = 0.5f;    // joints and Z move at this fraction of their normal speed during a pick
// steering J1, J2 and the wrist (see "steering by the camera")
const float Lateral_Sign       = 0.0f;    // picture mirrored left/right? 0 = find out at the first pick, +1 = no, -1 = yes
const float Probe_J1_deg       = 4.0f;    // nudges used to find the directions at the first pick. bigger = clearer, but
const float Probe_Wrist_deg    = 8.0f;    // the tomato must stay in view. (Wrist in servo degrees: 8 deg = about 67 us)
const float Probe_J1_Takeup_deg = 1.5f;   // J1 is belt driven: a small move first takes up the belt's slack (0 = off)
const float Max_Joint_Step_deg = 5.0f;    // biggest single joint move per look (the rest follows on the next looks)
const float Heading_Search_deg = 45.0f;   // how far off the straight line to the tomato it may come in, to stay inside limits
const float Max_Plan_Swing_deg = 60.0f;   // never plan a J1 / J2 swing bigger than this in one look (elbow flip guard)
const int   Measure_Frames     = 3;       // camera frames averaged per look (steadier numbers)
const float Approach_Gain        = 0.5f;  // fraction of the remaining distance moved forwards per look
const float Approach_Min_Step_mm = 3.0f;
const float Approach_Max_Step_mm = 20.0f; // biggest step nearer per look (smaller = slower but no overshoot)
const float Approach_Max_mm      = 200.0f;   // never go further forwards than this in one pick
const float Approach_Lift_mm     = 15.0f; // while far off, keep the blades this much higher than the cut point, so they
                                          // come in above the fruit. 0 = straight in
const float Lift_Until_Factor    = 1.4f;  // drop to the cut height once closer than this x the cut distance
const int      Pick_Max_Looks    = 40;
const int      Pick_Lost_Limit   = 3;     // looks in a row without the tomato before giving up
const uint32_t Pick_Timeout_ms   = 30000;
const uint32_t Look_Timeout_ms   = 1500;  // no camera packet for this long during a pick = give up
const uint32_t Cut_Wait_ms       = 800;   // looks close enough to us: wait this long for the cut command
const uint32_t Cut_Hold_ms       = 600;   // keep the scissors shut this long before backing out
// the blades only reach a little past the camera, so the last part is done blind: the camera lines up on the
// taught spot from where it can still see the whole tomato, then the arm pushes Cut_Push_mm straight in (blades onto
// the stem), cuts, releases and comes back out by the same amount. teach the cut point Cut_Push_mm back from the stem
// (see "teaching the cut point" at the top)
const float    Cut_Push_mm       = 25.0f;
const uint32_t After_Pick_Ignore_ms = 3000;  // after a pick, ignore sightings for this long

// checking the cut worked
// after each cut (close, release, back out to the lined-up spot) the camera checks for red where the tomato was
// still there = not cut: line up and cut again, up to Cut_Retries more times (3 cuts in all), then move on
const int      Cut_Retries          = 2;      // extra attempts after the first (2 = up to 3 cuts on one tomato)
const uint32_t Verify_Settle_ms     = 700;    // after backing out: let a missed tomato stop swinging before looking
const uint32_t Verify_Watch_ms      = 600;    // then watch for this long
const int      Verify_Move_Permille = 150;    // within this of where it was, and about the same size = still there

// arm geometry, seen from above: used by the pick to steer, and by the where command. small errors are corrected
// by the camera look by look; the wrist direction and picture mirroring are found by the camera if left at 0
// lengths from arm_kinematics.h (the CAD). units below are this sketch's: degrees from each joint's zero, wrist in us
const float Link1_mm  = 103.7f;           // J1 to J2
const float Link2_mm  = 108.6f;           // J2 to J3 (the wrist)
const float Camera_mm = 92.0f;            // J3 to the camera lens
// measure these with the straight / set straight commands: everything the pick does is worked out from them
const float J1_Straight_deg   = 90.0f;    // J1 reading when link 1 points straight out from the lead screw
const float J2_Straight_deg   = 90.0f;    // J2 reading when link 2 is in line with link 1
const float Wrist_Straight_us = 1500.0f;  // wrist when the camera is in line with link 2
// which way each joint turns as its number goes up, seen from above: +1 = anticlockwise, -1 = clockwise
const float J1_Turn    = -1.0f;           // J1 positive = clockwise (checked on the arm)
const float J2_Turn    = -1.0f;           // J2 positive = clockwise (checked on the arm: j2 10 turns it clockwise)
const float Wrist_Turn = 0.0f;            // more wrist us = +1 anticlockwise / -1 clockwise. 0 = find out at the first pick

// speeds for jogging, recentring and the pick (not zeroing)
const float Z_Move_Speed  = 10.0f;    // mm/s
const float J1_Move_Speed = 45.0f;    // deg/s
const float J2_Move_Speed = 45.0f;    // deg/s

// end of settings

const float Steps_Per_Motor_Rev = Full_Steps_Per_Rev * Microsteps;
const float Start_Speed_Steps = Start_Speed * Microsteps;     // driver steps/s
const float Accel_Steps      = Default_Accel * Microsteps;   // driver steps/s per s
const float Wrist_us_Per_Deg = (Servo_Max_us - Servo_Min_us) / 180.0f;

struct Axis {
  const char* name;         // what you type
  const char* label;
  const char* unit;
  const char* invert_flag;   // name of the _Dir_Invert setting, for the hint messages
  uint8_t     step_pin, dir_pin, limit_pin;
  bool        dir_invert;
  bool        enabled;      // Home_* setting
  float       steps_per_unit;
  float       range;        // mm or deg
  float       fast, slow, backoff;
  bool        zeroed;
  float       max_units;     // limit (mm or deg from zero). starts at the setting, changed by "max"
  float       move_speed;    // for jogging / recentring
  long        pos;          // steps from zero (only meaningful once zeroed)
};

const int Num_Axes = 3;
Axis axes[Num_Axes] = {
  {"z",  "Z lead screw", "mm",  "Z_Dir_Invert",  Z_Step_Pin,  Z_Dir_Pin,  Z_Limit_Pin,  Z_Dir_Invert,  Home_Z,
   Steps_Per_Motor_Rev / Z_Lead_mm,              Z_Range_mm,   Z_Fast,  Z_Slow,  Z_Backoff_mm,   false, Z_Max_mm,   Z_Move_Speed,  0},
  {"j1", "Joint 1",      "deg", "J1_Dir_Invert", J1_Step_Pin, J1_Dir_Pin, J1_Limit_Pin, J1_Dir_Invert, Home_J1,
   Steps_Per_Motor_Rev * J1_Gear_Ratio / 360.0f, J1_Range_deg, J1_Fast, J1_Slow, J1_Backoff_deg, false, J1_Max_deg, J1_Move_Speed, 0},
  {"j2", "Joint 2",      "deg", "J2_Dir_Invert", J2_Step_Pin, J2_Dir_Pin, J2_Limit_Pin, J2_Dir_Invert, Home_J2,
   Steps_Per_Motor_Rev * J2_Gear_Ratio / 360.0f, J2_Range_deg, J2_Fast, J2_Slow, J2_Backoff_deg, false, J2_Max_deg, J2_Move_Speed, 0},
};

Adafruit_PWMServoDriver pwm(PCA_Addr);
bool  pca_found = false;

struct ServoCh {
  const char* name;         // what you type
  const char* label;
  uint8_t     ch;
  float       hard_min, hard_max;   // never sent outside these
  float       zero_us;
  float       min_us, max_us;       // limits found with min / max (start at the settings)
  int8_t      centre_mode;         // where "centre" is: 0 = halfway, -1 = the min, +1 = the max
  bool        sweep;              // after zeroing, swing to min and max before going to the centre
  float       us;                 // last position sent
  bool        zeroed;
};

const int Num_Servos = 2;
enum { S_WRIST = 0, S_GRIP = 1 };
ServoCh servos[Num_Servos] = {
  {"wrist", "Wrist",    Ch_Wrist, Servo_Min_us, Servo_Max_us,   Wrist_Zero_us, Wrist_Min_us, Wrist_Max_us,    0, Wrist_Sweep, Wrist_Zero_us, false},
  {"grip",  "Scissors", Ch_Grip,  Servo_Min_us, Grip_Closed_us, Grip_Zero_us,  Grip_Open_us, Grip_Closed_us, +1, false,       Grip_Zero_us,  false},
};

// types used by functions below. (Defined up here, before any function, because the Arduino IDE adds function
// declarations near the top.)
struct Pose    { float z, j1, j2, wrist_us; };   // an arm position: Z mm, J1 / J2 deg from zero, wrist us
struct ArmQ    { float j1, j2, wrist_us; };      // the three joints that swing the camera round
struct CamPose { float x, y, h; };              // camera seen from above: mm from J1 (x ahead, y left), h radians (+ = left)
struct TomatoSeen { float right_mm, down_mm, dist, size; bool clipped, cut; };   // what the camera measured (mm)
enum { MEAS_OK = 0, MEAS_NOT_FOUND = 1, MEAS_NO_CAMERA = 2, MEAS_USER = 3, MEAS_MOVE_FAILED = 4 };

// the radio packet from the camera board. must be identical in tomato_vision_wireless (same fields, same order)
const uint32_t Link_Magic   = 0x544F4D41;       // "TOMA"
const uint8_t  Link_Version = 2;
enum { PKT_FOUND = 1, PKT_CUT = 2, PKT_CLIPPED = 4, PKT_HELD = 8 };   // held: lost a moment ago, last position sent
struct __attribute__((packed)) VisionPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  link_id;
  uint8_t  flags;        // PKT_FOUND, PKT_CUT, PKT_CLIPPED (fruit runs off the edge of the picture)
  uint8_t  channel;      // Wi-Fi channel the camera board is on (information only)
  uint32_t frame;
  int16_t  ex, ey;       // tomato centre from the aim point, +right / +down, permille of half the picture width
  int16_t  size;         // tomato width, permille of the picture width
  int16_t  red;          // how red, 0-255
  int16_t  cut_size;      // cut window: at least this big ...
  int16_t  cut_size_max;   // ... and no bigger than this
};

float speed_scale = 1.0f;     // the pick slows the joints down (Pick_Speed_Scale)

// scan / camera state
enum { STOP_NONE = 0, STOP_USER = 1, STOP_TOMATO = 2, STOP_CUT = 3 };
int  stop_why  = STOP_NONE;   // why the last move or dwell ended early
bool watching = false;       // true while the scan wants tomato sightings to interrupt it
bool watching_cut = false;    // true while a pick wants the cut command to interrupt moves
bool sim_tomato = false;      // set by typing t during a scan
bool scanning  = false;      // true while Run_Scan is in charge (keeps the printout short)

// what the radio receive function last got. written on the Wi-Fi task, read through Vision_Poll() under the lock
portMUX_TYPE rx_mux = portMUX_INITIALIZER_UNLOCKED;
struct RxState {
  VisionPacket pkt;
  uint32_t     rx_ms;
  uint32_t     count;        // packets accepted since boot
  int          consec;       // packets in a row with a tomato
  uint8_t      hist;         // found / not found of the last 8 packets, newest in bit 0
  uint8_t      mac[6];       // the camera board it listens to (the first one heard)
  bool         have_mac;
};
RxState rx = {};

// the copy the rest of the sketch uses
struct Vision {
  uint32_t rx_ms;       // millis() when the last camera packet arrived
  bool     found;      // a tomato is in view
  bool     cut;        // the camera board says: close the scissors
  bool     held;       // lost for a frame or two: last known position (counts for spotting, never for steering)
  bool     clipped;    // the fruit runs off the edge of the picture (measurements less certain)
  int      ex, ey;     // from the aim point, +right / +down, permille of half the picture width
  int      size;       // permille of the picture width (bigger = closer)
  int      red;
  int      cut_size, cut_size_max;   // the cut window
  int      consec;     // packets in a row with found
  int      recent;     // packets with found among the last 5
  int      cam_channel;
  uint32_t frame;
  uint32_t last_count;  // rx.count when last copied
  bool     ever_seen;
};
Vision   vis = {};
uint32_t ignore_until_ms = 0;

volatile uint8_t link_channel = 1;   // channel this board is listening on
volatile bool    link_locked  = false;
volatile int     link_event   = 0;   // 1 = just found the camera board, 2 = just lost it (printed by Vision_Poll)

const int Num_Levels    = sizeof(Scan_Levels_mm) / sizeof(Scan_Levels_mm[0]);
const int Num_Views     = sizeof(Scan_Views) / sizeof(Scan_Views[0]);
View views[Num_Views];       // working copy of Scan_Views (changed by the view command), filled in setup()
const int Num_Waypoints = Num_Levels * Num_Views;
int  scan_idx   = 0;          // the waypoint the scan is heading to / looking from (where it resumes)
int  picked_count = 0;

enum { PICK_CUT = 0, PICK_MISSED = 1, PICK_ABORT = 2, PICK_GAVE_UP = 3 };   // GAVE_UP = cut tried, tomato still there

char     line[64];
uint8_t  line_len = 0;
uint32_t last_char_ms = 0;

// defined further down
void Print_Where();
void Center_All();
bool Move_Axis_To(Axis& a, float units);
bool Move_Servo_To(int si, float us);
float Centre_Of(const ServoCh& sv);
ArmQ Current_Arm_Q();
CamPose Cam_Forward(const ArmQ& q);
void Vision_Poll();
bool Look_After_Settle();
bool Move_Arm_Together(float j1, float j2, float wrist_us);

// helpers

long To_Steps(const Axis& a, float units) { return lroundf(units * a.steps_per_unit); }

bool Limit_Raw(const Axis& a) { return digitalRead(a.limit_pin) == Limit_Pressed_Level; }

// debounced: must read pressed twice in a row
bool Limit_Hit(const Axis& a) {
  if (!Limit_Raw(a)) return false;
  delayMicroseconds(30);
  return Limit_Raw(a);
}

// throws away anything waiting on the serial port. returns true if it held a real character
bool Stop_Requested() {
  bool stop = false;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c != '\r' && c != '\n') stop = true;
  }
  return stop;
}

int Find_Axis(const char* name) {
  for (int i = 0; i < Num_Axes; i++) if (!strcmp(name, axes[i].name)) return i;
  return -1;
}

bool All_Zeroed() {
  for (int i = 0; i < Num_Axes; i++) if (!axes[i].zeroed) return false;
  return true;
}

// stepping

// why the last move ended early (nullptr = it didn't)
const char* abort_reason = nullptr;

void Step_Pulse(const Axis& a) {
  digitalWrite(a.step_pin, HIGH);
  delayMicroseconds(Step_Pulse_us);
  digitalWrite(a.step_pin, LOW);
}

void Set_Direction(const Axis& a, bool positive) {
  digitalWrite(a.dir_pin, (positive != a.dir_invert) ? HIGH : LOW);
  delayMicroseconds(Dir_Setup_us);
}

// runs one way at up to `units_per_sec` (ramping up from the start speed) until the switch reaches the
// wanted state. returns the steps travelled, or -1 if it went max_steps without getting there, or if you
// typed something (abort_reason says which)
long Jog_Until(const Axis& a, bool positive, float units_per_sec, bool want_pressed, long max_steps) {
  abort_reason = nullptr;
  const float v_target = units_per_sec * a.steps_per_unit;
  const float v0      = fminf(Start_Speed_Steps, v_target);
  Set_Direction(a, positive);
  long n = 0;
  uint32_t next_step = micros();

  while (Limit_Hit(a) != want_pressed) {
    if (n >= max_steps) { abort_reason = "travelled too far"; return -1; }
    if (Serial.available() && Stop_Requested()) { abort_reason = "stopped by you"; return -1; }
    const float v = fminf(v_target, sqrtf(v0 * v0 + 2.0f * Accel_Steps * (float)n));
    while ((int32_t)(micros() - next_step) < 0) {
      if (Limit_Hit(a) == want_pressed) return n;
    }
    Step_Pulse(a);
    n++;
    next_step += (uint32_t)(1000000.0f / v);
  }
  return n;
}

// moves a fixed number of steps away from the switch with a ramp up and down. the switch is not checked
// (this is only used to back off it). returns false if you typed something
bool Move_Away(const Axis& a, long steps, float units_per_sec) {
  abort_reason = nullptr;
  const float v_max = units_per_sec * a.steps_per_unit;
  const float v0   = fminf(Start_Speed_Steps, v_max);
  Set_Direction(a, true);
  uint32_t next_step = micros();
  for (long i = 0; i < steps; i++) {
    const float v_up   = sqrtf(v0 * v0 + 2.0f * Accel_Steps * (float)i);
    const float v_down = sqrtf(v0 * v0 + 2.0f * Accel_Steps * (float)(steps - 1 - i));
    const float v     = fminf(v_max, fminf(v_up, v_down));
    while ((int32_t)(micros() - next_step) < 0) { }
    Step_Pulse(a);
    next_step += (uint32_t)(1000000.0f / v);
    if (Serial.available() && Stop_Requested()) { abort_reason = "stopped by you"; return false; }
  }
  return true;
}

// zeroing

bool Fail_Axis(Axis& a, const char* what) {
  a.zeroed = false;
  Serial.printf("!! %s NOT zeroed: %s", a.label, what);
  if (abort_reason) Serial.printf(" (%s)", abort_reason);
  Serial.println();
  Serial.println("   The motors are still holding. Cut the motor supply if anything looks wrong,");
  Serial.println("   fix the problem, then type zero (or press reset).");
  Stop_Requested();
  return false;
}

bool Zero_Axis(Axis& a) {
  const long max_travel   = To_Steps(a, a.range * Search_Margin);
  const long clear_travel = To_Steps(a, a.backoff * 5.0f);
  a.zeroed = false;
  Serial.printf("Zeroing %s ...\n", a.label);

  // 1. already on the switch: step clear of it first (away = positive)
  if (Limit_Hit(a)) {
    Serial.println("  switch already pressed, backing off first");
    if (Jog_Until(a, true, a.slow, false, clear_travel) < 0)
      return Fail_Axis(a, "switch stays pressed - check the wiring or Limit_Pressed_Level");
  }

  // 2. fast search towards the switch
  Serial.printf("  searching - if it moves AWAY from its switch, cut the power and flip %s\n", a.invert_flag);
  const uint32_t search_start = millis();
  const long found = Jog_Until(a, false, a.fast, true, max_travel);
  if (found < 0) {
    if (abort_reason && !strcmp(abort_reason, "travelled too far")) {
      Serial.printf("  searched %.0f %s in %.1f s without finding the switch\n",
                    max_travel / a.steps_per_unit, a.unit, (millis() - search_start) / 1000.0f);
      Serial.println("  If the arm really moved much LESS than that, Microsteps doesn't match the M0-M2 wiring.");
      Serial.println("  If it moved the right distance the wrong way, flip its DIR_INVERT flag.");
    }
    return Fail_Axis(a, "switch never triggered - check the wiring, the DIR_INVERT flag, or the range");
  }
  Serial.printf("  switch found after %.1f %s\n", found / a.steps_per_unit, a.unit);

  // 3. back off until it releases, then touch it again slowly so the zero is repeatable
  if (Jog_Until(a, true, a.slow, false, clear_travel) < 0)
    return Fail_Axis(a, "switch did not release when backing off");
  if (Jog_Until(a, false, a.slow, true, clear_travel * 2) < 0)
    return Fail_Axis(a, "switch did not re-trigger on the slow approach");

  // 4. back off a fixed distance and call that zero
  const long backoff_steps = To_Steps(a, a.backoff);
  if (!Move_Away(a, backoff_steps, a.fast * Backoff_Speed_Factor))
    return Fail_Axis(a, "stopped while backing off");

  if (Limit_Raw(a)) Serial.println("  WARNING: still touching the switch after backing off - check it releases cleanly");
  a.zeroed = true;
  a.pos = 0;
  Serial.printf("  %s zeroed (%.2f %s clear of the switch)\n", a.label, backoff_steps / a.steps_per_unit, a.unit);
  return true;
}

// sends one servo straight to its zero (a jump: a servo can't report where it is), then waits for it
bool Zero_Servo(int si) {
  ServoCh& sv = servos[si];
  sv.zeroed = false;
  if (!pca_found) {
    Serial.printf("!! %s NOT zeroed: PCA9685 not found at 0x%02X (check SDA D%d / SCL D%d, its 3.3 V and GND)\n",
                  sv.label, PCA_Addr, SDA_Pin, SCL_Pin);
    return false;
  }
  sv.us = constrain(sv.zero_us, sv.hard_min, sv.hard_max);
  pwm.writeMicroseconds(sv.ch, (uint16_t)(sv.us + 0.5f));
  delay(600);                   // give it time to get there
  sv.zeroed = true;
  Serial.printf("%s zeroed at %.0f us (channel %d)\n", sv.label, sv.us, sv.ch);
  return true;
}

// the move a servo makes straight after zeroing: an optional sweep to both limits, then its centre
bool Servo_After_Zero(int si) {
  ServoCh& sv = servos[si];
  if (sv.sweep) {
    Serial.printf("  %s sweeping to its limits\n", sv.label);
    if (!Move_Servo_To(si, sv.min_us)) return false;
    if (!Move_Servo_To(si, sv.max_us)) return false;
  }
  return Move_Servo_To(si, Centre_Of(sv));
}

// one part of the sequence: zero it, then (if Center_After_Zero) move it to its centre
bool Do_Part(int p) {
  if (p >= P_WRIST) {
    const int si = p - P_WRIST;
    if (!Servos_On) { Serial.printf("Skipping %s (Servos_On = false)\n", servos[si].label); return true; }
    Serial.printf("\n%s\n", servos[si].label);
    if (!Zero_Servo(si)) return false;
    return !Center_After_Zero || Servo_After_Zero(si);
  }
  Axis& a = axes[p];
  if (!Steppers_On) { Serial.printf("Skipping %s (Steppers_On = false)\n", a.label); return true; }
  if (!a.enabled)   { Serial.printf("Skipping %s (turned off in the settings)\n", a.label); return true; }
  Serial.println();
  if (!Zero_Axis(a)) return false;
  if (!Center_After_Zero) return true;
  if (p == AX_Z && !Center_Z) { Serial.println("  Z stays at zero (Center_Z = false)"); return true; }
  return Move_Axis_To(a, 0.5f * a.max_units);
}

// runs Part_Sequence: each part zeros and moves before the next one starts
void Zero_All() {
  Serial.println("\nZEROING");
  for (int k = 0; k < Num_Parts; k++) {
    if (!Do_Part(Part_Sequence[k])) {
      Serial.println("Sequence stopped - the parts after this one were not touched.");
      Print_Where();
      return;
    }
  }
  Serial.println("\nZEROING DONE.");
  Print_Where();
}

// moving, limits, centre

int Find_Servo(const char* name) {
  for (int i = 0; i < Num_Servos; i++) if (!strcmp(name, servos[i].name)) return i;
  return -1;
}

float Us_To_Deg(float us) { return (us - Servo_Min_us) * 180.0f / (Servo_Max_us - Servo_Min_us); }

bool Parse_Float(const char* s, float& out) {
  char* end;
  out = strtof(s, &end);
  return end != s && *end == 0;
}

// wireless camera link

// runs on the Wi-Fi task for every packet heard. kept short: check it, copy it, count it
void On_Camera_Packet(const uint8_t* mac, const uint8_t* data, int len) {
  if (len != (int)sizeof(VisionPacket)) return;
  VisionPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != Link_Magic || p.version != Link_Version || p.link_id != Link_ID) return;   // not ours
  portENTER_CRITICAL(&rx_mux);
  if (!rx.have_mac) { memcpy(rx.mac, mac, 6); rx.have_mac = true; }
  if (memcmp(mac, rx.mac, 6) == 0) {                         // only the camera board it locked on to
    rx.pkt    = p;
    rx.rx_ms   = millis();
    rx.count++;
    rx.consec = (p.flags & PKT_FOUND) ? rx.consec + 1 : 0;
    rx.hist   = (uint8_t)((rx.hist << 1) | ((p.flags & (PKT_FOUND | PKT_HELD)) ? 1 : 0));   // flicker-filled
  }
  portEXIT_CRITICAL(&rx_mux);
}

void Set_Channel(uint8_t ch) {
  if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) link_channel = ch;
}

// background task: while nothing is heard, step through channels 1-13 until the camera board turns up
void Link_Task(void*) {
  uint32_t last_hop = 0;
  for (;;) {
    uint32_t last, count;
    portENTER_CRITICAL(&rx_mux);
    last = rx.rx_ms;
    count = rx.count;
    portEXIT_CRITICAL(&rx_mux);
    const uint32_t now = millis();
    const bool heard = count > 0 && (now - last) < Link_Lost_ms;
    if (heard) {
      if (!link_locked) { link_locked = true; link_event = 1; }
    } else {
      if (link_locked) { link_locked = false; link_event = 2; }
      if (Link_Channel == 0 && now - last_hop >= Link_Hop_ms) {
        last_hop = now;
        Set_Channel(link_channel % 13 + 1);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void Link_Start() {
  if (!Camera_On) return;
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
    On_Camera_Packet(info->src_addr, data, len);
  });
#else
  esp_now_register_recv_cb([](const uint8_t* mac, const uint8_t* data, int len) {
    On_Camera_Packet(mac, data, len);
  });
#endif
  Set_Channel(Link_Channel ? Link_Channel : 1);
  xTaskCreatePinnedToCore(Link_Task, "cameraLink", 3072, nullptr, 1, nullptr, 0);
  Serial.printf("Camera link: ESP-NOW, link id %d, %s. This board's MAC: %s\n", Link_ID,
                Link_Channel ? "fixed channel" : "searching channels 1-13", WiFi.macAddress().c_str());
}

// copies the newest camera packet (if there is a new one) into vis. cheap: called on every motor step
void Vision_Poll() {
  if (!Camera_On) return;
  portENTER_CRITICAL(&rx_mux);
  if (rx.count != vis.last_count) {
    const VisionPacket& p = rx.pkt;
    vis.last_count  = rx.count;
    vis.rx_ms       = rx.rx_ms;
    vis.found      = (p.flags & PKT_FOUND) != 0;
    vis.cut        = (p.flags & PKT_CUT) != 0;
    vis.held       = (p.flags & PKT_HELD) != 0;
    vis.clipped    = (p.flags & PKT_CLIPPED) != 0;
    vis.ex         = p.ex;
    vis.ey         = p.ey;
    vis.size       = p.size;
    vis.red        = p.red;
    vis.cut_size    = p.cut_size;
    vis.cut_size_max = p.cut_size_max;
    vis.frame      = p.frame;
    vis.cam_channel = p.channel;
    vis.consec     = rx.consec;
    vis.recent     = __builtin_popcount(rx.hist & 0x1F);
    vis.ever_seen   = true;
  }
  portEXIT_CRITICAL(&rx_mux);

  if (link_event) {
    const int e = link_event;
    link_event = 0;
    if (e == 1) Serial.printf("Camera link: hearing the camera board on channel %d (%02X:%02X:%02X:%02X:%02X:%02X)\n",
                              link_channel, rx.mac[0], rx.mac[1], rx.mac[2], rx.mac[3], rx.mac[4], rx.mac[5]);
    else        Serial.println("Camera link: lost - searching the channels again");
  }
}

// start counting "frames in a row" from now
void Reset_Consec() {
  portENTER_CRITICAL(&rx_mux);
  rx.consec = 0;
  rx.hist = 0;
  portEXIT_CRITICAL(&rx_mux);
  vis.consec = 0;
  vis.recent = 0;
}

// forgets the last packet, so only packets that arrive from now on can trigger anything
void Vision_Flush() {
  if (!Camera_On) return;
  portENTER_CRITICAL(&rx_mux);
  rx.consec = 0;
  rx.hist = 0;
  vis.last_count = rx.count;
  portEXIT_CRITICAL(&rx_mux);
  vis.consec = 0;
  vis.recent = 0;
  vis.found = false;
  vis.cut = false;
}

bool Vision_Fresh() { return vis.ever_seen && (int32_t)(millis() - vis.rx_ms) < (int32_t)Vision_Stale_ms; }

// distance to the tomato from its size in the picture (needs Ball_Diameter_mm and Camera_HFOV_deg)
float Distance_From_Size(float size_permille) {
  const float k = 2.0f * tanf(0.5f * Camera_HFOV_deg * DEG_TO_RAD);
  return Ball_Diameter_mm * 1000.0f / (k * fmaxf(size_permille, 1.0f));
}

// true when a tomato should interrupt the scan: typed t, or the camera has seen red in Trigger_Frames of the last
// 5 frames (not necessarily in a row: detection often flickers in and out, especially at the edge of the picture)
bool Tomato_Seen() {
  if (sim_tomato) return true;
  return Camera_On && (int32_t)(millis() - ignore_until_ms) >= 0 && Vision_Fresh() && vis.recent >= Trigger_Frames;
}

bool Cut_Commanded() { return Camera_On && Vision_Fresh() && vis.cut; }

// called on every step of every move and during dwells. reads the camera and the keyboard
// returns true if the current move should stop (stop_why says why)
bool Check_Stop() {
  Vision_Poll();
  while (Serial.available()) {
    const char c = (char)tolower(Serial.read());
    if (c == '\r' || c == '\n') continue;
    if (watching && c == 't') sim_tomato = true;
    else if (stop_why == STOP_NONE) stop_why = STOP_USER;
  }
  if (stop_why == STOP_NONE && watching && Tomato_Seen()) stop_why = STOP_TOMATO;
  if (stop_why == STOP_NONE && watching_cut && Cut_Commanded()) stop_why = STOP_CUT;
  return stop_why != STOP_NONE;
}

const char* Stop_Text() {
  switch (stop_why) {
    case STOP_TOMATO: return " (TOMATO SEEN)";
    case STOP_CUT:    return " (CUT COMMAND)";
    case STOP_USER:   return " (stopped by you)";
    default:          return "";
  }
}

// moves a zeroed stepper to `units` (mm or deg from zero), with a ramp up and down
// allowed from 0 to the axis's full travel. stops early (smoothly) if Check_Stop() says so, or if it touches its
// switch on the way down (then the position is lost and the axis has to be zeroed again)
bool Move_Axis_To(Axis& a, float units) {
  if (!a.zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", a.label, a.name); return false; }
  const float wanted = units;
  units = constrain(units, 0.0f, a.range);
  if (units != wanted)
    Serial.printf("  limited: %s can only go from 0 to %.0f %s from zero\n", a.label, a.range, a.unit);

  stop_why = STOP_NONE;
  long total = labs(To_Steps(a, units) - a.pos);
  if (total == 0) {
    if (!scanning) Serial.printf("  %s already at %.2f %s from zero\n", a.label, a.pos / a.steps_per_unit, a.unit);
    return true;
  }
  const bool positive = To_Steps(a, units) > a.pos;
  Set_Direction(a, positive);

  const float v_max = a.move_speed * a.steps_per_unit * speed_scale;
  const float v0   = fminf(Start_Speed_Steps, v_max);
  bool slowing = false, hit_switch = false;
  uint32_t next_step = micros();

  for (long i = 0; i < total; i++) {
    const float v_up   = sqrtf(v0 * v0 + 2.0f * Accel_Steps * (float)i);
    const float v_down = sqrtf(v0 * v0 + 2.0f * Accel_Steps * (float)(total - 1 - i));
    const float v     = fminf(v_max, fminf(v_up, v_down));
    while ((int32_t)(micros() - next_step) < 0) {
      if (!positive && Limit_Hit(a)) { hit_switch = true; break; }
    }
    if (hit_switch) break;
    Step_Pulse(a);
    a.pos += positive ? 1 : -1;
    next_step += (uint32_t)(1000000.0f / v);
    if (!slowing && Check_Stop()) {                              // slow down and stop
      const long stop_in = (long)((v * v - v0 * v0) / (2.0f * Accel_Steps));
      if (i + 1 + stop_in < total) total = i + 1 + stop_in;
      slowing = true;
    }
  }
  if (stop_why != STOP_TOMATO) Stop_Requested();   // throw away anything typed (but keep watching the camera)

  if (hit_switch) {
    a.zeroed = false;
    Serial.printf("!! %s touched its limit switch - its position is lost. Type zero %s.\n", a.label, a.name);
    return false;
  }
  const float now = a.pos / a.steps_per_unit;
  Serial.printf("  %s at %.2f %s from zero%s   (max set to %.2f %s)%s\n", a.label, now, a.unit,
                Stop_Text(), a.max_units, a.unit,
                now > a.max_units + 0.01f ? "  <- beyond the max currently set" : "");
  return !slowing;
}

// ramps a servo to `us`, kept inside its hard limits. returns false if Check_Stop() stopped it
bool Move_Servo_To(int si, float us) {
  ServoCh& sv = servos[si];
  if (!pca_found) { Serial.println("PCA9685 not found - no servo output"); return false; }
  const float wanted = us;
  us = constrain(us, sv.hard_min, sv.hard_max);
  if (us != wanted) Serial.printf("  limited: %s is never sent outside %.0f-%.0f us\n", sv.label, sv.hard_min, sv.hard_max);
  stop_why = STOP_NONE;
  if (scanning && sv.us == us) return true;      // already there: nothing to say
  const float step = Servo_Speed_us_s * 0.02f;   // per 20 ms
  bool stopped = false;
  while (sv.us != us) {
    if (fabsf(us - sv.us) <= step) sv.us = us;
    else sv.us += (us > sv.us) ? step : -step;
    pwm.writeMicroseconds(sv.ch, (uint16_t)(sv.us + 0.5f));
    for (int t = 0; t < 20; t++) { delay(1); if (Check_Stop()) break; }   // keep reading the camera while waiting
    if (stop_why != STOP_NONE) { stopped = true; break; }
  }
  if (stop_why != STOP_TOMATO) Stop_Requested();
  const bool outside = sv.us < sv.min_us - 0.5f || sv.us > sv.max_us + 0.5f;
  Serial.printf("  %s at %.0f us (about %.0f deg)%s   (limits set to %.0f-%.0f us)%s\n", sv.label, sv.us,
                Us_To_Deg(sv.us), stopped ? Stop_Text() : "", sv.min_us, sv.max_us,
                outside ? "  <- outside the limits currently set" : "");
  return !stopped;
}

float Centre_Of(const ServoCh& sv) {
  if (sv.centre_mode < 0) return sv.min_us;
  if (sv.centre_mode > 0) return sv.max_us;
  return 0.5f * (sv.min_us + sv.max_us);
}

// moves every part to its centre, one at a time in Part_Sequence order (no wrist sweep)
void Center_All() {
  Serial.println("RECENTRING");
  for (int k = 0; k < Num_Parts; k++) {
    const int p = Part_Sequence[k];
    bool ok = true;
    if (p >= P_WRIST) {
      const int si = p - P_WRIST;
      if (!Servos_On || !pca_found) continue;
      if (!servos[si].zeroed) { Serial.printf("  %s skipped - not zeroed\n", servos[si].label); continue; }
      ok = Move_Servo_To(si, Centre_Of(servos[si]));
    } else {
      Axis& a = axes[p];
      if (!Steppers_On) continue;
      if (p == AX_Z && !Center_Z) { Serial.println("  Z stays at zero (Center_Z = false)"); continue; }
      if (!a.zeroed) { Serial.printf("  %s skipped - not zeroed\n", a.label); continue; }
      ok = Move_Axis_To(a, 0.5f * a.max_units);
    }
    if (!ok) { Serial.println("Recentring stopped."); return; }
  }
}

// prints the limits as lines ready to paste over the ones in the settings
void Print_Limits() {
  Serial.println("LIMITS - paste these over the matching lines in the settings, then upload:");
  Serial.printf("const float Z_Max_mm     = %.1ff;    // highest the carriage should go above zero\n", axes[AX_Z].max_units);
  Serial.printf("const float J1_Max_deg   = %.1ff;    // furthest joint 1 should turn (clockwise) from its zero\n", axes[AX_J1].max_units);
  Serial.printf("const float J2_Max_deg   = %.1ff;    // furthest joint 2 should turn (clockwise) from its zero\n", axes[AX_J2].max_units);
  Serial.printf("const float Wrist_Min_us = %.1ff,  Wrist_Max_us = %.1ff;   // wrist servo travel\n", servos[0].min_us, servos[0].max_us);
  Serial.printf("const float Grip_Open_us = %.1ff;   // scissors widest open (Grip_Closed_us above is the closed end)\n", servos[1].min_us);
  if (servos[1].max_us < Grip_Closed_us - 0.5f)
    Serial.printf("const float Grip_Closed_us = %.1ff;     // scissors fully closed. Never exceeded.\n", servos[1].max_us);
  Serial.printf("Centres: Z %.1f mm, J1 %.1f deg, J2 %.1f deg, wrist %.0f us, scissors %.0f us (closed)\n",
                0.5f * axes[AX_Z].max_units, 0.5f * axes[AX_J1].max_units, 0.5f * axes[AX_J2].max_units,
                Centre_Of(servos[0]), Centre_Of(servos[1]));
}

// "max X" / "min X": records the current position as that limit
void Set_Limit(bool is_max, const char* what) {
  const int ax = Find_Axis(what);
  if (ax >= 0) {
    Axis& a = axes[ax];
    if (!is_max) { Serial.printf("%s's minimum is its zero - only max can be set\n", a.label); return; }
    if (!a.zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", a.label, a.name); return; }
    a.max_units = a.pos / a.steps_per_unit;
    Serial.printf("%s max = %.2f %s from zero (centre will be %.2f %s)\n", a.label, a.max_units, a.unit,
                  0.5f * a.max_units, a.unit);
    return;
  }
  const int si = Find_Servo(what);
  if (si >= 0) {
    ServoCh& sv = servos[si];
    if (is_max) {
      if (sv.us <= sv.min_us) { Serial.printf("can't: that is below %s's min (%.0f us)\n", sv.label, sv.min_us); return; }
      sv.max_us = sv.us;
    } else {
      if (sv.us >= sv.max_us) { Serial.printf("can't: that is above %s's max (%.0f us)\n", sv.label, sv.max_us); return; }
      sv.min_us = sv.us;
    }
    Serial.printf("%s %s = %.0f us  (limits now %.0f-%.0f us, centre %.0f us)\n", sv.label, is_max ? "max" : "min",
                  sv.us, sv.min_us, sv.max_us, Centre_Of(sv));
    return;
  }
  Serial.println("usage: max z|j1|j2|wrist|grip   or   min wrist|grip");
}

// scan pattern

Pose Current_Pose() {
  return { axes[AX_Z].pos / axes[AX_Z].steps_per_unit, axes[AX_J1].pos / axes[AX_J1].steps_per_unit,
           axes[AX_J2].pos / axes[AX_J2].steps_per_unit, servos[0].us };
}

// waypoint k -> which height and which side. every height: each side in the listed order
int Level_Of(int k) { return k / Num_Views; }
int View_Of(int k)  { return k % Num_Views; }
Pose Waypoint_Pose(int k) {
  const View& v = views[View_Of(k)];
  return { Scan_Levels_mm[Level_Of(k)], v.j1, v.j2, v.wrist_us };
}

// moves J1, J2 and the wrist together: they start and finish at the same moment, so the camera sweeps
// smoothly instead of one joint at a time. each one stays within its own speed, and the whole move ramps up and
// down. stops (smoothly) if Check_Stop() says so
bool Move_Arm_Together(float j1, float j2, float wrist_us) {
  Axis* ax[2] = { &axes[AX_J1], &axes[AX_J2] };
  const float target[2] = { j1, j2 };
  long start[2], dist[2];
  float vs = 1.0e9f, as = 1.0e9f;      // speed and acceleration as "fraction of the whole move" per second
  stop_why = STOP_NONE;

  for (int i = 0; i < 2; i++) {
    if (!ax[i]->zeroed) { Serial.printf("%s is not zeroed - type zero %s first\n", ax[i]->label, ax[i]->name); return false; }
    const float units = constrain(target[i], 0.0f, ax[i]->range);
    start[i] = ax[i]->pos;
    dist[i]  = To_Steps(*ax[i], units) - start[i];
    if (dist[i] != 0) {
      vs = fminf(vs, ax[i]->move_speed * ax[i]->steps_per_unit * speed_scale / labs(dist[i]));
      as = fminf(as, Accel_Steps / labs(dist[i]));
    }
  }
  ServoCh& w = servos[0];
  const bool use_wrist = Servos_On && pca_found;
  const float w0 = w.us;
  const float wd = use_wrist ? constrain(wrist_us, w.hard_min, w.hard_max) - w0 : 0.0f;
  if (wd != 0.0f) {
    vs = fminf(vs, Servo_Speed_us_s * speed_scale / fabsf(wd));
    as = fminf(as, 4.0f * Servo_Speed_us_s / fabsf(wd));
  }
  if (dist[0] == 0 && dist[1] == 0 && wd == 0.0f) return true;     // already there

  for (int i = 0; i < 2; i++) if (dist[i] != 0) Set_Direction(*ax[i], dist[i] > 0);

  // trapezoid profile for the fraction done, s = 0 -> 1
  float vp, ta, tc;
  if (vs * vs / as >= 1.0f) { vp = sqrtf(as); ta = vp / as; tc = 0.0f; }     // too short to reach full speed
  else                      { vp = vs; ta = vs / as; tc = (1.0f - vp * ta) / vp; }
  const float total_time = 2.0f * ta + tc;
  auto s_at = [&](float t) -> float {
    if (t <= 0.0f) return 0.0f;
    if (t < ta)      return 0.5f * as * t * t;
    if (t < ta + tc) return 0.5f * as * ta * ta + vp * (t - ta);
    if (t < total_time)       { const float d = total_time - t; return 1.0f - 0.5f * as * d * d; }
    return 1.0f;
  };
  auto v_at = [&](float t) -> float {
    if (t <= 0.0f || t >= total_time) return 0.0f;
    if (t < ta)      return as * t;
    if (t < ta + tc) return vp;
    return as * (total_time - t);
  };

  bool stopping = false, hit_switch = false;
  float ts = 0.0f, ss = 0.0f, vstop = 0.0f, end_t = total_time;
  const uint32_t t0 = micros();
  uint32_t last_servo = 0;

  while (true) {
    const float t = (micros() - t0) * 1.0e-6f;
    float s;
    if (!stopping) s = s_at(t);
    else { const float d = fminf(t, end_t) - ts; s = ss + vstop * d - 0.5f * as * d * d; }
    const bool done = t >= end_t;

    for (int i = 0; i < 2 && !hit_switch; i++) {
      const long want = start[i] + lroundf(s * dist[i]);
      while (ax[i]->pos != want) {
        const bool up = want > ax[i]->pos;
        if (!up && Limit_Hit(*ax[i])) { hit_switch = true; break; }
        Step_Pulse(*ax[i]);
        delayMicroseconds(3);                         // low time between pulses
        ax[i]->pos += up ? 1 : -1;
      }
    }
    if (hit_switch) break;
    if (use_wrist && wd != 0.0f && (millis() - last_servo >= 20 || done)) {
      last_servo = millis();
      w.us = w0 + s * wd;
      pwm.writeMicroseconds(w.ch, (uint16_t)(w.us + 0.5f));
    }
    if (done) break;
    if (!stopping && Check_Stop()) {                   // slow down from the current speed, then stop
      stopping = true;
      ts = t; ss = s_at(t); vstop = v_at(t);
      end_t = ts + vstop / as;
    }
  }
  if (stop_why != STOP_TOMATO) Stop_Requested();

  if (hit_switch) {
    for (int i = 0; i < 2; i++) {
      if (Limit_Raw(*ax[i])) {
        ax[i]->zeroed = false;
        Serial.printf("!! %s touched its limit switch - its position is lost. Type zero %s.\n", ax[i]->label, ax[i]->name);
      }
    }
    return false;
  }
  Serial.printf("  arm at J1 %.1f, J2 %.1f deg, wrist %.0f us%s\n", ax[0]->pos / ax[0]->steps_per_unit,
                ax[1]->pos / ax[1]->steps_per_unit, w.us, stopping ? Stop_Text() : "");
  return !stopping;
}

// moves to a pose: Z first on its own, then J1, J2 and the wrist together. false if a move was stopped
bool Go_To_Pose(const Pose& p) {
  if (!Move_Axis_To(axes[AX_Z], p.z)) return false;
  return Move_Arm_Together(p.j1, p.j2, p.wrist_us);
}

int Find_View(const char* name) {
  for (int v = 0; v < Num_Views; v++) if (!strcmp(name, views[v].name)) return v;
  return -1;
}

// prints the views as lines to paste over Scan_Views in the settings
void Print_Views() {
  Serial.println("Scan_Views - paste these over the rows in  const View Scan_Views[] = { ... }  in the settings:");
  for (int v = 0; v < Num_Views; v++)
    Serial.printf("  { \"%s\",%*s%6.1ff,  %6.1ff,   %6.1ff },\n", views[v].name, (int)(8 - strlen(views[v].name)), "",
                  views[v].j1, views[v].j2, views[v].wrist_us);
}

// stands still and looks. returns false if a tomato is seen or you type something (stop_why says which)
// the look always lasts a full `ms` of real watching: if sightings are being ignored for a moment (just after a false
// alarm or a pick), the look is made longer by that much, so no view is ever skipped
bool Dwell(uint32_t ms) {
  stop_why = STOP_NONE;
  const uint32_t start = (int32_t)(ignore_until_ms - millis()) > 0 ? ignore_until_ms : millis();
  const uint32_t end = start + ms;
  uint32_t last = vis.last_count, next_report = millis() + 1000;
  int frames = 0, red = 0;
  while ((int32_t)(end - millis()) > 0) {
    if (Check_Stop()) return false;
    if (vis.last_count != last) { last = vis.last_count; frames++; if (vis.found || vis.held) red++; }
    if (scanning && (int32_t)(millis() - next_report) >= 0) {   // once a second: is the camera talking, does it see red?
      next_report += 1000;
      if (frames == 0) Serial.printf("    looking: NO camera packets (link %s, channel %d) - type camera after pausing to check\n",
                                     link_locked ? "was receiving" : "searching", link_channel);
      else             Serial.printf("    looking: %d frames this second, red in %d%s\n", frames, red,
                                     (int32_t)(millis() - ignore_until_ms) < 0 ? " (ignoring sightings for a moment)" : "");
      frames = red = 0;
    }
    delay(1);
  }
  return true;
}

// waits without reacting to tomatoes. false if you type something
bool Dwell_Quiet(uint32_t ms) {
  const uint32_t end = millis() + ms;
  while ((int32_t)(end - millis()) > 0) {
    Vision_Poll();
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return false; }
    delay(5);
  }
  return true;
}

// the arm has stopped because of a sighting. wait for it to settle, then the camera must keep seeing the tomato
bool Confirm_Tomato() {
  if (sim_tomato) { Serial.println("  (typed t - treating it as a real tomato)"); return true; }
  Serial.printf("  possible tomato (ex %d, ey %d, size %d) - checking with the arm still\n", vis.ex, vis.ey, vis.size);
  const uint32_t settle_end = millis() + Settle_ms;
  while ((int32_t)(settle_end - millis()) > 0) Vision_Poll();
  Vision_Flush();                                      // only count frames from now on
  uint32_t last = vis.last_count;
  int frames = 0, red = 0;
  const uint32_t give_up = millis() + Confirm_Timeout_ms;
  while ((int32_t)(give_up - millis()) > 0 && frames < 3 * Confirm_Frames) {
    Vision_Poll();
    if (vis.last_count != last) {
      last = vis.last_count;
      frames++;
      if (vis.found || vis.held) red++;
      if (red >= Confirm_Frames) { Serial.printf("  confirmed (red in %d of %d frames)\n", red, frames); return true; }
    }
  }
  Serial.printf("  false alarm (red in only %d of %d frames%s) - carrying on\n", red, frames,
                frames == 0 ? ": NO camera packets arriving" : "");
  ignore_until_ms = millis() + False_Alarm_Holdoff_ms;
  return false;
}

// camera geometry (seen from above)

ArmQ Current_Arm_Q() {
  return { axes[AX_J1].pos / axes[AX_J1].steps_per_unit, axes[AX_J2].pos / axes[AX_J2].steps_per_unit, servos[S_WRIST].us };
}

static float Wrap_Rad(float a) { return atan2f(sinf(a), cosf(a)); }

// which way the wrist turns (+1 / -1) and whether the picture is mirrored left/right (+1 = not mirrored, -1 =
// mirrored). 0 = not known yet: found by Find_Directions() at the first pick. set Wrist_Turn / Lateral_Sign to skip that
float wrist_turn = Wrist_Turn;
float image_lat  = Lateral_Sign;
float j1Straight = J1_Straight_deg, j2Straight = J2_Straight_deg, wrist_straight_us = Wrist_Straight_us;   // set straight changes these
bool Directions_Known() { return wrist_turn != 0.0f && image_lat != 0.0f; }

// joint positions -> where the camera is and which way it points, for a given wrist direction
CamPose Cam_Forward_W(const ArmQ& q, float wt) {
  const float t1 = J1_Turn * (q.j1 - j1Straight) * DEG_TO_RAD;
  const float t2 = J2_Turn * (q.j2 - j2Straight) * DEG_TO_RAD;
  const float t3 = wt * (q.wrist_us - wrist_straight_us) / Wrist_us_Per_Deg * DEG_TO_RAD;
  CamPose c;
  c.x = Link1_mm * cosf(t1) + Link2_mm * cosf(t1 + t2) + Camera_mm * cosf(t1 + t2 + t3);
  c.y = Link1_mm * sinf(t1) + Link2_mm * sinf(t1 + t2) + Camera_mm * sinf(t1 + t2 + t3);
  c.h = Wrap_Rad(t1 + t2 + t3);
  return c;
}

CamPose Cam_Forward(const ArmQ& q) { return Cam_Forward_W(q, wrist_turn != 0.0f ? wrist_turn : 1.0f); }

// wanted camera position and direction -> joint positions. of the two elbow choices it takes the one nearest
// `from`. false if out of reach or a joint would go past its limit
bool Cam_Inverse(const CamPose& c, const ArmQ& from, ArmQ& out) {
  const float wt = wrist_turn != 0.0f ? wrist_turn : 1.0f;
  const float wx = c.x - Camera_mm * cosf(c.h);       // step back from the camera to the wrist
  const float wy = c.y - Camera_mm * sinf(c.h);
  float c2 = (wx * wx + wy * wy - Link1_mm * Link1_mm - Link2_mm * Link2_mm) / (2.0f * Link1_mm * Link2_mm);
  if (c2 > 1.0f || c2 < -1.0f) return false;
  const float bend = acosf(c2);

  bool found = false;
  float best_cost = 1.0e9f;
  for (int side = -1; side <= 1; side += 2) {
    const float t2 = side * bend;
    const float t1 = Wrap_Rad(atan2f(wy, wx) - atan2f(Link2_mm * sinf(t2), Link1_mm + Link2_mm * cosf(t2)));
    const float t3 = Wrap_Rad(c.h - t1 - t2);
    ArmQ q;
    q.j1      = j1Straight + t1 * RAD_TO_DEG / J1_Turn;
    q.j2      = j2Straight + t2 * RAD_TO_DEG / J2_Turn;
    q.wrist_us = wrist_straight_us + t3 * RAD_TO_DEG / wt * Wrist_us_Per_Deg;
    const float e = 0.05f;
    if (q.j1 < -e || q.j1 > axes[AX_J1].max_units + e) continue;
    if (q.j2 < -e || q.j2 > axes[AX_J2].max_units + e) continue;
    if (q.wrist_us < servos[S_WRIST].min_us - 0.5f || q.wrist_us > servos[S_WRIST].max_us + 0.5f) continue;
    q.j1      = constrain(q.j1, 0.0f, axes[AX_J1].max_units);
    q.j2      = constrain(q.j2, 0.0f, axes[AX_J2].max_units);
    q.wrist_us = constrain(q.wrist_us, servos[S_WRIST].min_us, servos[S_WRIST].max_us);
    // a big swing for a small move means the elbow would flip over: not wanted
    if (fabsf(q.j1 - from.j1) > Max_Plan_Swing_deg || fabsf(q.j2 - from.j2) > Max_Plan_Swing_deg) continue;
    const float cost = fabsf(q.j1 - from.j1) + fabsf(q.j2 - from.j2) + fabsf(q.wrist_us - from.wrist_us) / Wrist_us_Per_Deg;
    if (cost < best_cost) { best_cost = cost; out = q; found = true; }
  }
  return found;
}

// steering by the camera
// each look the camera measures the tomato: how far away it is and how far right of / below the aim point, in mm
// (its known size is the ruler). with the arm model above that gives where the tomato is, seen from above. the arm
// then works out a camera position nearer to it, on the line to the tomato and pointing at it, and the J1, J2 and
// wrist angles for that. J1 is what swings the whole arm out towards a plant at the side, so it does most of the
// approaching. if that exact heading can't be reached (a joint or the wrist at its limit), headings either side are
// tried until one fits. after every move it measures again, so small errors in the model are corrected as it goes
// the model can't know which way the wrist turns or whether the picture is mirrored: at the first pick it nudges
// J1 and the wrist and works that out from how the tomato moved (Find_Directions). set Wrist_Turn / Lateral_Sign to
// the values it prints to skip that next time

// where the tomato is (seen from above, mm from J1), from a measurement taken at pose q
void Tomato_XY(const ArmQ& q, const TomatoSeen& t, float lat, float wt, float& tx, float& ty) {
  const CamPose c = Cam_Forward_W(q, wt);
  tx = c.x + t.dist * cosf(c.h) + lat * t.right_mm * sinf(c.h);
  ty = c.y + t.dist * sinf(c.h) - lat * t.right_mm * cosf(c.h);
}

// what the camera would measure, from pose q, of a tomato at (tx, ty)
void Predict_Seen(const ArmQ& q, float lat, float wt, float tx, float ty, float& right, float& dist) {
  const CamPose c = Cam_Forward_W(q, wt);
  const float dx = tx - c.x, dy = ty - c.y;
  dist  = dx * cosf(c.h) + dy * sinf(c.h);
  right = lat * (dx * sinf(c.h) - dy * cosf(c.h));
}

// J1, J2 in degrees from zero; i = 2 is the wrist, in servo degrees
void Joint_Limits(int i, float& lo, float& hi) {
  if (i == 0)      { lo = 0.0f; hi = axes[AX_J1].max_units; }
  else if (i == 1) { lo = 0.0f; hi = axes[AX_J2].max_units; }
  else             { lo = servos[S_WRIST].min_us / Wrist_us_Per_Deg; hi = servos[S_WRIST].max_us / Wrist_us_Per_Deg; }
}

// waits for the arm to settle, then averages up to Measure_Frames fresh frames
int Measure_Tomato(TomatoSeen& t) {
  if (!Look_After_Settle()) return stop_why == STOP_USER ? MEAS_USER : MEAS_NO_CAMERA;
  float ex = 0.0f, ey = 0.0f, size = 0.0f;
  int found = 0, frames = 0;
  t.clipped = false;
  t.cut = false;
  uint32_t last = vis.last_count;
  bool fresh = true;                                    // the frame Look_After_Settle just got counts as the first
  const uint32_t give_up = millis() + Look_Timeout_ms;
  while (found < Measure_Frames && frames < 3 * Measure_Frames) {   // copes with detection flickering in and out
    Vision_Poll();
    if (fresh || vis.last_count != last) {
      fresh = false;
      last = vis.last_count;
      frames++;
      if (vis.cut) { t.cut = true; return MEAS_OK; }
      if (vis.found) { ex += vis.ex; ey += vis.ey; size += vis.size; found++; if (vis.clipped) t.clipped = true; }
    }
    if ((int32_t)(millis() - give_up) >= 0) break;
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return MEAS_USER; }
  }
  if (found == 0) return MEAS_NOT_FOUND;
  size = fmaxf(size / found, 1.0f);
  const float mm_per = Ball_Diameter_mm / (2.0f * size);
  t.size    = size;
  t.right_mm = (ex / found) * mm_per;
  t.down_mm  = Vertical_Sign * (ey / found) * mm_per;
  t.dist    = Distance_From_Size(size);
  return MEAS_OK;
}

int Move_And_Measure(const ArmQ& q, TomatoSeen& t) {
  if (!Move_Arm_Together(q.j1, q.j2, q.wrist_us)) return stop_why == STOP_USER ? MEAS_USER : MEAS_MOVE_FAILED;
  return Measure_Tomato(t);
}

// first pick only: nudge J1, then the wrist, and see which wrist direction and picture orientation explain how the
// tomato moved. t is the measurement before; afterwards it holds the latest one. returns a MEAS_ code
int Find_Directions(TomatoSeen& t) {
  Serial.println("  finding which way the wrist turns and whether the picture is mirrored (first pick only) ...");
  const bool was_watching = watching_cut;
  watching_cut = false;                                   // don't stop a nudge half way
  int m = MEAS_OK;
  float lo, hi;

  ArmQ qa = Current_Arm_Q();
  TomatoSeen ta = t, tb, tc;
  Joint_Limits(0, lo, hi);
  const float s1 = (hi - qa.j1 >= qa.j1 - lo) ? 1.0f : -1.0f;
  if (Probe_J1_Takeup_deg > 0.0f) {                      // J1 is belt driven: take up the slack first
    ArmQ qt = qa;
    qt.j1 += s1 * Probe_J1_Takeup_deg;
    m = Move_And_Measure(qt, ta);
    if (m != MEAS_OK || ta.cut) { t = ta; watching_cut = was_watching; return m; }
    qa = Current_Arm_Q();
  }
  ArmQ qb = qa;
  qb.j1 += s1 * Probe_J1_deg;
  m = Move_And_Measure(qb, tb);
  if (m != MEAS_OK || tb.cut) { t = tb; watching_cut = was_watching; return m; }
  qb = Current_Arm_Q();

  Joint_Limits(2, lo, hi);
  const float wdeg = qb.wrist_us / Wrist_us_Per_Deg;
  const float s3 = (hi - wdeg >= wdeg - lo) ? 1.0f : -1.0f;
  ArmQ qc = qb;
  qc.wrist_us += s3 * Probe_Wrist_deg * Wrist_us_Per_Deg;
  m = Move_And_Measure(qc, tc);
  if (m != MEAS_OK || tc.cut) { t = tc; watching_cut = was_watching; return m; }
  qc = Current_Arm_Q();
  watching_cut = was_watching;
  Serial.printf("    J1 %+.0f deg: tomato moved %+.1f mm sideways, %+.1f mm nearer/further\n", s1 * Probe_J1_deg,
                tb.right_mm - ta.right_mm, tb.dist - ta.dist);
  Serial.printf("    wrist %+.0f us: tomato moved %+.1f mm sideways, %+.1f mm nearer/further\n",
                s3 * Probe_Wrist_deg * Wrist_us_Per_Deg, tc.right_mm - tb.right_mm, tc.dist - tb.dist);

  float best = 1.0e9f, second = 1.0e9f, best_lat = 1.0f, best_wt = 1.0f;
  for (int a = 0; a < 2; a++) {
    const float lat = a ? -1.0f : 1.0f;
    if (Lateral_Sign != 0.0f && lat != Lateral_Sign) continue;
    for (int b = 0; b < 2; b++) {
      const float wt = b ? -1.0f : 1.0f;
      if (Wrist_Turn != 0.0f && wt != Wrist_Turn) continue;
      float tx, ty, r, d, e = 0.0f;
      Tomato_XY(qa, ta, lat, wt, tx, ty);
      Predict_Seen(qb, lat, wt, tx, ty, r, d);
      e += (r - tb.right_mm) * (r - tb.right_mm) + 0.3f * (d - tb.dist) * (d - tb.dist);
      Predict_Seen(qc, lat, wt, tx, ty, r, d);
      e += (r - tc.right_mm) * (r - tc.right_mm) + 0.3f * (d - tc.dist) * (d - tc.dist);
      e = sqrtf(e);
      if (e < best) { second = best; best = e; best_lat = lat; best_wt = wt; }
      else if (e < second) second = e;
    }
  }
  wrist_turn = best_wt;
  image_lat  = best_lat;
  Serial.printf("  found: more wrist us turns the camera %s, picture %s (fits to %.1f mm; next best %.1f mm)\n",
                wrist_turn > 0.0f ? "ANTICLOCKWISE" : "CLOCKWISE", image_lat > 0.0f ? "NOT mirrored" : "MIRRORED", best, second);
  if (second < 1.5f * best)
    Serial.println("  (not a clear answer - if the steering goes wrong, set Wrist_Turn and Lateral_Sign by hand)");
  Serial.printf("  to skip this check next time:  const float Wrist_Turn = %+.0ff;   const float Lateral_Sign = %+.0ff;\n",
                wrist_turn, image_lat);
  t = tc;
  return MEAS_OK;
}

// a camera pose at distance cam_dist from the tomato (tx, ty) pointing straight at it. the heading h0 is tried first, then
// headings either side in 5 degree steps up to Heading_Search_deg, until J1, J2 and the wrist can all reach it
bool Plan_Look(float tx, float ty, float cam_dist, float h0, const ArmQ& from, ArmQ& out, float& h_used) {
  const int n = (int)(Heading_Search_deg / 5.0f);
  for (int k = 0; k <= n; k++) {
    for (int s = 1; s >= -1; s -= 2) {
      if (k == 0 && s < 0) continue;
      const float h = h0 + s * k * 5.0f * DEG_TO_RAD;
      const CamPose c = { tx - cam_dist * cosf(h), ty - cam_dist * sinf(h), h };
      if (Cam_Inverse(c, from, out)) { h_used = h; return true; }
    }
  }
  return false;
}

// moves the camera mm straight back from where it points (negative = forwards). true unless you stopped it
bool Move_Away_From_Tomato(float mm) {
  const ArmQ q = Current_Arm_Q();
  const CamPose c = Cam_Forward(q);
  const float ahead_mm = 200.0f;                                  // a point ahead of the camera to keep pointing at
  ArmQ goal;
  float h_used;
  if (!Plan_Look(c.x + ahead_mm * cosf(c.h), c.y + ahead_mm * sinf(c.h), ahead_mm + mm, c.h, q, goal, h_used)) return true;
  return Move_Arm_Together(goal.j1, goal.j2, goal.wrist_us) || stop_why != STOP_USER;
}

// the pick

// waits for the first camera packet that arrived at least Settle_ms after now (so it shows the arm at rest)
// false if the camera goes quiet or you type something (then stop_why = STOP_USER)
bool Look_After_Settle() {
  stop_why = STOP_NONE;
  const uint32_t want   = millis() + Settle_ms;
  const uint32_t give_up = want + Look_Timeout_ms;
  while (true) {
    Vision_Poll();
    if (vis.ever_seen && (int32_t)(vis.rx_ms - want) >= 0) return true;
    if ((int32_t)(millis() - give_up) >= 0) return false;
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return false; }
  }
}

// holds still for up to ms, waiting for the camera board's cut command
bool Wait_For_Cut(uint32_t ms) {
  const uint32_t end = millis() + ms;
  while ((int32_t)(end - millis()) > 0) {
    Vision_Poll();
    if (Cut_Commanded()) return true;
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return false; }
  }
  return false;
}

// look, move, look, move ... until the camera board sends the cut command (returns STEER_READY), or it gives up
// (STEER_FAILED, why says why), or you press a key (STEER_USER). `approached` adds up the forward moves of the
// whole pick, so Approach_Max_mm holds across retries
enum { STEER_READY = 0, STEER_FAILED = 1, STEER_USER = 2 };

int Steer_To_Cut(uint32_t deadline, float& approached, const char*& why) {
  bool  waited_for_cut = false, rechecked = false, stepped_nearer = false;
  int   lost = 0, wrong_way = 0, stuck = 0, not_nearer = 0, out_of_reach = 0;
  float prev_err = -1.0f, range_before = 0.0f, step_before = 0.0f;
  TomatoSeen t;
  why = "ran out of looks (Pick_Max_Looks)";

  for (int look = 1; look <= Pick_Max_Looks; look++) {
    if ((int32_t)(millis() - deadline) >= 0) { why = "time limit (Pick_Timeout_ms)"; return STEER_FAILED; }
    int m = Measure_Tomato(t);
    if (m == MEAS_USER) return STEER_USER;
    if (m == MEAS_NO_CAMERA) { why = "the camera board stopped sending"; return STEER_FAILED; }
    if (m == MEAS_NOT_FOUND) {
      Serial.printf("  look %d: no tomato in view\n", look);
      stepped_nearer = false;
      if (++lost >= Pick_Lost_Limit) { why = "lost sight of the tomato"; return STEER_FAILED; }
      continue;
    }
    if (t.cut) return STEER_READY;
    lost = 0;

    if (!Directions_Known()) {
      m = Find_Directions(t);
      if (m == MEAS_USER) return STEER_USER;
      if (m == MEAS_NO_CAMERA)   { why = "the camera board stopped sending"; return STEER_FAILED; }
      if (m == MEAS_NOT_FOUND)   { why = "lost sight of the tomato while checking the directions (make Probe_J1_deg / Probe_Wrist_deg smaller)"; return STEER_FAILED; }
      if (m == MEAS_MOVE_FAILED) { why = "a joint touched its switch"; return STEER_FAILED; }
      if (t.cut) return STEER_READY;
    }

    // where the tomato is, seen from above
    const ArmQ    q_now = Current_Arm_Q();
    const CamPose c    = Cam_Forward(q_now);
    float tx, ty;
    Tomato_XY(q_now, t, image_lat, wrist_turn, tx, ty);
    const float range = hypotf(tx - c.x, ty - c.y);

    const float cut_size  = vis.cut_size > 0 ? (float)vis.cut_size : 400.0f;
    const float cut_max   = vis.cut_size_max > vis.cut_size ? (float)vis.cut_size_max : 1.25f * cut_size;
    const float cut_dist  = Distance_From_Size(0.5f * (cut_size + cut_max));   // aim for the middle of the cut window
    // while still far off, hold the blades Approach_Lift_mm above the cut point, so they come in above the fruit:
    // steer as if the fruit were that much higher than it is
    const float lift     = t.dist > Lift_Until_Factor * cut_dist ? Approach_Lift_mm : 0.0f;
    const float right_mm  = t.right_mm;                    // as seen in the picture
    const float down_mm   = t.down_mm - lift;
    const bool  in_window = t.size >= cut_size && t.size <= cut_max;
    Serial.printf("  look %d: %.0f mm %s, %.0f mm %s%s, about %.0f mm away (cuts at about %.0f)%s%s\n", look,
                  fabsf(right_mm), right_mm >= 0.0f ? "right" : "left", fabsf(down_mm), down_mm >= 0.0f ? "low" : "high",
                  lift > 0.0f ? " (of the raised approach line)" : "", t.dist, cut_dist,
                  t.clipped ? "  - runs off the edge of the picture" : "", t.size > cut_max ? "  - TOO CLOSE" : "");

    // moving nearer must bring the tomato nearer. if it doesn't, the arm model is off
    if (stepped_nearer) {
      if (range_before - range < 0.3f * step_before) {
        if (++not_nearer >= 2) {
          why = "moving nearer didn't bring the tomato nearer: check J1_Straight_deg / J2_Straight_deg / J1_Turn / J2_Turn (where command)";
          return STEER_FAILED;
        }
      } else {
        not_nearer = 0;
      }
    }
    stepped_nearer = false;

    const bool centred = fabsf(right_mm) <= Centre_Tol_mm && fabsf(down_mm) <= Centre_Tol_mm;
    if (centred && in_window && !t.clipped) {             // in the cut window by our own measure: hold still for the command
      waited_for_cut = true;
      if (Wait_For_Cut(Cut_Wait_ms)) return STEER_READY;
      if (stop_why == STOP_USER) return STEER_USER;
    }

    // a growing error: the directions found may be wrong. find them again once, then give up
    const float err = hypotf(right_mm, down_mm);
    if (prev_err >= 0.0f && err > 1.3f * prev_err && err > 2.0f * Centre_Tol_mm) {
      if (++wrong_way >= 2) {
        if (rechecked) { why = "the tomato keeps getting further off: check Vertical_Sign, and that the tomato is not swinging"; return STEER_FAILED; }
        Serial.println("  the error keeps growing - checking the directions again");
        wrist_turn = Wrist_Turn;
        image_lat  = Lateral_Sign;
        rechecked = true;
        wrong_way  = 0;
        prev_err   = -1.0f;
        continue;
      }
    } else {
      wrong_way = 0;
    }
    prev_err = err;

    // this look's move: up/down with Z; nearer (or further, if too close) and re-aimed with J1, J2 and the wrist
    const float up = constrain(-Centre_Gain * down_mm, -Max_Z_Step_mm, Max_Z_Step_mm);   // low in the picture = Z down
    float fwd = 0.0f;
    // moving nearer needs the tomato roughly lined up sideways. up/down is corrected by Z at the same time, so it
    // only holds the approach back when the blades are too low (they could hit the fruit); too high is safe
    const bool lined_up = fabsf(right_mm) <= Approach_Centre_mm && down_mm >= -Approach_Centre_mm;
    if (t.size > cut_max)                                  // too close: the blades could be past the stem - back off
      fwd = -constrain(Approach_Gain * (cut_dist - t.dist), Approach_Min_Step_mm, Approach_Max_Step_mm);
    else if (t.clipped)                                   // part of the fruit is out of view: recentre before going closer
      fwd = 0.0f;
    else if (lined_up && t.size < cut_size)                 // lined up (on the raised line while far off): move in
      fwd = constrain(Approach_Gain * (t.dist - cut_dist), Approach_Min_Step_mm, Approach_Max_Step_mm);
    if (approached + fwd > Approach_Max_mm) { why = "went Approach_Max_mm forwards without getting close enough"; return STEER_FAILED; }

    bool moved = false;

    // up / down: the carriage
    if (fabsf(up) >= 0.3f) {
      const float z_now = axes[AX_Z].pos / axes[AX_Z].steps_per_unit;
      const float z_new = constrain(z_now + up, 0.0f, axes[AX_Z].max_units);
      if (fabsf(z_new - z_now) >= 0.1f) {
        Move_Axis_To(axes[AX_Z], z_new);
        if (stop_why == STOP_CUT)  return STEER_READY;
        if (stop_why == STOP_USER) return STEER_USER;
        if (!axes[AX_Z].zeroed)   { why = "Z touched its switch"; return STEER_FAILED; }
        moved = true;
      } else {
        Serial.printf("  Z is at the end of its travel (%.0f mm) - can't go %s\n", z_now, up > 0.0f ? "higher" : "lower");
      }
    }

    // nearer, pointing at the tomato: J1, J2 and the wrist
    if (fabsf(right_mm) > Centre_Tol_mm * 0.5f || fwd != 0.0f) {
      // turn only part of the way towards the line to the tomato each look (Centre_Gain): turning all the way at
      // once overshoots, because the model is never perfect. the next look measures again
      const float h_line = atan2f(ty - c.y, tx - c.x);     // the line from the camera to the tomato
      const float h0    = c.h + Centre_Gain * Wrap_Rad(h_line - c.h);
      ArmQ  goal;
      float h_used;
      bool  ok = Plan_Look(tx, ty, range - fwd, h0, q_now, goal, h_used);
      if (!ok && fwd > 0.0f) {
        ok = Plan_Look(tx, ty, range, h0, q_now, goal, h_used);
        if (ok) Serial.println("    can't get nearer from here (reach or joint limits) - only re-aiming");
        fwd = 0.0f;
        if (++out_of_reach >= 3) {
          why = "the tomato is out of the arm's reach (the arm can't get the camera close enough - the plant needs to be nearer the arm)";
          return STEER_FAILED;
        }
      } else if (ok && fwd > 0.0f) {
        out_of_reach = 0;
      }
      if (ok) {
        const float dq[3] = {goal.j1 - q_now.j1, goal.j2 - q_now.j2, (goal.wrist_us - q_now.wrist_us) / Wrist_us_Per_Deg};
        float biggest = 0.0f;
        for (int i = 0; i < 3; i++) biggest = fmaxf(biggest, fabsf(dq[i]));
        const float f = biggest > Max_Joint_Step_deg ? Max_Joint_Step_deg / biggest : 1.0f;   // part of the way: re-measured next look
        Serial.printf("    move: J1 %+.1f deg, J2 %+.1f deg, wrist %+.0f us  (%.0f mm nearer%s)\n", f * dq[0], f * dq[1],
                      f * dq[2] * Wrist_us_Per_Deg, f * fwd,
                      fabsf(h_used - h0) > 0.01f ? ", coming in at an angle to stay inside the joint limits" : "");
        if (!Move_Arm_Together(q_now.j1 + f * dq[0], q_now.j2 + f * dq[1], q_now.wrist_us + f * dq[2] * Wrist_us_Per_Deg)) {
          if (stop_why == STOP_CUT)  return STEER_READY;
          if (stop_why == STOP_USER) return STEER_USER;
          why = "a joint touched its switch";
          return STEER_FAILED;
        }
        moved = true;
        approached += f * fwd;
        if (fwd > 0.0f) { stepped_nearer = true; range_before = range; step_before = f * fwd; }
      } else {
        Serial.println("    no J1 / J2 / wrist position reaches the tomato from here (joint limits or out of reach)");
      }
    }

    if (moved) stuck = 0;
    else if (++stuck >= 3) {
      why = waited_for_cut ? "lined up and inside the cut window, but no cut command came (is the fruit off the camera board's aim point? re-teach the cut point)"
                         : "can't get any closer from here (edge of the arm's reach or a joint limit)";
      return STEER_FAILED;
    }
  }
  return STEER_FAILED;
}

// the scissors have just closed. did the tomato drop? A cut tomato falls (out of view, or well down the picture);
// a missed one is still hanging in the same place, the same size
enum { VERIFY_GONE = 0, VERIFY_STILL_THERE = 1, VERIFY_UNKNOWN = 2 };

int Verify_Cut(int ex0, int ey0, int size0) {
  Serial.println("  checking for red where the tomato was ...");
  const uint32_t settle_end = millis() + Verify_Settle_ms;     // let it fall, or stop swinging
  while ((int32_t)(settle_end - millis()) > 0) {
    Vision_Poll();
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return VERIFY_UNKNOWN; }
  }
  Vision_Flush();                                              // only judge on frames from now on
  uint32_t last = vis.last_count;
  int frames = 0, still = 0;
  const uint32_t watch_end = millis() + Verify_Watch_ms;
  while ((int32_t)(watch_end - millis()) > 0) {
    Vision_Poll();
    if (vis.last_count != last) {
      last = vis.last_count;
      frames++;
      const bool same = vis.found && abs(vis.ex - ex0) <= Verify_Move_Permille && abs(vis.ey - ey0) <= Verify_Move_Permille &&
                        vis.size >= 0.7f * size0 && vis.size <= 1.4f * size0;
      if (same) still++;
    }
    if (Serial.available() && Stop_Requested()) { stop_why = STOP_USER; return VERIFY_UNKNOWN; }
  }
  if (frames < 2) { Serial.println("  (no camera frames to check with)"); return VERIFY_UNKNOWN; }
  Serial.printf("  tomato still in the same place in %d of %d frames\n", still, frames);
  return (still * 2 > frames) ? VERIFY_STILL_THERE : VERIFY_GONE;
}

// called with the arm stopped and a tomato in view. opens the scissors, steers onto the tomato, moves up to it,
// closes the scissors on the camera board's cut command, checks the tomato dropped (and if not opens, backs off
// and tries again, up to Cut_Retries times), then backs out. the scan then returns to where it stopped
int Pick_Tomato() {
  watching = false;
  watching_cut = false;
  Serial.printf("  PICK: tomato at ex %d, ey %d, size %d (about %.0f mm away)\n", vis.ex, vis.ey, vis.size,
                Distance_From_Size(vis.size));

  // 1. tomato found: open the scissors
  if (Servos_On && pca_found) {
    Serial.println("  opening the scissors");
    if (!Move_Servo_To(S_GRIP, servos[S_GRIP].min_us)) return PICK_ABORT;    // only a key press can stop this
  }

  const Pose    start_pose = Current_Pose();
  float approached = 0.0f;
  const char* why = "";
  int result = PICK_MISSED;

  for (int attempt = 1; attempt <= 1 + Cut_Retries; attempt++) {
    if (attempt > 1) Serial.printf("  CUT ATTEMPT %d of %d\n", attempt, 1 + Cut_Retries);

    // 2. line up on the stem until the camera board says cut
    watching_cut = true;
    speed_scale = Pick_Speed_Scale;
    const int s = Steer_To_Cut(millis() + Pick_Timeout_ms, approached, why);
    watching_cut = false;
    speed_scale = 1.0f;
    if (s == STEER_USER) { Serial.println("  PICK stopped by you - the arm stays where it is"); return PICK_ABORT; }
    if (s == STEER_FAILED) { Serial.printf("  no cut: %s\n", why); break; }

    // 3. cut
    if (!(Cut_Enabled && Servos_On && pca_found)) {
      Serial.println("  CUT command from the camera board (Cut_Enabled = false: scissors stay open, nothing to check)");
      result = PICK_CUT;
      break;
    }
    // lined up: remember how the tomato looks from here, to compare with after the cut
    const int ex0 = vis.ex, ey0 = vis.ey, size0 = max(vis.size, 1);
    speed_scale = Pick_Speed_Scale;
    if (Cut_Push_mm > 0.0f) {                             // the blades onto the stem (blind: too close for the camera)
      Serial.printf("  CUT command from the camera board - pushing %.0f mm in, blades onto the stem\n", Cut_Push_mm);
      if (!Move_Away_From_Tomato(-Cut_Push_mm)) { speed_scale = 1.0f; Serial.println("  PICK stopped by you"); return PICK_ABORT; }
    }
    Serial.println("  closing the scissors");
    Move_Servo_To(S_GRIP, Grip_Closed_us);
    delay(Cut_Hold_ms);
    Serial.println("  releasing the scissors");
    Move_Servo_To(S_GRIP, servos[S_GRIP].min_us);
    if (Cut_Push_mm > 0.0f) {                             // back to the lined-up spot, where the camera sees properly
      Serial.printf("  backing out %.0f mm to check\n", Cut_Push_mm);
      if (!Move_Away_From_Tomato(Cut_Push_mm)) { speed_scale = 1.0f; Serial.println("  PICK stopped by you"); return PICK_ABORT; }
    }
    speed_scale = 1.0f;

    // 4. is there still red where the tomato was?
    const int v = Verify_Cut(ex0, ey0, size0);
    if (stop_why == STOP_USER) { Serial.println("  PICK stopped by you - the arm stays where it is"); return PICK_ABORT; }
    if (v == VERIFY_GONE)    { Serial.println("  CUT CONFIRMED - the tomato has dropped"); result = PICK_CUT; break; }
    if (v == VERIFY_UNKNOWN) { Serial.println("  could not check the cut - counting it as done"); result = PICK_CUT; break; }

    // still there
    if (attempt > Cut_Retries) {
      Serial.printf("  still not cut after %d attempts - leaving this tomato and carrying on\n", attempt);
      result = PICK_GAVE_UP;
      break;
    }
    Serial.println("  red is still there - lining up and cutting again");
    Vision_Flush();                                         // line up again on fresh frames only
  }

  // 5. back out: pull away from the plant first, then J1, J2 and the wrist back to where the pick started, then Z
  watching_cut = false;
  if (approached > 1.0f && !Move_Away_From_Tomato(fminf(approached, 40.0f))) return PICK_ABORT;
  if (axes[AX_J1].zeroed && axes[AX_J2].zeroed) {
    Serial.println("  backing out to where the pick started");
    if (!Move_Arm_Together(start_pose.j1, start_pose.j2, start_pose.wrist_us) && stop_why == STOP_USER) return PICK_ABORT;
  }
  if (axes[AX_Z].zeroed) Move_Axis_To(axes[AX_Z], start_pose.z);
  if (stop_why == STOP_USER) return PICK_ABORT;
  if (Servos_On && pca_found && servos[S_GRIP].us != Grip_Closed_us) Move_Servo_To(S_GRIP, Grip_Closed_us);  // carried closed
  return result;
}

void Describe_Waypoint(int k) {
  const Pose p = Waypoint_Pose(k);
  Serial.printf("[%d/%d] height %d of %d (%.0f mm), checking %s for %lu s\n", k + 1, Num_Waypoints, Level_Of(k) + 1,
                Num_Levels, p.z, views[View_Of(k)].name, (unsigned long)(Dwell_ms / 1000));
}

// J1, J2 and the wrist to their centres (Z stays where it is)
bool Centre_Arm() {
  return Move_Arm_Together(0.5f * axes[AX_J1].max_units, 0.5f * axes[AX_J2].max_units, Centre_Of(servos[S_WRIST]));
}

// end of a pass: every joint to its centre and the scissors closed, then the carriage right down to the base
bool Return_To_Base() {
  Serial.println("Back to the base: joints centred, then Z down to zero");
  watching = false;
  if (Servos_On && pca_found && !Move_Servo_To(S_GRIP, Centre_Of(servos[S_GRIP]))) return false;
  if (!Centre_Arm()) return false;
  return Move_Axis_To(axes[AX_Z], 0.0f);
}

// every view and height must be inside the limits, and everything must be zeroed
bool Scan_Ready() {
  for (int i = 0; i < Num_Axes; i++)
    if (!axes[i].zeroed) { Serial.printf("Can't scan: %s is not zeroed (type zero)\n", axes[i].label); return false; }
  for (int l = 0; l < Num_Levels; l++)
    if (Scan_Levels_mm[l] < 0.0f || Scan_Levels_mm[l] > axes[AX_Z].max_units) {
      Serial.printf("Can't scan: height %.0f mm is outside 0 - %.0f mm (Scan_Levels_mm)\n", Scan_Levels_mm[l], axes[AX_Z].max_units);
      return false;
    }
  for (int v = 0; v < Num_Views; v++) {
    const View& w = views[v];
    if (w.j1 < 0.0f || w.j1 > axes[AX_J1].max_units || w.j2 < 0.0f || w.j2 > axes[AX_J2].max_units ||
        w.wrist_us < servos[0].min_us || w.wrist_us > servos[0].max_us) {
      Serial.printf("Can't scan: view \"%s\" is outside the limits (J1 0-%.0f, J2 0-%.0f, wrist %.0f-%.0f)\n", w.name,
                    axes[AX_J1].max_units, axes[AX_J2].max_units, servos[0].min_us, servos[0].max_us);
      return false;
    }
  }
  return true;
}

// runs the scan from scan_idx until it finishes (Scan_Loop = false) or you pause it
void Run_Scan() {
  if (!Scan_Ready()) return;
  scanning = true;
  Serial.printf("\nSCANNING: %d heights x %d views. Type t = pretend tomato, any other key = pause.\n", Num_Levels, Num_Views);
  if (Camera_On) {                                    // give the camera link a moment to find the camera board
    const uint32_t until = millis() + Link_Wait_ms;
    while (!Vision_Fresh() && (int32_t)(until - millis()) > 0) Vision_Poll();
    if (!Vision_Fresh()) Serial.println("  (no packets from the camera board yet - it keeps searching; meanwhile only t finds tomatoes)");
  }
  Vision_Flush();
  int picks_here = 0;

  while (true) {
    if (scan_idx >= Num_Waypoints) {
      Serial.printf("PASS COMPLETE - %d picked so far\n", picked_count);
      scan_idx = 0;
      if (!Return_To_Base()) {
        Serial.println("SCAN PAUSED on the way back to the base. Type scan to carry on.");
        scanning = false;
        return;
      }
      if (!Scan_Loop) { Serial.println("SCAN COMPLETE. Type scan to go again."); scanning = false; return; }
      Serial.printf("Starting the next pass in %lu s (any key = pause)\n", (unsigned long)(Pass_Pause_ms / 1000));
      if (!Dwell_Quiet(Pass_Pause_ms)) {
        Serial.println("SCAN PAUSED at the base. Type scan to carry on.");
        scanning = false;
        return;
      }
      Vision_Flush();
    }

    // both sides done at this height: centre the arm before moving up to the next one
    if (scan_idx % Num_Views == 0 && Level_Of(scan_idx) > 0 &&
        fabsf(axes[AX_Z].pos / axes[AX_Z].steps_per_unit - Scan_Levels_mm[Level_Of(scan_idx)]) > 0.5f) {
      Serial.printf("Height %d done - centring the arm, then up to height %d\n", Level_Of(scan_idx), Level_Of(scan_idx) + 1);
      watching = false;
      if (!Centre_Arm()) {
        Serial.println("SCAN PAUSED. Type scan to carry on.");
        scanning = false;
        return;
      }
    }

    // head for the waypoint, then stop and look
    Describe_Waypoint(scan_idx);
    watching = Watch_While_Moving;
    bool ok = Go_To_Pose(Waypoint_Pose(scan_idx));
    if (ok) { watching = true; ok = Dwell(Dwell_ms); }
    watching = false;
    if (ok) { scan_idx++; picks_here = 0; continue; }

    if (stop_why == STOP_USER) {
      Serial.printf("SCAN PAUSED at step %d. Type scan to carry on from here, scan restart to start again.\n", scan_idx + 1);
      scanning = false;
      return;
    }

    // a tomato interrupted the scan
    const Pose stopped_at = Current_Pose();
    Serial.printf("TOMATO SPOTTED at Z %.0f mm, J1 %.1f, J2 %.1f deg\n", stopped_at.z, stopped_at.j1, stopped_at.j2);
    const bool real = Confirm_Tomato();
    sim_tomato = false;
    if (!real) continue;                                  // false alarm: carry on to the same waypoint
    if (picks_here >= Max_Picks_Per_View) {
      Serial.printf("  already picked %d here - moving on so it doesn't get stuck\n", picks_here);
      ignore_until_ms = millis() + False_Alarm_Holdoff_ms;
      scan_idx++; picks_here = 0;
      continue;
    }
    picks_here++;
    const int result = Pick_Tomato();
    Vision_Flush();                                        // forget anything the camera sent during the pick
    sim_tomato = false;
    if (result == PICK_ABORT) { Serial.println("Pick stopped - scan paused. Type scan to carry on."); scanning = false; return; }
    if (result == PICK_CUT) picked_count++;
    if (result == PICK_GAVE_UP) picks_here = Max_Picks_Per_View;   // seen again from this view = move on, don't retry it
    ignore_until_ms = millis() + After_Pick_Ignore_ms;

    // back to exactly where it was stopped (not watching, so it isn't distracted on the way), then carry on
    Serial.println("  returning to where it left off");
    if (!Go_To_Pose(stopped_at)) {
      Serial.println("SCAN PAUSED on the way back. Type scan to carry on.");
      scanning = false;
      return;
    }
    Vision_Flush();                                        // start looking afresh from here
  }
}

// shows what the camera board is sending until you type something
void Watch_Camera() {
  if (!Camera_On) { Serial.println("Camera_On is false"); return; }
  Serial.println("CAMERA - send any character to stop.");
  Stop_Requested();
  uint32_t last_print = 0, last_count = vis.last_count;
  while (!(Serial.available() && Stop_Requested())) {
    Vision_Poll();
    if (millis() - last_print >= 500) {
      last_print = millis();
      const int rate = (int)((vis.last_count - last_count) * 2);    // packets per second
      last_count = vis.last_count;
      if (!Vision_Fresh())
        Serial.printf("  no packets (listening on channel %d). Camera board on? ESPNOW_Enabled true? Link_ID %d in both?\n",
                      link_channel, Link_ID);
      else if (vis.found)
        Serial.printf("  TOMATO  ex %5d  ey %5d  size %4d (cuts at %d-%d)  about %3.0f mm away%s%s   [ch %d, %d packets/s]\n",
                      vis.ex, vis.ey, vis.size, vis.cut_size, vis.cut_size_max, Distance_From_Size(vis.size),
                      vis.clipped ? "  OFF EDGE" : "", vis.cut ? "  CUT" : "", link_channel, rate);
      else
        Serial.printf("  nothing ripe in view   [ch %d, %d packets/s]\n", link_channel, rate);
    }
  }
}

// prints every change of every limit switch until you type something
void Watch_Switches() {
  Serial.println("WATCHING THE LIMIT SWITCHES - press each one (or move the joint onto it). Send any character to stop.");
  bool last[Num_Axes];
  for (int i = 0; i < Num_Axes; i++) {
    last[i] = Limit_Raw(axes[i]);
    Serial.printf("  %-13s (D%d) %s\n", axes[i].label, axes[i].limit_pin, last[i] ? "PRESSED" : "released");
  }
  Stop_Requested();
  while (!(Serial.available() && Stop_Requested())) {
    for (int i = 0; i < Num_Axes; i++) {
      const bool now = Limit_Raw(axes[i]);
      if (now != last[i]) {
        last[i] = now;
        Serial.printf("  %-13s (D%d) %s\n", axes[i].label, axes[i].limit_pin, now ? "PRESSED" : "released");
      }
    }
    delay(5);
  }
  Serial.println("Stopped watching.");
}

// commands

void Print_Help() {
  Serial.println("Commands:  scan | scan restart | pick | camera | go VIEW | view VIEW | views");
  Serial.println("           zero | zero z|j1|j2|wrist|grip|servos | center | center PART");
  Serial.println("           switches | where | straight | set straight | back MM | forward MM | help");
  Serial.println("  move:    z MM | j1 DEG | j2 DEG | wrist US | grip US   (relative)   or   PART to VALUE");
  Serial.println("  limits:  max z|j1|j2|wrist|grip | min wrist|grip | limits");
  Serial.println("Send any character while something is moving to stop it.");
}

void Print_Where() {
  if (Steppers_On) {
    for (int i = 0; i < Num_Axes; i++) {
      const Axis& a = axes[i];
      if (a.zeroed)
        Serial.printf("  %-13s zeroed, at %7.2f %-3s  max %7.2f %-3s  switch %s\n", a.label, a.pos / a.steps_per_unit,
                      a.unit, a.max_units, a.unit, Limit_Raw(a) ? "PRESSED" : "released");
      else
        Serial.printf("  %-13s %-38s switch %s\n", a.label, a.enabled ? "NOT zeroed" : "off in the settings",
                      Limit_Raw(a) ? "PRESSED" : "released");
    }
  } else {
    Serial.println("  steppers: turned off in the settings (Steppers_On = false)");
  }
  if (!Servos_On)      Serial.println("  servos:   turned off in the settings (Servos_On = false)");
  else if (!pca_found)  Serial.println("  servos:   PCA9685 not found");
  else {
    for (int i = 0; i < Num_Servos; i++)
      Serial.printf("  %-13s %-10s at %4.0f us   limits %4.0f-%4.0f us\n", servos[i].label,
                    servos[i].zeroed ? "zeroed," : "NOT zeroed", servos[i].us, servos[i].min_us, servos[i].max_us);
  }
  if (axes[AX_J1].zeroed && axes[AX_J2].zeroed) {
    const CamPose c = Cam_Forward(Current_Arm_Q());
    Serial.printf("  camera        %.0f mm ahead of / %.0f mm left of joint 1, pointing %.0f deg (0 = straight ahead, +90 = left, -90 = right)\n",
                  c.x, c.y, c.h * RAD_TO_DEG);
  }
  if (Camera_On) Serial.printf("  camera link   %s (channel %d)\n", link_locked ? "receiving" : "searching", link_channel);
}

void Run_Command(const char* text) {
  char cmd[12] = "", arg1[16] = "", arg2[16] = "";
  const int n = sscanf(text, "%11s %15s %15s", cmd, arg1, arg2);
  if (n < 1) return;

  // moving one part: "j1 15" (relative) or "j1 to 90" (absolute). same for z, j2, wrist, grip
  const int m_ax = Find_Axis(cmd), m_sv = Find_Servo(cmd);
  if (m_ax >= 0 || m_sv >= 0) {
    if (m_ax >= 0 && !Steppers_On) { Serial.println("steppers are turned off in the settings (Steppers_On = false)"); return; }
    if (m_sv >= 0 && !Servos_On)   { Serial.println("servos are turned off in the settings (Servos_On = false)");     return; }
    float v;
    const bool absolute = (n == 3 && !strcmp(arg1, "to") && Parse_Float(arg2, v));
    const bool relative = (n == 2 && Parse_Float(arg1, v));
    if (!absolute && !relative) {
      Serial.printf("usage: %s N  (move by N %s)   or   %s to N\n", cmd, m_ax >= 0 ? axes[m_ax].unit : "us", cmd);
      return;
    }
    if (m_ax >= 0) {
      Axis& a = axes[m_ax];
      Move_Axis_To(a, absolute ? v : a.pos / a.steps_per_unit + v);
    } else {
      Move_Servo_To(m_sv, absolute ? v : servos[m_sv].us + v);
    }
    return;
  }

  if (!strcmp(cmd, "zero")) {
    if (n == 1) { Zero_All(); return; }
    if (!strcmp(arg1, "servos")) {
      for (int k = 0; k < Num_Parts; k++)
        if (Part_Sequence[k] >= P_WRIST && !Do_Part(Part_Sequence[k])) break;
      return;
    }
    const int ax = Find_Axis(arg1), sv = Find_Servo(arg1);
    if (ax >= 0)      Do_Part(ax);
    else if (sv >= 0) Do_Part(P_WRIST + sv);
    else Serial.println("usage: zero   or   zero z|j1|j2|wrist|grip|servos");
  }
  else if (!strcmp(cmd, "max") && n == 2) Set_Limit(true, arg1);
  else if (!strcmp(cmd, "min") && n == 2) Set_Limit(false, arg1);
  else if (!strcmp(cmd, "limits")) Print_Limits();
  else if (!strcmp(cmd, "center") || !strcmp(cmd, "centre")) {
    if (n == 1) { Center_All(); Print_Where(); return; }
    const int ca = Find_Axis(arg1), cs = Find_Servo(arg1);
    if (ca >= 0 && Steppers_On)    Move_Axis_To(axes[ca], 0.5f * axes[ca].max_units);
    else if (cs >= 0 && Servos_On) Move_Servo_To(cs, Centre_Of(servos[cs]));
    else Serial.println("usage: center   or   center z|j1|j2|wrist|grip");
  }
  else if (!strcmp(cmd, "scan")) {
    if (n == 2 && !strcmp(arg1, "restart")) scan_idx = 0;
    else if (n == 2) { Serial.println("usage: scan   or   scan restart"); return; }
    Run_Scan();
  }
  else if (!strcmp(cmd, "pick")) {                         // track, approach and cut from where the arm is now
    if (!All_Zeroed()) { Serial.println("zero the arm first"); return; }
    Vision_Poll();
    if (!Vision_Fresh()) { Serial.println("no packets from the camera board - type camera to check the link"); return; }
    if (!vis.found) Serial.println("the camera sees no tomato right now - trying anyway (it gives up after a few looks)");
    const int r = Pick_Tomato();
    Vision_Flush();
    Serial.printf("pick result: %s\n", r == PICK_CUT ? "CUT" : r == PICK_MISSED ? "no cut" :
                                       r == PICK_GAVE_UP ? "tried, but the tomato is still there" : "stopped");
  }
  else if (!strcmp(cmd, "camera")) Watch_Camera();
  else if (!strcmp(cmd, "views")) Print_Views();
  else if (!strcmp(cmd, "view") && n == 2) {               // record the arm's current pose as a view
    const int v = Find_View(arg1);
    if (v < 0) { Serial.print("no view called that. Views:"); for (int k = 0; k < Num_Views; k++) Serial.printf(" %s", views[k].name); Serial.println(); return; }
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    views[v].j1 = axes[AX_J1].pos / axes[AX_J1].steps_per_unit;
    views[v].j2 = axes[AX_J2].pos / axes[AX_J2].steps_per_unit;
    views[v].wrist_us = servos[0].us;
    Serial.printf("view %s = J1 %.1f, J2 %.1f deg, wrist %.0f us (type views to print all of them for pasting)\n",
                  views[v].name, views[v].j1, views[v].j2, views[v].wrist_us);
  }
  else if (!strcmp(cmd, "go") && n == 2) {                 // move J1, J2, wrist to a view at the current height
    const int v = Find_View(arg1);
    if (v < 0) { Serial.println("usage: go left   (or any view name)"); return; }
    Move_Arm_Together(views[v].j1, views[v].j2, views[v].wrist_us);
  }
  else if ((!strcmp(cmd, "back") || !strcmp(cmd, "forward")) && n == 2) {   // camera straight back / forward, mm
    float mm;
    if (!Parse_Float(arg1, mm)) { Serial.println("usage: back 25   or   forward 25   (mm)"); return; }
    if (!All_Zeroed()) { Serial.println("zero the arm first"); return; }
    Move_Away_From_Tomato(!strcmp(cmd, "back") ? mm : -mm);
    Print_Where();
  }
  else if (!strcmp(cmd, "straight")) {                     // where the arm model thinks "dead straight out" is
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    Serial.println("Moving to what the model calls STRAIGHT: link 1, link 2 and the camera in one straight line, pointing");
    Serial.println("straight out from the lead screw. Look from above. If it isn't dead straight, jog j1 / j2 / wrist until");
    Serial.println("it is, then type  set straight.");
    Move_Arm_Together(j1Straight, j2Straight, wrist_straight_us);
  }
  else if (!strcmp(cmd, "set") && n == 2 && !strcmp(arg1, "straight")) {
    if (!axes[AX_J1].zeroed || !axes[AX_J2].zeroed) { Serial.println("zero the arm first"); return; }
    j1Straight      = axes[AX_J1].pos / axes[AX_J1].steps_per_unit;
    j2Straight      = axes[AX_J2].pos / axes[AX_J2].steps_per_unit;
    wrist_straight_us = servos[S_WRIST].us;
    Serial.println("STRAIGHT SET (used from now on). Paste these over the matching lines in the settings to keep it:");
    Serial.printf("const float J1_Straight_deg   = %.1ff;\n", j1Straight);
    Serial.printf("const float J2_Straight_deg   = %.1ff;\n", j2Straight);
    Serial.printf("const float Wrist_Straight_us = %.0ff;\n", wrist_straight_us);
  }
  else if (!strcmp(cmd, "switches")) Watch_Switches();
  else if (!strcmp(cmd, "where")) Print_Where();
  else Print_Help();
}

// collects one typed line. works with any "line ending" setting in the Serial Monitor
bool Read_Line() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    last_char_ms = millis();
    if (c == '\r' || c == '\n') {
      if (line_len > 0) { line[line_len] = 0; line_len = 0; return true; }
    } else if (line_len < sizeof(line) - 1) {
      line[line_len++] = (char)tolower(c);
    }
  }
  if (line_len > 0 && millis() - last_char_ms > 100) { line[line_len] = 0; line_len = 0; return true; }
  return false;
}

// setup / loop

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nHarvester: zero, scan, track and cut (wireless camera, no stepper library)");
  for (int v = 0; v < Num_Views; v++) views[v] = Scan_Views[v];

  for (int i = 0; i < Num_Axes; i++) {
    Axis& a = axes[i];
    if (Steppers_On) {
      pinMode(a.step_pin, OUTPUT);
      pinMode(a.dir_pin, OUTPUT);
      digitalWrite(a.step_pin, LOW);
      digitalWrite(a.dir_pin, LOW);
    }
    pinMode(a.limit_pin, INPUT_PULLUP);
  }

  if (Servos_On) {
    Wire.begin(SDA_Pin, SCL_Pin);
    Wire.beginTransmission(PCA_Addr);
    pca_found = (Wire.endTransmission() == 0);
    if (pca_found) {
      pwm.begin();
      pwm.setPWMFreq(50);        // same setup as the calibration sketch, so the microsecond values match
      delay(10);
    }
  }

  uint8_t listed = 0;            // every part must appear in Part_Sequence exactly once
  for (int k = 0; k < Num_Parts; k++) listed |= (uint8_t)(1 << Part_Sequence[k]);
  if (listed != 0x1F) {
    Serial.println("!! Part_Sequence must list P_WRIST, P_GRIP, AX_J2, AX_J1 and AX_Z exactly once each. Nothing will move.");
    while (true) delay(1000);
  }

  Link_Start();                   // starts listening now, so the camera board is found during the zeroing

  if (Steppers_On) {
    Serial.printf("Microstepping %d = %.0f steps per motor turn. Search speeds:\n", Microsteps, Steps_Per_Motor_Rev);
    for (int i = 0; i < Num_Axes; i++) {
      const Axis& a = axes[i];
      const float rate = a.fast * a.steps_per_unit;
      const long  give = To_Steps(a, a.range * Search_Margin);
      Serial.printf("  %-13s %.0f %s/s = %.0f steps/s, gives up after %.0f %s (about %.0f s)\n",
                    a.label, a.fast, a.unit, rate, give / a.steps_per_unit, a.unit, give / rate);
    }
  }
  Serial.printf("Starting in %lu s - keep a hand near the motor power switch.\n", (unsigned long)(Start_Delay_ms / 1000));
  const uint32_t start_at = millis() + Start_Delay_ms;
  while ((int32_t)(start_at - millis()) > 0) { Vision_Poll(); delay(5); }   // prints when the camera board is found
  Stop_Requested();               // ignore anything typed during the pause

  Zero_All();
  Print_Help();
  if (Scan_After_Zero && All_Zeroed()) Run_Scan();
}

void loop() {
  Vision_Poll();                  // keeps the link messages coming while idle
  if (Read_Line()) Run_Command(line);
}