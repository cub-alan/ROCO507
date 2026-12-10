

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// STEPPERS_ON = false: the STEP/DIR pins are left alone (inputs) and the stepper commands say they're off.
// Use it to test the servos with the motor supply switched off.
const bool STEPPERS_ON = true;
const bool SERVOS_ON   = true;

const uint8_t PIN_Z_STEP  = 19, PIN_Z_DIR  = 18;   // driver 1: lead screw
const uint8_t PIN_J1_STEP = 27, PIN_J1_DIR = 26;   // driver 2: SCARA joint 1
const uint8_t PIN_J2_STEP = 4,  PIN_J2_DIR = 2;    // driver 3: SCARA joint 2

const uint8_t PIN_LIM_Z  = 14;   // switch 1: base
const uint8_t PIN_LIM_J1 = 12;   // switch 2: anticlockwise end of J1
const uint8_t PIN_LIM_J2 = 13;   // switch 3: clockwise end of J2
const uint8_t LIMIT_PRESSED_LEVEL = LOW;   // pin --- switch --- GND with the internal pull-up
const bool    LIMIT_STOP = true;           // false = ignore the switches completely

const int   MICROSTEPS         = 1;        // must match DRV8825 M0-M2 wiring (all unwired = 1). 8 or 16 = quiet
const float FULL_STEPS_PER_REV = 200.0f;   // 1.8 degree motors
const float Z_LEAD_MM          = 8.0f;
const float J1_GEAR_RATIO      = 60.0f / 20.0f;
const float J2_GEAR_RATIO      = 1.0f;
const float Z_TRAVEL_MM = 270.0f, J1_TRAVEL_DEG = 180.0f, J2_TRAVEL_DEG = 180.0f;

// Positive steps should move AWAY from the limit switch. Same values as harvester_zero.
const bool Z_DIR_INVERT = false, J1_DIR_INVERT = false, J2_DIR_INVERT = true;

// The speed / accel commands change them live, and those take driver steps (what the sketch prints).
// Stepper noise depends on speed: if Z is loud at one speed, try a little faster or slower.
const float Z_MAX_SPEED  = 300.0f;   // 12 mm/s
const float J1_MAX_SPEED = 100.0f;   // 60 deg/s of joint
const float J2_MAX_SPEED = 40.0f;    // 72 deg/s of joint
const float START_SPEED  = 40.0f;    // every move starts and ends at this speed
const float DEFAULT_ACCEL = 200.0f;  // full steps/s per second, for the ramp up and down

const uint32_t STEP_PULSE_US = 5;    // STEP high time (DRV8825 needs at least 1.9 us)
const uint32_t DIR_SETUP_US  = 20;   // wait after changing DIR before the first step (needs 0.65 us)

const uint8_t PIN_SDA = 21, PIN_SCL = 22;
const uint8_t PCA_ADDR = 0x40;
const uint8_t CH_WRIST = 0, CH_GRIP = 1;
const float SERVO_MIN_US     = 750.0f;    // MG996R 0 deg
const float SERVO_MAX_US     = 2250.0f;   // MG996R 180 deg (wrist only)
const float GRIP_CLOSED_US   = 1800.0f;   // scissors fully closed = the scissors' hard limit. Never exceeded.
const float WRIST_ZERO_US    = 1500.0f;   // 90 deg = straight ahead
const float GRIP_ZERO_US     = 1500.0f;   // open
const float SERVO_SPEED_US_S = 750.0f;    // ramp speed, about 90 deg per second

const float STEPS_PER_MOTOR_REV = FULL_STEPS_PER_REV * MICROSTEPS;

struct Axis {
  const char* name;       // what you type
  const char* unit;
  uint8_t     stepPin, dirPin, limitPin;
  bool        dirInvert;
  float       stepsPerUnit;
  long        maxMoveSteps;   // one move may not be bigger than the full travel
  float       maxSpeed;       // steps/s
  long        position;       // steps since reset
};

const int NUM_AXES = 3;
Axis axes[NUM_AXES] = {
  {"z",  "mm",  PIN_Z_STEP,  PIN_Z_DIR,  PIN_LIM_Z,  Z_DIR_INVERT,  STEPS_PER_MOTOR_REV / Z_LEAD_MM,              0, Z_MAX_SPEED  * MICROSTEPS, 0},
  {"j1", "deg", PIN_J1_STEP, PIN_J1_DIR, PIN_LIM_J1, J1_DIR_INVERT, STEPS_PER_MOTOR_REV * J1_GEAR_RATIO / 360.0f, 0, J1_MAX_SPEED * MICROSTEPS, 0},
  {"j2", "deg", PIN_J2_STEP, PIN_J2_DIR, PIN_LIM_J2, J2_DIR_INVERT, STEPS_PER_MOTOR_REV * J2_GEAR_RATIO / 360.0f, 0, J2_MAX_SPEED * MICROSTEPS, 0},
};
const float TRAVEL[NUM_AXES] = {Z_TRAVEL_MM, J1_TRAVEL_DEG, J2_TRAVEL_DEG};

float accel = DEFAULT_ACCEL * MICROSTEPS;            // driver steps/s per s
const float startSpeed = START_SPEED * MICROSTEPS;  // driver steps/s

Adafruit_PWMServoDriver pwm(PCA_ADDR);
bool pcaFound = false;

struct ServoCh {
  const char* name;       // what you type
  uint8_t     ch;
  float       minUs, maxUs, zeroUs;
  float       us;         // last position sent
};

const int NUM_SERVOS = 2;
ServoCh servos[NUM_SERVOS] = {
  {"wrist", CH_WRIST, SERVO_MIN_US, SERVO_MAX_US,   WRIST_ZERO_US, WRIST_ZERO_US},
  {"grip",  CH_GRIP,  SERVO_MIN_US, GRIP_CLOSED_US, GRIP_ZERO_US,  GRIP_ZERO_US},
};

char     line[64];
uint8_t  lineLen = 0;
uint32_t lastCharMs = 0;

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

// Reads a whole number. Returns false if the text is not one (e.g. "abc" or "12x").
bool parseLong(const char* s, long& out) {
  char* end;
  out = strtol(s, &end, 10);
  return end != s && *end == 0;
}

bool parseFloat(const char* s, float& out) {
  char* end;
  out = strtof(s, &end);
  return end != s && *end == 0;
}

// Moves one axis a number of steps (sign = direction) with a ramp up and down.
// Blocks until done. Stops early on a limit switch or when you type something.
void moveSteps(int ax, long steps) {
  Axis& a = axes[ax];
  if (steps == 0) return;

  const bool positive = steps > 0;
  const bool dirHigh  = (positive != a.dirInvert);
  long total = labs(steps);

  const bool startedOnSwitch = LIMIT_STOP && limitHit(a);
  if (startedOnSwitch)
    Serial.printf("  note: %s's switch is already pressed - ignoring it for this move\n", a.name);

  digitalWrite(a.dirPin, dirHigh ? HIGH : LOW);
  delayMicroseconds(DIR_SETUP_US);

  const float vMax = a.maxSpeed;
  const float v0   = fminf(startSpeed, vMax);
  const char* why  = nullptr;
  bool slowingForStop = false;
  long done = 0;
  const uint32_t t0 = millis();
  uint32_t nextStep = micros();

  for (long i = 0; i < total; i++) {
    // Speed for this step: rising from v0 at the start, falling back to v0 at the end, capped at vMax.
    const float vUp   = sqrtf(v0 * v0 + 2.0f * accel * (float)i);
    const float vDown = sqrtf(v0 * v0 + 2.0f * accel * (float)(total - 1 - i));
    const float v     = fminf(vMax, fminf(vUp, vDown));

    while ((int32_t)(micros() - nextStep) < 0) { }      // wait for this step's time

    digitalWrite(a.stepPin, HIGH);
    delayMicroseconds(STEP_PULSE_US);
    digitalWrite(a.stepPin, LOW);
    done++;
    nextStep += (uint32_t)(1000000.0f / v);

    if (LIMIT_STOP && !startedOnSwitch && limitHit(a)) {   // hard stop, straight away
      why = "limit switch pressed";
      break;
    }
    if (!slowingForStop && Serial.available() && stopRequested()) {
      // Shorten the move so the ramp-down starts now.
      const long stopIn = (long)((v * v - v0 * v0) / (2.0f * accel));
      if (i + 1 + stopIn < total) total = i + 1 + stopIn;
      slowingForStop = true;
      why = "stopped by you";
    }
  }

  a.position += positive ? done : -done;
  const float secs = (millis() - t0) / 1000.0f;
  Serial.printf("  %s moved %ld of %ld steps (%.2f %s) in %.2f s, DIR pin %s\n",
                a.name, positive ? done : -done, steps, (positive ? done : -done) / a.stepsPerUnit,
                a.unit, secs, dirHigh ? "HIGH" : "LOW");
  if (why) Serial.printf("  %s\n", why);
  Serial.printf("  %s position now %ld steps (%.2f %s from where it was at reset)\n",
                a.name, a.position, a.position / a.stepsPerUnit, a.unit);
  stopRequested();      // throw away anything typed during the move
}

// Holds STEP and DIR at fixed levels for a few seconds each, so you can check with a multimeter that the
// signals actually reach the DRV8825. Measure AT THE DRIVER'S PINS, black probe on the driver's GND.
void checkPins(int ax) {
  const Axis& a = axes[ax];
  const uint32_t HOLD_MS = 4000;
  Serial.printf("PIN CHECK for %s. Multimeter on DC volts, black probe on the DRV8825's GND pin.\n", a.name);
  Serial.println("Each level is held for 4 s. The motor may click once when STEP goes high - that is fine.");

  digitalWrite(a.dirPin, LOW);
  digitalWrite(a.stepPin, HIGH);
  Serial.printf("  STEP (ESP32 D%d) HIGH  -> red probe on driver STEP: should read about 3.3 V\n", a.stepPin);
  delay(HOLD_MS);
  digitalWrite(a.stepPin, LOW);
  Serial.printf("  STEP (ESP32 D%d) LOW   -> should read about 0 V\n", a.stepPin);
  delay(HOLD_MS);
  digitalWrite(a.dirPin, HIGH);
  Serial.printf("  DIR  (ESP32 D%d) HIGH  -> red probe on driver DIR: should read about 3.3 V\n", a.dirPin);
  delay(HOLD_MS);
  digitalWrite(a.dirPin, LOW);
  Serial.printf("  DIR  (ESP32 D%d) LOW   -> should read about 0 V\n", a.dirPin);
  delay(HOLD_MS);
  Serial.println("  Also check: driver SLEEP and RESET both about 3.3 V, VMOT to GND = your motor supply (8.2-45 V).");
  Serial.println("  If STEP/DIR read 0 V all the time: wrong pin or broken wire. If they read odd/floating values:");
  Serial.println("  the ESP32 GND is not connected to the driver GND.");
  stopRequested();
}

int findServo(const char* name) {
  for (int i = 0; i < NUM_SERVOS; i++) if (!strcmp(name, servos[i].name)) return i;
  return -1;
}

float usToDeg(float us) { return (us - SERVO_MIN_US) * 180.0f / (SERVO_MAX_US - SERVO_MIN_US); }

void writeServo(const ServoCh& s) { pwm.writeMicroseconds(s.ch, (uint16_t)(s.us + 0.5f)); }

bool servoReady() {
  if (pcaFound) return true;
  Serial.printf("No servo output: PCA9685 not found at 0x%02X. Check SDA D%d / SCL D%d, PCA9685 VCC to 3.3 V and GND,\n",
                PCA_ADDR, PIN_SDA, PIN_SCL);
  Serial.println("then press reset. (The I2C scan at start-up lists anything it did find.)");
  return false;
}

// Ramps one servo to a target in microseconds. Clamped to that servo's limits. Stops if you type something.
void moveServo(int si, float target) {
  ServoCh& s = servos[si];
  const float wanted = target;
  target = constrain(target, s.minUs, s.maxUs);
  const float from = s.us;
  const float step = SERVO_SPEED_US_S * 0.02f;          // per 20 ms update
  bool stopped = false;

  while (s.us != target) {
    if (fabsf(target - s.us) <= step) s.us = target;
    else s.us += (target > s.us) ? step : -step;
    writeServo(s);
    delay(20);
    if (Serial.available() && stopRequested()) { stopped = true; break; }
  }

  Serial.printf("  %s %.0f -> %.0f us (%+.0f us, %+.1f deg), now about %.1f deg on channel %d\n",
                s.name, from, s.us, s.us - from, (s.us - from) * 180.0f / (SERVO_MAX_US - SERVO_MIN_US),
                usToDeg(s.us), s.ch);
  if (wanted != target) Serial.printf("  limited: %s stays within %.0f-%.0f us\n", s.name, s.minUs, s.maxUs);
  if (stopped) Serial.println("  stopped by you");
  stopRequested();
}

// Sends both servos straight to their zero pose (no ramp, used at start-up and by the servo command).
void zeroServos() {
  if (!servoReady()) return;
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].us = constrain(servos[i].zeroUs, servos[i].minUs, servos[i].maxUs);
    writeServo(servos[i]);
  }
  Serial.printf("Servos zeroed: wrist (ch %d) %.0f us, scissors (ch %d) %.0f us\n",
                CH_WRIST, servos[0].us, CH_GRIP, servos[1].us);
}

// Lists every I2C device it can see, to help when the PCA9685 isn't found.
void scanI2C() {
  Serial.print("I2C scan:");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", addr); found++; }
  }
  Serial.println(found ? "" : " nothing found (check the wiring and the PCA9685's 3.3 V supply)");
}

void printHelp() {
  Serial.println("Commands:  z N | j1 N | j2 N   (N steps, negative = other way)");
  Serial.println("           speed AXIS N  (steps/s) | accel N  (steps/s per s) | check AXIS");
  Serial.println("           wrist N | grip N   (N us, negative = other way) | wrist to US | grip to US | servo");
  Serial.println("           where | help");
  Serial.println("Send any character during a move to stop it.");
}

void printWhere() {
  if (!STEPPERS_ON) Serial.println("  steppers: turned off in the settings (STEPPERS_ON = false). Limit switches:");
  for (int i = 0; i < NUM_AXES; i++) {
    if (!STEPPERS_ON) {
      Serial.printf("  %-2s  switch %s\n", axes[i].name, limitRaw(axes[i]) ? "PRESSED" : "released");
      continue;
    }
    const Axis& a = axes[i];
    Serial.printf("  %-2s  pos %6ld steps (%8.2f %s)   top speed %4.0f steps/s   max move %ld steps   switch %s\n",
                  a.name, a.position, a.position / a.stepsPerUnit, a.unit, a.maxSpeed, a.maxMoveSteps,
                  limitRaw(a) ? "PRESSED" : "released");
  }
  if (STEPPERS_ON) Serial.printf("  start speed %.0f steps/s, accel %.0f steps/s per s\n", startSpeed, accel);
  if (!SERVOS_ON) {
    Serial.println("  servos: turned off in the settings (SERVOS_ON = false)");
  } else if (pcaFound) {
    for (int i = 0; i < NUM_SERVOS; i++)
      Serial.printf("  %-5s ch %d  %4.0f us (about %5.1f deg)   limits %.0f-%.0f us\n", servos[i].name, servos[i].ch,
                    servos[i].us, usToDeg(servos[i].us), servos[i].minUs, servos[i].maxUs);
  } else {
    Serial.println("  servos: PCA9685 not found");
  }
}

void runCommand(const char* text) {
  char cmd[8] = "", arg1[16] = "", arg2[16] = "";
  const int n = sscanf(text, "%7s %15s %15s", cmd, arg1, arg2);
  if (n < 1) return;

  // Commands for a part that is turned off in the settings.
  const bool stepperCmd = findAxis(cmd) >= 0 || !strcmp(cmd, "speed") || !strcmp(cmd, "accel") || !strcmp(cmd, "check");
  const bool servoCmd   = findServo(cmd) >= 0 || !strcmp(cmd, "servo");
  if (stepperCmd && !STEPPERS_ON) { Serial.println("steppers are turned off in the settings (STEPPERS_ON = false)"); return; }
  if (servoCmd && !SERVOS_ON)     { Serial.println("servos are turned off in the settings (SERVOS_ON = false)");     return; }

  const int ax = findAxis(cmd);
  if (ax >= 0) {
    long steps;
    if (n != 2 || !parseLong(arg1, steps)) { Serial.printf("usage: %s N   (whole number of steps)\n", cmd); return; }
    if (labs(steps) > axes[ax].maxMoveSteps) {
      Serial.printf("refused: %ld steps is more than %s's full travel (%ld steps). Split it up if you mean it.\n",
                    steps, cmd, axes[ax].maxMoveSteps);
      return;
    }
    Serial.printf("> %s %ld\n", cmd, steps);
    moveSteps(ax, steps);
  }
  else if (!strcmp(cmd, "speed")) {
    const int sa = findAxis(arg1);
    float v;
    if (n != 3 || sa < 0 || !parseFloat(arg2, v) || v < 1.0f || v > 20000.0f) {
      Serial.println("usage: speed z|j1|j2 N   (N = 1 to 20000 steps/s)");
      return;
    }
    axes[sa].maxSpeed = v;
    Serial.printf("%s top speed = %.0f steps/s (%.2f %s/s)\n", axes[sa].name, v, v / axes[sa].stepsPerUnit, axes[sa].unit);
  }
  else if (!strcmp(cmd, "accel")) {
    float v;
    if (n != 2 || !parseFloat(arg1, v) || v < 1.0f || v > 200000.0f) {
      Serial.println("usage: accel N   (N = 1 to 200000 steps/s per s)");
      return;
    }
    accel = v;
    Serial.printf("accel = %.0f steps/s per s\n", accel);
  }
  else if (!strcmp(cmd, "check")) {
    const int ca = findAxis(arg1);
    if (n != 2 || ca < 0) { Serial.println("usage: check z|j1|j2"); return; }
    checkPins(ca);
  }
  else if (findServo(cmd) >= 0) {
    const int si = findServo(cmd);
    float v;
    if (n == 3 && !strcmp(arg1, "to") && parseFloat(arg2, v)) {
      if (!servoReady()) return;
      Serial.printf("> %s to %.0f\n", cmd, v);
      moveServo(si, v);
    } else if (n == 2 && parseFloat(arg1, v)) {
      if (!servoReady()) return;
      Serial.printf("> %s %+.0f\n", cmd, v);
      moveServo(si, servos[si].us + v);
    } else {
      Serial.printf("usage: %s N  (move N us, negative = other way)   or   %s to US\n", cmd, cmd);
    }
  }
  else if (!strcmp(cmd, "servo")) zeroServos();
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

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nHarvester stepper + servo terminal test (no stepper library)");

  for (int i = 0; i < NUM_AXES; i++) {
    Axis& a = axes[i];
    if (STEPPERS_ON) {
      pinMode(a.stepPin, OUTPUT);
      pinMode(a.dirPin, OUTPUT);
      digitalWrite(a.stepPin, LOW);
      digitalWrite(a.dirPin, LOW);
    }
    pinMode(a.limitPin, INPUT_PULLUP);
    a.maxMoveSteps = lroundf(TRAVEL[i] * a.stepsPerUnit);
  }

  if (SERVOS_ON) {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.beginTransmission(PCA_ADDR);
    pcaFound = (Wire.endTransmission() == 0);
    if (pcaFound) {
      pwm.begin();
      pwm.setPWMFreq(50);        // same setup as the calibration sketch, so the microsecond values match
      delay(10);
    } else {
      scanI2C();
    }
    zeroServos();
  }

  if (STEPPERS_ON) Serial.printf("Microstepping %d = %.0f steps per motor turn. Step counters start at 0 here.\n",
                                 MICROSTEPS, STEPS_PER_MOTOR_REV);
  printWhere();
  printHelp();
}

bool     gotCommand = false;
uint32_t lastReadyMs = 0;

void loop() {
  if (readLine()) {
    gotCommand = true;
    runCommand(line);
  }
  // Until the first command arrives, say "ready" every 5 s. If you never see this, the Serial Monitor
  // isn't connected (wrong port or baud) or the ESP32 isn't running the sketch.
  if (!gotCommand && millis() - lastReadyMs >= 5000) {
    lastReadyMs = millis();
    Serial.println("ready - type a command and press Enter (help lists them)");
  }
}