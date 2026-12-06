#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <LiquidCrystal.h>
#include <math.h>

/*
 * ============================================================
 * TVC ROCKET - EXHIBIT MODE: JOYSTICK + LCD + PID WITH LIVE TUNING
 * ============================================================
 *
 * Everything TVCPIDLiveTuning does (same wiring, servo packet, EDF ramp,
 * PID, every Serial Monitor command, EEPROM save), PLUS a visitor
 * interface:
 *
 *   - KY-023 style joystick: tilt LEFT/RIGHT to steer the fan yourself,
 *     PRESS the stick to hand control to the autopilot (PID) and back.
 *   - 16x2 LCD (Waveshare LCD1602, parallel): instructions for visitors,
 *     or live numbers for staff.
 *
 * A VISITOR SESSION (once staff type "exhibit on"):
 *   1. Screen says "Press stick to start". Press it.
 *   2. Fan spins up to the exhibit throttle ("exthr", default 20%).
 *      YOU FLY: left/right on the stick tilts the fan. Try to balance it!
 *   3. Press the stick: AUTOPILOT takes over (PID). Now the stick sets
 *      the lean the autopilot tries to hold. Press again: back to you.
 *   4. After "extime" seconds (default 60), or HOLD the stick down 2 s,
 *      the fan ramps down and it goes back to step 1.
 *
 * Staff keep full control from the Serial Monitor the whole time:
 * live tuning, stop, estop, "exhibit off".
 *
 * Compiled for Teensy 4.1. NOT TESTED ON HARDWARE YET (the joystick and
 * LCD parts; the control part is TVCPIDLiveTuning, which is tested).
 *
 * ============================================================
 * WIRING
 * ============================================================
 *
 * UNCHANGED from TVCPIDLiveTuning:
 *   MPU6050:   VCC->3.3V  GND->GND  SDA->18  SCL->19
 *   BusLinker: RX->8  TX->7  GND->GND
 *   ESC:       signal->2  GND->GND  (BEC red wire disconnected)
 *
 * JOYSTICK (5 pins: GND, +5V, VRx, VRy, SW):
 *   GND  -> Teensy GND
 *   +5V  -> Teensy 3.3V      !!! NOT 5 V. Teensy analog pins max 3.3 V.
 *   VRx  -> not connected (only VRy is used)
 *   VRy  -> Teensy pin 15 (A1)
 *   SW   -> Teensy pin 16    (button to GND, internal pull-up)
 *   If pushing the stick left steers the fan right, type "joyflip".
 *   (VRx on pin 14 + "joyaxis x" also works, if ever needed.)
 *
 * LCD1602 (16 pins, 4-bit mode: DB0-DB3 unused):
 *   1  VSS  -> GND
 *   2  VCC  -> Teensy VIN (5 V from USB)
 *   3  VEE  -> middle leg of a 10k pot; pot's outer legs to 5 V and GND
 *              (contrast: turn it until the characters show)
 *   4  RS   -> Teensy pin 5
 *   5  R/W  -> GND          !!! MUST be GND: the LCD then never drives
 *                               5 V back into the Teensy.
 *   6  E    -> Teensy pin 6
 *   7-10 DB0-DB3 -> not connected
 *   11 DB4  -> Teensy pin 9
 *   12 DB5  -> Teensy pin 10
 *   13 DB6  -> Teensy pin 11
 *   14 DB7  -> Teensy pin 12
 *   15 LED+ -> 5 V (VIN) [add ~220 ohm in series if the module has no
 *              backlight resistor: VERIFY on the board]
 *   16 LED- -> GND
 *
 * ============================================================
 * CONTROLLER (same as TVCPIDLiveTuning)
 * ============================================================
 *   fan tilt [deg] = kp * (ref - tilt)  -  kd * rate  +  ki * integral
 *
 * ============================================================
 * SAFETY
 * ============================================================
 *   - "stop" ramps the EDF down; "estop" cuts instantly (can trip the PSU).
 *   - Both also end a visitor session.
 *   - Tilt past "trip" or IMU failure: session ends, screen asks for staff.
 *   - Serial Monitor closed while STAFF run the EDF -> ramped stop.
 *     (Visitor sessions don't need the Serial Monitor; they end by timer.)
 *   - Visitors can't start anything until staff type "exhibit on".
 *   - None of this replaces a hand on the AC switch.
 */


// ============================================================
// 1. PINS
// ============================================================

const uint8_t SERVO_ID = 1;      // HiWonder servo ID
const uint8_t MPU_ADDR = 0x68;   // MPU6050 I2C address
const int     ESC_PIN  = 2;      // ESC signal

const int JOY_X_PIN  = A0;       // pin 14
const int JOY_Y_PIN  = A1;       // pin 15
const int JOY_SW_PIN = 16;

const int LCD_RS = 5, LCD_E = 6, LCD_D4 = 9, LCD_D5 = 10, LCD_D6 = 11, LCD_D7 = 12;

Servo esc;
LiquidCrystal lcd(LCD_RS, LCD_E, LCD_D4, LCD_D5, LCD_D6, LCD_D7);


// ============================================================
// 2. SERVO SETTINGS
// ============================================================

// HTD-30H: 0..1000 counts = 0..240 degrees, so 1 degree = 4.17 counts.
const float COUNTS_PER_DEG = 1000.0f / 240.0f;
const int   SERVO_CENTER   = 500;

// Hard ceiling for "limit" [deg]. Team raised to 90 after clearance checks.
const float LIMIT_MAX_DEG = 90.0f;

// Move time in each packet = one update period, so moves don't lag.
const uint16_t SERVO_MOVE_MS = 20;
const unsigned long SERVO_UPDATE_MS = 20;


// ============================================================
// 3. ESC SETTINGS
// ============================================================

const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;

// Team raised to 60. Fuse is still 15 A: watch the watt meter.
const float MAX_THROTTLE = 60.0f;

// Ramp: 2 us every 50 ms = 4 % per second, up AND down.
const int RAMP_STEP_US = 2;
const unsigned long RAMP_INTERVAL_MS = 50;

const unsigned long ESC_ARM_WAIT_MS = 3000;


// ============================================================
// 4. IMU / FILTER SETTINGS
// ============================================================

const unsigned long LOOP_US = 5000;        // 200 Hz control loop
const float DT = LOOP_US * 1e-6f;
const float COMP_TAU = 1.0f;               // complementary filter [s]
const float D_LPF_HZ = 20.0f;              // low-pass on rate for D term
const int   IMU_MAX_MISSES = 5;


// ============================================================
// 5. JOYSTICK / EXHIBIT SETTINGS
// ============================================================

const float JOY_DEADBAND = 0.08f;          // ignore the first 8% of stick travel
const unsigned long BTN_DEBOUNCE_MS = 30;
const unsigned long BTN_LONG_MS = 2000;    // hold this long = end the session
const float EX_REF_MAX_DEG = 8.0f;         // autopilot: full stick = lean this much
const unsigned long LCD_PAGE_MS = 2500;    // alternating hint lines


// ============================================================
// 6. TUNABLE SETTINGS (changed live, saved with "save")
// ============================================================

// Old layout (TVCPIDLiveTuning). Kept so its saved gains carry over.
struct TuneV1 {
  uint32_t magic;
  float kp, ki, kd;
  float limitDeg;
  float tripDeg;
  int16_t trim;
  int8_t dir;
  uint8_t axis;
};
const uint32_t TUNE_MAGIC_V1 = 0x54564331;   // "TVC1"

struct Tune {
  uint32_t magic;
  float kp, ki, kd;   // gains
  float limitDeg;     // max fan tilt either way [deg]
  float tripDeg;      // tilt that stops the EDF [deg]
  int16_t trim;       // servo counts added to center
  int8_t dir;         // +1 / -1 servo direction
  uint8_t axis;       // IMU axis it pivots about: 0=X 1=Y 2=Z
  // ---- new in this sketch ----
  float exThrottle;   // visitor session throttle [%]
  uint16_t exTimeS;   // visitor session length [s]
  uint8_t joyAxis;    // joystick axis for left/right: 0=X 1=Y
  int8_t joyDir;      // +1 / -1: flips the stick
};
const uint32_t TUNE_MAGIC = 0x54564332;      // "TVC2"

// Defaults = the team's working values (kp 5, ki 1, kd 0.2).
const Tune TUNE_DEFAULTS = {
  TUNE_MAGIC,
  5.0f, 1.0f, 0.20f,   // kp, ki, kd
  24.0f,               // limit deg
  45.0f,               // trip deg
  0,                   // trim
  1,                   // dir
  2,                   // axis Z
  20.0f,               // exhibit throttle %
  60,                  // exhibit session seconds
  1,                   // joystick Y axis (VRy, pin 15): the only one wired
  1                    // joystick not flipped
};

Tune tune = TUNE_DEFAULTS;


// ============================================================
// 7. STATE
// ============================================================

// Controller
bool  pidOn = false;
float refDeg = 0.0f;
float integral = 0.0f;
float fanCmdDeg = 0.0f;

// Servo
int servoCounts = SERVO_CENTER;
int manualCounts = SERVO_CENTER;
unsigned long lastServoSend = 0;

// IMU
bool  imuOK = false;
int   imuMisses = 0;
float gyroBias[3] = {0, 0, 0};
float accUpright[3] = {0, 0, 1};
float accOffsetDeg = 0.0f;
float thetaDeg = 0.0f;
float rateDps = 0.0f;
float rateFilt = 0.0f;

// ESC
int   currentPulse = ESC_MIN_US;
int   targetPulse = ESC_MIN_US;
float targetThrottle = 0.0f;
bool  armed = false;
unsigned long lastRampUpdate = 0;

// Joystick
int   joyCenter[2] = {512, 512};   // raw reading at rest, set by "joycal"
float joyStick = 0.0f;             // left/right, -1..+1 after deadband
bool  btnDown = false;             // debounced state
bool  btnLongFired = false;
unsigned long btnChangeMs = 0;
unsigned long btnDownMs = 0;

// Exhibit
bool exhibitOn = false;            // staff switch: visitors may start sessions
enum ExState { EX_IDLE, EX_RUN, EX_ENDING, EX_FAULT };
ExState exState = EX_IDLE;
unsigned long exStartMs = 0;
unsigned long exFaultMs = 0;

// Output
enum PrintMode { PRINT_STATUS, PRINT_PLOT, PRINT_QUIET };
PrintMode printMode = PRINT_STATUS;
unsigned long lastPrint = 0;

// LCD: what we want shown vs what's on the glass (see lcdService)
char lcdWant[2][17];
char lcdHave[2][17];
uint8_t lcdServiceIdx = 0;
unsigned long lastLcdCompose = 0;

// Timing
unsigned long nextLoopUs = 0;

// Serial input
char commandBuffer[64];
size_t commandLength = 0;


// ============================================================
// 8. HIWONDER SERVO
// ============================================================

void sendServo(int position) {
  int lo = SERVO_CENTER + tune.trim - (int)(LIMIT_MAX_DEG * COUNTS_PER_DEG);
  int hi = SERVO_CENTER + tune.trim + (int)(LIMIT_MAX_DEG * COUNTS_PER_DEG);
  position = constrain(position, lo, hi);

  uint8_t packet[10] = {
    0x55, 0x55,
    SERVO_ID,
    0x07,
    0x01,
    (uint8_t)(position & 0xFF),
    (uint8_t)(position >> 8),
    (uint8_t)(SERVO_MOVE_MS & 0xFF),
    (uint8_t)(SERVO_MOVE_MS >> 8),
    0x00
  };
  uint16_t sum = 0;
  for (int i = 2; i < 9; i++) sum += packet[i];
  packet[9] = (uint8_t)(~sum);

  Serial2.write(packet, sizeof(packet));
  servoCounts = position;
}

int fanDegToCounts(float deg) {
  deg = constrain(deg, -tune.limitDeg, tune.limitDeg);
  return SERVO_CENTER + tune.trim + (int)lroundf(tune.dir * deg * COUNTS_PER_DEG);
}


// ============================================================
// 9. ESC / EDF
// ============================================================

bool edfSpinning() {
  return currentPulse > ESC_MIN_US || targetPulse > ESC_MIN_US;
}

float edfPercent() {
  return 100.0f * (currentPulse - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US);
}

int percentToPulse(float percent) {
  percent = constrain(percent, 0.0f, MAX_THROTTLE);
  return ESC_MIN_US + (int)lroundf(percent * (ESC_MAX_US - ESC_MIN_US) / 100.0f);
}

void setThrottleTarget(float percent) {
  percent = constrain(percent, 0.0f, MAX_THROTTLE);
  if (percent > 0 && !armed) {
    Serial.println("ERROR: Type 'arm' first.");
    return;
  }
  targetThrottle = percent;
  targetPulse = percentToPulse(percent);
  Serial.print("EDF target: ");
  Serial.print(targetThrottle, 1);
  Serial.print("% (");
  Serial.print(targetPulse);
  Serial.println(" us), ramping...");
}

void updateThrottleRamp() {
  unsigned long now = millis();
  if (now - lastRampUpdate < RAMP_INTERVAL_MS) return;
  lastRampUpdate = now;
  if (currentPulse < targetPulse) {
    currentPulse = min(currentPulse + RAMP_STEP_US, targetPulse);
  } else if (currentPulse > targetPulse) {
    currentPulse = max(currentPulse - RAMP_STEP_US, targetPulse);
  }
  esc.writeMicroseconds(currentPulse);
}

void stopEDF(const char *why) {
  targetThrottle = 0;
  targetPulse = ESC_MIN_US;
  Serial.print("STOP (");
  Serial.print(why);
  Serial.println("): EDF ramping down to 0%.");
}

void emergencyStopEDF(const char *why) {
  targetThrottle = 0;
  targetPulse = ESC_MIN_US;
  currentPulse = ESC_MIN_US;
  esc.writeMicroseconds(ESC_MIN_US);
  armed = false;
  Serial.print("EMERGENCY STOP (");
  Serial.print(why);
  Serial.println("): minimum pulse sent, disarmed.");
}


// ============================================================
// 10. IMU
// ============================================================

bool initializeIMU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);          // wake up
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A); Wire.write(0x03);          // DLPF ~44 Hz
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); Wire.write(0x08);          // gyro +/-500 deg/s
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); Wire.write(0x00);          // accel +/-2 g
  return Wire.endTransmission() == 0;
}

bool readIMU(float acc[3], float gyro[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, true) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) raw[i] = (Wire.read() << 8) | Wire.read();
  for (int i = 0; i < 3; i++) {
    acc[i] = raw[i];
    gyro[i] = raw[4 + i] / 65.5f;
  }
  return true;
}

// Rotating about axis k moves gravity between the other two axes.
float accelAngleDeg(const float acc[3]) {
  int k = tune.axis;
  return degrees(atan2f(acc[(k + 1) % 3], acc[(k + 2) % 3]));
}

float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

void updateAccOffset() {
  accOffsetDeg = accelAngleDeg(accUpright);
  thetaDeg = 0.0f;
}

bool zeroUpright() {
  Serial.println("Zeroing: hold the rocket UPRIGHT and STILL...");
  float accSum[3] = {0, 0, 0}, gyroSum[3] = {0, 0, 0};
  int good = 0;
  for (int i = 0; i < 200; i++) {
    float a[3], g[3];
    if (readIMU(a, g)) {
      for (int j = 0; j < 3; j++) { accSum[j] += a[j]; gyroSum[j] += g[j]; }
      good++;
    }
    delay(5);
  }
  if (good < 190) {
    Serial.println("ERROR: IMU zeroing failed (check SDA/SCL/3.3V/GND).");
    return false;
  }
  for (int j = 0; j < 3; j++) {
    accUpright[j] = accSum[j] / good;
    gyroBias[j] = gyroSum[j] / good;
  }
  updateAccOffset();
  rateFilt = 0.0f;
  integral = 0.0f;
  Serial.print("Zeroed. Gyro bias X/Y/Z: ");
  Serial.print(gyroBias[0], 2); Serial.print(" ");
  Serial.print(gyroBias[1], 2); Serial.print(" ");
  Serial.println(gyroBias[2], 2);
  return true;
}

bool updateIMU() {
  float a[3], g[3];
  if (!readIMU(a, g)) return false;
  int k = tune.axis;
  rateDps = g[k] - gyroBias[k];
  float accDeg = wrap180(accelAngleDeg(a) - accOffsetDeg);
  const float blend = COMP_TAU / (COMP_TAU + DT);
  thetaDeg = blend * (thetaDeg + rateDps * DT) + (1.0f - blend) * accDeg;
  const float b = DT / (DT + 1.0f / (2.0f * PI * D_LPF_HZ));
  rateFilt += b * (rateDps - rateFilt);
  return true;
}


// ============================================================
// 11. PID
// ============================================================

void updatePID() {
  float error = refDeg - thetaDeg;
  if (tune.ki > 0.0f && currentPulse > ESC_MIN_US) {
    integral += error * DT;
    float iMax = tune.limitDeg / tune.ki;
    integral = constrain(integral, -iMax, iMax);
  }
  float cmd = tune.kp * error - tune.kd * rateFilt + tune.ki * integral;
  fanCmdDeg = constrain(cmd, -tune.limitDeg, tune.limitDeg);
}

void setPID(bool on) {
  pidOn = on;
  integral = 0.0f;
  if (!on) {
    fanCmdDeg = 0.0f;
    manualCounts = fanDegToCounts(0.0f);
  }
}


// ============================================================
// 12. JOYSTICK
// ============================================================

int readJoyRaw(int axis) {
  int pin = (axis == 0) ? JOY_X_PIN : JOY_Y_PIN;
  int sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(pin);   // average out noise
  return sum / 4;
}

// Stick must be untouched. Remembers where "center" is for both axes.
void calibrateJoystick() {
  long sx = 0, sy = 0;
  for (int i = 0; i < 32; i++) { sx += readJoyRaw(0); sy += readJoyRaw(1); delay(2); }
  joyCenter[0] = sx / 32;
  joyCenter[1] = sy / 32;
  Serial.print("Joystick center X/Y: ");
  Serial.print(joyCenter[0]); Serial.print(" "); Serial.println(joyCenter[1]);
}

// Left/right position, -1 .. +1, with a dead band in the middle.
void updateJoystick() {
  int raw = readJoyRaw(tune.joyAxis);
  int c = joyCenter[tune.joyAxis];
  float v = (raw >= c) ? (float)(raw - c) / max(1, 1023 - c)
                       : (float)(raw - c) / max(1, c);
  v = constrain(v, -1.0f, 1.0f);
  if (fabsf(v) < JOY_DEADBAND) v = 0.0f;
  else v = (v - copysignf(JOY_DEADBAND, v)) / (1.0f - JOY_DEADBAND);   // smooth after the dead band
  joyStick = tune.joyDir * v;
}

// Returns 1 for a short press (on release), 2 for a long hold (fires once
// while still held), 0 for nothing.
int updateButton() {
  bool raw = digitalRead(JOY_SW_PIN) == LOW;    // pressed pulls the pin to GND
  unsigned long now = millis();
  if (raw != btnDown && now - btnChangeMs >= BTN_DEBOUNCE_MS) {
    btnDown = raw;
    btnChangeMs = now;
    if (btnDown) {
      btnDownMs = now;
      btnLongFired = false;
    } else if (!btnLongFired) {
      return 1;
    }
  }
  if (btnDown && !btnLongFired && now - btnDownMs >= BTN_LONG_MS) {
    btnLongFired = true;
    return 2;
  }
  return 0;
}


// ============================================================
// 13. EXHIBIT (visitor session)
// ============================================================

bool sessionActive() { return exState == EX_RUN; }

void startSession() {
  if (!imuOK) { Serial.println("Session refused: IMU not working."); return; }
  if (millis() < ESC_ARM_WAIT_MS) return;
  armed = true;
  refDeg = 0.0f;
  setPID(false);                     // visitor flies first
  setThrottleTarget(tune.exThrottle);
  exState = EX_RUN;
  exStartMs = millis();
  Serial.println("VISITOR SESSION started (stick steers, press = autopilot).");
}

// Normal end: ramp down. The autopilot keeps balancing during the ramp if
// it was on; otherwise the fan centers.
void endSession(const char *why) {
  if (exState != EX_RUN) return;
  stopEDF(why);
  refDeg = 0.0f;
  if (!pidOn) setPID(false);
  exState = EX_ENDING;
  Serial.println("VISITOR SESSION ending.");
}

// Something went wrong: show "ask staff" for a while.
void faultSession(const char *why) {
  if (exState == EX_RUN || exState == EX_ENDING) {
    exState = EX_FAULT;
    exFaultMs = millis();
    refDeg = 0.0f;
    Serial.print("VISITOR SESSION stopped: ");
    Serial.println(why);
  }
}

void updateExhibit(int press) {
  unsigned long now = millis();

  switch (exState) {
    case EX_IDLE:
      if (press == 1 && exhibitOn) startSession();
      break;

    case EX_RUN:
      if (press == 1) {
        setPID(!pidOn);
        Serial.println(pidOn ? "Visitor: AUTOPILOT on" : "Visitor: manual");
      }
      if (press == 2) { endSession("visitor held button"); break; }
      if (now - exStartMs >= (unsigned long)tune.exTimeS * 1000UL) {
        endSession("session time up");
        break;
      }
      // The stick: steer the fan yourself, or tell the autopilot where to lean
      if (pidOn) {
        refDeg = joyStick * EX_REF_MAX_DEG;
      } else {
        fanCmdDeg = joyStick * tune.limitDeg;
        manualCounts = fanDegToCounts(fanCmdDeg);
      }
      break;

    case EX_ENDING:
      if (!edfSpinning()) {
        setPID(false);
        exState = EX_IDLE;
      }
      break;

    case EX_FAULT:
      // Show the message for 10 s after the fan has stopped
      if (edfSpinning()) exFaultMs = now;
      if (now - exFaultMs >= 10000) exState = EX_IDLE;
      break;
  }
}


// ============================================================
// 14. LCD
// ============================================================

// Set one 16-character line of what we WANT on screen (padded with spaces).
void lcdLine(int row, const char *text) {
  int i = 0;
  for (; i < 16 && text[i]; i++) lcdWant[row][i] = text[i];
  for (; i < 16; i++) lcdWant[row][i] = ' ';
  lcdWant[row][16] = '\0';
}

// Writing to the LCD is slow (~0.1 ms per character), so a full redraw
// would stall the control loop. Instead, each loop pass looks at a few
// screen positions and rewrites only characters that changed.
void lcdService() {
  for (int n = 0; n < 4; n++) {
    int row = lcdServiceIdx / 16, col = lcdServiceIdx % 16;
    lcdServiceIdx = (lcdServiceIdx + 1) % 32;
    if (lcdWant[row][col] != lcdHave[row][col]) {
      lcd.setCursor(col, row);
      lcd.write(lcdWant[row][col]);
      lcdHave[row][col] = lcdWant[row][col];
      return;   // at most one character per pass (~0.2 ms)
    }
  }
}

// Decide what the screen should say (5 times a second).
void composeLcd() {
  char l0[24], l1[24];
  unsigned long now = millis();
  bool pageB = (now / LCD_PAGE_MS) % 2;
  int tilt = (int)lroundf(thetaDeg);

  switch (exState) {

    case EX_IDLE:
      if (!exhibitOn) {
        // Staff screen: live numbers
        snprintf(l0, sizeof l0, "STAFF T%+3d F%+3d", tilt, (int)lroundf(fanCmdDeg));
        snprintf(l1, sizeof l1, "EDF%3d%% PID %s", (int)lroundf(edfPercent()), pidOn ? "ON " : "OFF");
      } else if (!imuOK) {
        snprintf(l0, sizeof l0, "Not ready yet");
        snprintf(l1, sizeof l1, "Please ask staff");
      } else if (pageB) {
        snprintf(l0, sizeof l0, "Balance a rocket");
        snprintf(l1, sizeof l1, "on a fan of air!");
      } else {
        snprintf(l0, sizeof l0, "  ROCKET TVC!");
        snprintf(l1, sizeof l1, "Press stick: GO");
      }
      break;

    case EX_RUN: {
      long left = (long)tune.exTimeS - (long)((now - exStartMs) / 1000UL);
      if (left < 0) left = 0;
      if (edfPercent() < tune.exThrottle - 1.0f && now - exStartMs < 15000) {
        snprintf(l0, sizeof l0, "Fan starting...");
        snprintf(l1, sizeof l1, "Power %3d%%", (int)lroundf(edfPercent()));
      } else if (!pidOn) {
        snprintf(l0, sizeof l0, "YOU FLY!    %3lds", left);
        if (pageB) snprintf(l1, sizeof l1, "Press=autopilot");
        else       snprintf(l1, sizeof l1, "<-Stick: steer->");
      } else {
        snprintf(l0, sizeof l0, "AUTOPILOT   %3lds", left);
        if (pageB) snprintf(l1, sizeof l1, "Press = you fly");
        else       snprintf(l1, sizeof l1, "Stick=lean T%+3d", tilt);
      }
      break;
    }

    case EX_ENDING:
      snprintf(l0, sizeof l0, "Thanks for");
      snprintf(l1, sizeof l1, "flying! Fan off.");
      break;

    case EX_FAULT:
      snprintf(l0, sizeof l0, "Paused for now.");
      snprintf(l1, sizeof l1, "Please ask staff");
      break;
  }
  lcdLine(0, l0);
  lcdLine(1, l1);
}


// ============================================================
// 15. SAVE / LOAD (Teensy EEPROM)
// ============================================================

void saveTune() {
  EEPROM.put(0, tune);
  Serial.println("Saved. These settings load automatically at boot.");
}

bool tuneValid(const Tune &t) {
  return t.magic == TUNE_MAGIC && t.axis <= 2 && (t.dir == 1 || t.dir == -1) &&
         t.limitDeg > 0 && t.limitDeg <= LIMIT_MAX_DEG && isfinite(t.kp) &&
         isfinite(t.ki) && isfinite(t.kd) && t.joyAxis <= 1 &&
         (t.joyDir == 1 || t.joyDir == -1) && t.exThrottle >= 0 &&
         t.exThrottle <= MAX_THROTTLE && t.exTimeS >= 10;
}

// Loads this sketch's settings, or carries over gains etc. saved by
// TVCPIDLiveTuning (the new fields then get their defaults).
bool loadTune() {
  Tune t;
  EEPROM.get(0, t);
  if (tuneValid(t)) { tune = t; return true; }

  TuneV1 o;
  EEPROM.get(0, o);
  if (o.magic == TUNE_MAGIC_V1 && o.axis <= 2 && (o.dir == 1 || o.dir == -1) &&
      o.limitDeg > 0 && o.limitDeg <= LIMIT_MAX_DEG && isfinite(o.kp) &&
      isfinite(o.ki) && isfinite(o.kd)) {
    tune = TUNE_DEFAULTS;
    tune.kp = o.kp; tune.ki = o.ki; tune.kd = o.kd;
    tune.limitDeg = o.limitDeg; tune.tripDeg = o.tripDeg;
    tune.trim = o.trim; tune.dir = o.dir; tune.axis = o.axis;
    Serial.println("Carried over settings saved by TVCPIDLiveTuning ('save' to keep).");
    return true;
  }
  return false;
}


// ============================================================
// 16. SERIAL OUTPUT
// ============================================================

void printSettings() {
  Serial.print("kp="); Serial.print(tune.kp, 3);
  Serial.print(" ki="); Serial.print(tune.ki, 3);
  Serial.print(" kd="); Serial.print(tune.kd, 3);
  Serial.print(" ref="); Serial.print(refDeg, 1);
  Serial.print(" limit="); Serial.print(tune.limitDeg, 1);
  Serial.print(" trip="); Serial.print(tune.tripDeg, 1);
  Serial.print(" trim="); Serial.print(tune.trim);
  Serial.print(" dir="); Serial.print(tune.dir);
  Serial.print(" axis="); Serial.println("XYZ"[tune.axis]);
  Serial.print("exhibit="); Serial.print(exhibitOn ? "ON" : "OFF");
  Serial.print(" exthr="); Serial.print(tune.exThrottle, 1);
  Serial.print(" extime="); Serial.print(tune.exTimeS);
  Serial.print(" joyaxis="); Serial.print("XY"[tune.joyAxis]);
  Serial.print(" joyflip="); Serial.println(tune.joyDir < 0 ? "YES" : "NO");
}

void printStatus() {
  static const char *EX_NAMES[] = { "idle", "VISITOR", "ending", "FAULT" };
  Serial.print("Tilt: ");     Serial.print(thetaDeg, 1);
  Serial.print(" | Rate: ");  Serial.print(rateDps, 0);
  Serial.print(" | Fan cmd: "); Serial.print(fanCmdDeg, 1);
  Serial.print(" | Servo: "); Serial.print(servoCounts);
  Serial.print(" | PID: ");   Serial.print(pidOn ? "ON" : "OFF");
  Serial.print(" | EDF: ");   Serial.print(edfPercent(), 1);
  Serial.print("% -> ");      Serial.print(targetThrottle, 1);
  Serial.print("% | Armed: "); Serial.print(armed ? "YES" : "NO");
  Serial.print(" | Stick: "); Serial.print(joyStick, 2);
  Serial.print(" | Exhibit: "); Serial.println(exhibitOn ? EX_NAMES[exState] : "off");
}

void printPlot() {
  Serial.print("tilt:");     Serial.print(thetaDeg, 2);
  Serial.print(",ref:");     Serial.print(refDeg, 2);
  Serial.print(",fan_cmd:"); Serial.print(fanCmdDeg, 2);
  Serial.print(",edf_pct:"); Serial.println(edfPercent(), 1);
}

void printHelp() {
  Serial.println();
  Serial.println("============ TVC EXHIBIT COMMANDS ============");
  Serial.println("SERVO (turns PID off):");
  Serial.println("  l / c / r       fan to -limit / center / +limit");
  Serial.println("  servo 5         fan to 5 deg");
  Serial.println("CONTROL:");
  Serial.println("  pid on / off    angle control on / off (off = center)");
  Serial.println("  kp 5 / ki 1 / kd 0.2   set gains live");
  Serial.println("  ref 0           setpoint tilt, deg (-10..10)");
  Serial.print  ("  limit 24        max fan tilt, deg (1..");
  Serial.print(LIMIT_MAX_DEG, 0); Serial.println(")");
  Serial.println("  trip 45         stop EDF past this tilt, deg");
  Serial.println("  flip            reverse servo direction");
  Serial.println("  trim 10         shift servo center, counts (-100..100)");
  Serial.println("  axis z          IMU axis it pivots about (x/y/z)");
  Serial.println("  zero            hold UPRIGHT + still: set 0 deg");
  Serial.println("EDF:");
  Serial.println("  arm             unlock throttle");
  Serial.print  ("  throttle 15     ramp to 15% (0..");
  Serial.print(MAX_THROTTLE, 0); Serial.println(")");
  Serial.println("  stop            ramp down to 0 (also ends a visitor session)");
  Serial.println("  estop / disarm  INSTANT cut (emergency only)");
  Serial.println("EXHIBIT / JOYSTICK:");
  Serial.println("  exhibit on/off  let visitors start sessions with the stick");
  Serial.println("  exthr 20        visitor session throttle, %");
  Serial.println("  extime 60       visitor session length, s (10..600)");
  Serial.println("  joy             print raw stick + button readings");
  Serial.println("  joycal          stick untouched: re-learn its center");
  Serial.println("  joyaxis x       which stick axis is left/right (x/y)");
  Serial.println("  joyflip         reverse the stick's left/right");
  Serial.println("SETTINGS:");
  Serial.println("  save / load     store / reload settings (EEPROM)");
  Serial.println("  defaults        back to the starting settings");
  Serial.println("  set             show current settings");
  Serial.println("OUTPUT:");
  Serial.println("  status / plot / quiet / help");
  Serial.println("==============================================");
}


// ============================================================
// 17. COMMANDS
// ============================================================

bool parseNumber(const char *s, float &out) {
  while (*s == ' ') s++;
  if (*s == '\0') return false;
  char *end;
  out = strtod(s, &end);
  while (*end == ' ') end++;
  return *end == '\0' && isfinite(out);
}

void handleCommand(char *cmd) {

  for (char *p = cmd; *p; p++) *p = tolower(*p);
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

  char *arg = strchr(cmd, ' ');
  if (arg) { *arg = '\0'; arg++; } else { arg = (char *)""; }
  float v = 0.0f;
  bool hasNum = parseNumber(arg, v);

  // ---- emergency ----
  if (!strcmp(cmd, "estop") || !strcmp(cmd, "disarm")) {
    emergencyStopEDF("command");
    setPID(false);
    faultSession("staff estop");
    return;
  }

  // ---- manual servo ----
  if (!strcmp(cmd, "l") || !strcmp(cmd, "c") || !strcmp(cmd, "r")) {
    setPID(false);
    float deg = (cmd[0] == 'l') ? -tune.limitDeg : (cmd[0] == 'r') ? tune.limitDeg : 0.0f;
    fanCmdDeg = deg;
    manualCounts = fanDegToCounts(deg);
    Serial.print("Manual: fan "); Serial.print(deg, 1); Serial.println(" deg (PID off)");
    if (sessionActive()) Serial.println("(visitor session running: the stick will take over again)");
  }
  else if (!strcmp(cmd, "servo")) {
    if (!hasNum) { Serial.println("ERROR: servo <deg>"); return; }
    setPID(false);
    fanCmdDeg = constrain(v, -tune.limitDeg, tune.limitDeg);
    manualCounts = fanDegToCounts(fanCmdDeg);
    Serial.print("Manual: fan "); Serial.print(fanCmdDeg, 1); Serial.println(" deg (PID off)");
  }

  // ---- control on/off ----
  else if (!strcmp(cmd, "pid")) {
    if (!strcmp(arg, "on")) {
      if (!imuOK) { Serial.println("ERROR: IMU not working."); return; }
      setPID(true);
      Serial.println("PID ON. Tilt it by hand: the fan should push it back upright.");
    } else if (!strcmp(arg, "off")) {
      setPID(false);
      Serial.println("PID OFF, fan centered.");
    } else {
      Serial.println("ERROR: pid on / pid off");
    }
  }

  // ---- gains and limits (live) ----
  else if (!strcmp(cmd, "kp") || !strcmp(cmd, "ki") || !strcmp(cmd, "kd")) {
    if (!hasNum || v < 0.0f || v > 50.0f) { Serial.println("ERROR: gain must be 0..50"); return; }
    if (cmd[1] == 'p') tune.kp = v;
    if (cmd[1] == 'i') { tune.ki = v; integral = 0.0f; }
    if (cmd[1] == 'd') tune.kd = v;
    printSettings();
  }
  else if (!strcmp(cmd, "ref")) {
    if (!hasNum) { Serial.println("ERROR: ref <deg>"); return; }
    refDeg = constrain(v, -10.0f, 10.0f);
    printSettings();
  }
  else if (!strcmp(cmd, "limit")) {
    if (!hasNum) { Serial.println("ERROR: limit <deg>"); return; }
    tune.limitDeg = constrain(v, 1.0f, LIMIT_MAX_DEG);
    printSettings();
  }
  else if (!strcmp(cmd, "trip")) {
    if (!hasNum) { Serial.println("ERROR: trip <deg>"); return; }
    tune.tripDeg = constrain(v, 5.0f, 90.0f);
    printSettings();
  }
  else if (!strcmp(cmd, "trim")) {
    if (!hasNum) { Serial.println("ERROR: trim <counts>"); return; }
    tune.trim = constrain((int)lroundf(v), -100, 100);
    if (!pidOn) manualCounts = fanDegToCounts(fanCmdDeg);
    printSettings();
  }
  else if (!strcmp(cmd, "flip")) {
    tune.dir = -tune.dir;
    if (!pidOn) manualCounts = fanDegToCounts(fanCmdDeg);
    printSettings();
  }
  else if (!strcmp(cmd, "axis")) {
    if (edfSpinning()) { Serial.println("ERROR: not while the EDF runs."); return; }
    if (!strcmp(arg, "x")) tune.axis = 0;
    else if (!strcmp(arg, "y")) tune.axis = 1;
    else if (!strcmp(arg, "z")) tune.axis = 2;
    else { Serial.println("ERROR: axis x / y / z"); return; }
    updateAccOffset();
    integral = 0.0f;
    printSettings();
  }
  else if (!strcmp(cmd, "zero")) {
    if (edfSpinning()) { Serial.println("ERROR: not while the EDF runs."); return; }
    imuOK = zeroUpright();
    imuMisses = 0;
  }

  // ---- EDF ----
  else if (!strcmp(cmd, "arm")) {
    if (millis() < ESC_ARM_WAIT_MS) { Serial.println("ERROR: ESC still starting, wait."); return; }
    if (edfSpinning()) { Serial.println("ERROR: Throttle must be at zero."); return; }
    if (!imuOK) { Serial.println("ERROR: IMU not working."); return; }
    armed = true;
    Serial.println("EDF ARMED. 'throttle <percent>' to spin, 'stop' to ramp down.");
  }
  else if (!strcmp(cmd, "throttle")) {
    if (!hasNum || v < 0.0f) { Serial.print("ERROR: throttle 0 through "); Serial.println(MAX_THROTTLE, 0); return; }
    if (v > MAX_THROTTLE) { Serial.print("ERROR: Maximum throttle is "); Serial.print(MAX_THROTTLE, 0); Serial.println("%."); return; }
    setThrottleTarget(v);
  }
  else if (!strcmp(cmd, "stop")) {
    if (sessionActive()) endSession("staff stop");
    else stopEDF("command");
  }

  // ---- exhibit / joystick ----
  else if (!strcmp(cmd, "exhibit")) {
    if (!strcmp(arg, "on")) {
      exhibitOn = true;
      Serial.println("EXHIBIT ON: a stick press starts a visitor session (fan spins!).");
    } else if (!strcmp(arg, "off")) {
      exhibitOn = false;
      if (sessionActive()) endSession("exhibit off");
      Serial.println("EXHIBIT OFF: stick ignored, LCD shows staff numbers.");
    } else {
      Serial.println("ERROR: exhibit on / exhibit off");
    }
  }
  else if (!strcmp(cmd, "exthr")) {
    if (!hasNum || v < 0.0f || v > MAX_THROTTLE) { Serial.println("ERROR: exthr <percent>"); return; }
    tune.exThrottle = v;
    if (sessionActive()) setThrottleTarget(v);
    printSettings();
  }
  else if (!strcmp(cmd, "extime")) {
    if (!hasNum) { Serial.println("ERROR: extime <seconds>"); return; }
    tune.exTimeS = (uint16_t)constrain((int)lroundf(v), 10, 600);
    printSettings();
  }
  else if (!strcmp(cmd, "joy")) {
    Serial.print("Joystick raw X="); Serial.print(readJoyRaw(0));
    Serial.print(" Y="); Serial.print(readJoyRaw(1));
    Serial.print("  (center "); Serial.print(joyCenter[0]);
    Serial.print("/"); Serial.print(joyCenter[1]);
    Serial.print(")  stick="); Serial.print(joyStick, 2);
    Serial.print("  button="); Serial.println(digitalRead(JOY_SW_PIN) == LOW ? "DOWN" : "up");
  }
  else if (!strcmp(cmd, "joycal")) {
    calibrateJoystick();
  }
  else if (!strcmp(cmd, "joyaxis")) {
    if (!strcmp(arg, "x")) tune.joyAxis = 0;
    else if (!strcmp(arg, "y")) tune.joyAxis = 1;
    else { Serial.println("ERROR: joyaxis x / y"); return; }
    printSettings();
  }
  else if (!strcmp(cmd, "joyflip")) {
    tune.joyDir = -tune.joyDir;
    printSettings();
  }

  // ---- settings ----
  else if (!strcmp(cmd, "save"))     { saveTune(); }
  else if (!strcmp(cmd, "load"))     {
    if (edfSpinning()) { Serial.println("ERROR: not while the EDF runs."); return; }
    Serial.println(loadTune() ? "Loaded saved settings." : "No saved settings found.");
    updateAccOffset();
    printSettings();
  }
  else if (!strcmp(cmd, "defaults")) {
    if (edfSpinning()) { Serial.println("ERROR: not while the EDF runs."); return; }
    tune = TUNE_DEFAULTS;
    updateAccOffset();
    Serial.println("Defaults restored (not saved; type 'save' to keep).");
    printSettings();
  }
  else if (!strcmp(cmd, "set"))      { printSettings(); }

  // ---- output ----
  else if (!strcmp(cmd, "status"))   { printMode = PRINT_STATUS; printStatus(); }
  else if (!strcmp(cmd, "plot"))     { printMode = PRINT_PLOT; }
  else if (!strcmp(cmd, "quiet"))    { printMode = PRINT_QUIET; }
  else if (!strcmp(cmd, "help"))     { printHelp(); }

  else {
    Serial.println("Unknown command. Type 'help'.");
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      handleCommand(commandBuffer);
      commandLength = 0;
      continue;
    }
    if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = c;
    } else {
      commandLength = 0;
      Serial.println("ERROR: Command too long.");
    }
  }
}


// ============================================================
// 18. SETUP
// ============================================================

void setup() {

  // FIRST: hold the ESC at minimum so it arms and never sees junk
  esc.attach(ESC_PIN, ESC_MIN_US, ESC_MAX_US);
  esc.writeMicroseconds(ESC_MIN_US);

  pinMode(JOY_SW_PIN, INPUT_PULLUP);

  // LCD first, so it can say what's happening during startup
  lcd.begin(16, 2);
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Starting up...");
  lcd.setCursor(0, 1); lcd.print("Hold rocket UP");
  for (int r = 0; r < 2; r++) {
    memset(lcdHave[r], '?', 16); lcdHave[r][16] = '\0';   // force a full redraw later
    memset(lcdWant[r], ' ', 16); lcdWant[r][16] = '\0';
  }

  Serial.begin(115200);
  Serial2.begin(115200);
  Wire.begin();

  while (!Serial && millis() < ESC_ARM_WAIT_MS) {}

  Serial.println();
  Serial.println("TVC EXHIBIT CONTROLLER (joystick + LCD + live tuning) STARTING");

  if (loadTune()) Serial.println("Loaded saved settings.");
  else            Serial.println("No saved settings: using defaults.");

  calibrateJoystick();   // stick must be untouched at boot

  imuOK = initializeIMU();
  if (imuOK) {
    delay(100);
    imuOK = zeroUpright();
  } else {
    Serial.println("ERROR: MPU6050 not found. Check SDA=18, SCL=19, 3.3V, GND.");
  }
  printSettings();

  manualCounts = fanDegToCounts(0.0f);
  sendServo(manualCounts);

  printHelp();
  Serial.println("Ready. PID OFF, EXHIBIT OFF. Type 'exhibit on' to let the stick start sessions.");

  lastRampUpdate = millis();
  lastServoSend = millis();
  lastPrint = millis();
  nextLoopUs = micros();
}


// ============================================================
// 19. MAIN LOOP
// ============================================================

void loop() {

  readSerialCommands();
  updateThrottleRamp();

  // Safety: Serial Monitor closed while STAFF run the EDF -> ramp down.
  // (A visitor session runs on its own timer and doesn't need USB serial.)
  if (!Serial && exState == EX_IDLE && targetPulse > ESC_MIN_US) stopEDF("USB serial lost");

  // ---- fixed-rate control step (200 Hz) ----
  if ((long)(micros() - nextLoopUs) >= 0) {
    nextLoopUs += LOOP_US;
    if ((long)(micros() - nextLoopUs) > (long)(10 * LOOP_US)) nextLoopUs = micros() + LOOP_US;

    if (imuOK) {
      if (updateIMU()) {
        imuMisses = 0;
      } else if (++imuMisses >= IMU_MAX_MISSES) {
        imuOK = false;
        setPID(false);
        emergencyStopEDF("IMU stopped answering");
        faultSession("IMU stopped answering");
        Serial.println("Fix the IMU wiring, then type 'zero' to restart it.");
      }
    }

    updateJoystick();
    updateExhibit(updateButton());

    if (pidOn && imuOK) updatePID();

    // Tipped too far with the EDF running -> ramp down, PID off
    if (edfSpinning() && fabsf(thetaDeg) > tune.tripDeg && (pidOn || sessionActive())) {
      stopEDF("tilt past trip angle");
      setPID(false);
      faultSession("tilt past trip angle");
    }
  }

  // ---- servo output ----
  unsigned long now = millis();
  if (now - lastServoSend >= SERVO_UPDATE_MS) {
    lastServoSend = now;
    if (pidOn) {
      sendServo(fanDegToCounts(fanCmdDeg));
    } else if (manualCounts != servoCounts) {
      sendServo(manualCounts);
    }
  }

  // ---- LCD ----
  if (now - lastLcdCompose >= 200) {
    lastLcdCompose = now;
    composeLcd();
  }
  lcdService();

  // ---- serial output ----
  if (printMode == PRINT_STATUS && now - lastPrint >= 500) {
    lastPrint = now;
    printStatus();
  } else if (printMode == PRINT_PLOT && now - lastPrint >= 50) {
    lastPrint = now;
    printPlot();
  }

  while (Serial2.available() > 0) Serial2.read();
}
