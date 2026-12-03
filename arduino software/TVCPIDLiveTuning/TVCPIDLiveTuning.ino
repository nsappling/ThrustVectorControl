#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <math.h>

/*
 * ============================================================
 * TVC ROCKET - PID ANGLE CONTROL WITH LIVE TUNING
 * ============================================================
 *
 * Built on ServoEDFGyroIntegrationTestingWRamping (Kailash's sketch, tested
 * on the real rocket): same wiring, same servo packet, same EDF ramp, same
 * commands for manual servo / arm / throttle / stop / estop. What's new:
 *
 *   - ANGLE estimate: the old sketch only knew how FAST the rocket was
 *     rotating (gyro). This one also uses the accelerometer to know how
 *     far it's TILTED, blended with the gyro (complementary filter).
 *   - PID controller on that angle, so the servo actually tries to hold
 *     the rocket upright.
 *   - LIVE TUNING: change kp / ki / kd / setpoint / limits from the
 *     Serial Monitor while it runs. "save" stores them in the Teensy's
 *     EEPROM so they survive a reboot.
 *   - "plot" mode for the Arduino IDE Serial Plotter, to SEE the response.
 *   - Servo direction flip, center trim and IMU axis, all as commands.
 *
 * TESTED ON THE ROCKET (Dec 2026): control works, gains still being tuned.
 * Gains live in EEPROM ('save'); type 'set' to see them.
 *
 * ============================================================
 * WIRING (identical to ServoEDFGyroIntegrationTestingWRamping)
 * ============================================================
 *
 * MPU6050 / GY-521:
 *   VCC -> Teensy 3.3V      GND -> Teensy GND
 *   SDA -> Teensy pin 18    SCL -> Teensy pin 19
 *
 * BUSLINKER:
 *   RX  -> Teensy pin 8 (TX2)
 *   TX  -> Teensy pin 7 (RX2)   (verify BusLinker TX is <= 3.3 V)
 *   GND -> Teensy GND
 *   Jumpers: the same Servo-TTL setting that already works.
 *
 * ESC:
 *   Signal -> Teensy pin 2      GND -> Teensy GND
 *   BEC red wire: disconnected and insulated.
 *   Power: external 12 V supply (15 A fused branch).
 *
 * ============================================================
 * HOW THE CONTROLLER WORKS (short version)
 * ============================================================
 *
 *   theta  = rocket tilt [deg], 0 = upright (set by "zero")
 *   rate   = how fast it's tilting [deg/s] (gyro)
 *   error  = ref - theta          (ref is normally 0 = stay upright)
 *
 *   fan tilt [deg] = kp * error  -  kd * rate  +  ki * (sum of error over time)
 *
 *   kp: "push back harder the further it leans"       (the spring)
 *   kd: "push against the motion, so it doesn't swing" (the damper)
 *   ki: "if it keeps sitting off-center, slowly push more" (fixes a steady lean)
 *
 *   Units: kp = degrees of fan tilt per degree of rocket tilt.
 *          kd = degrees of fan tilt per (deg/s) of rotation.
 *          ki = degrees of fan tilt per (deg * s) of accumulated error.
 *
 * ============================================================
 * SAFETY
 * ============================================================
 *   - "stop" / "throttle 0" ramp the EDF down (control keeps running).
 *   - "estop" / "disarm" cut throttle INSTANTLY. Can trip the Mean Well
 *     PSU's overvoltage latch (fan regen). Emergencies only.
 *   - Serial Monitor closed / USB unplugged while the EDF runs -> ramped stop.
 *   - Tilt past TRIP angle while the EDF runs -> ramped stop, PID off.
 *   - IMU stops answering -> instant stop (same as Kailash's sketch).
 *   - None of this replaces a hand on the AC switch.
 */


// ============================================================
// 1. HARDWARE CONFIGURATION
// ============================================================

const uint8_t SERVO_ID = 1;      // HiWonder servo ID
const uint8_t MPU_ADDR = 0x68;   // MPU6050 I2C address
const int     ESC_PIN  = 2;      // ESC signal pin

Servo esc;


// ============================================================
// 2. SERVO SETTINGS
// ============================================================

// HTD-30H: 0..1000 counts = 0..240 degrees, so 1 degree = 4.17 counts.
const float COUNTS_PER_DEG = 1000.0f / 240.0f;
const int   SERVO_CENTER   = 500;

// Hard ceiling for "limit" [deg]. The servo itself can do +/-120, but the
// fan hits the body / guards / wires well before that.
// CHECK CLEARANCE before using more than 24 (the old sketch's 400..600 range,
// already run on the rocket): EDF unplugged, "limit 30", then "l" and "r",
// and look for anything touching at full tilt.
const float LIMIT_MAX_DEG = 90.0f;   // team raised to 90 after clearance checks

// Servo move time in each packet. The old sketch used 200 ms, which is fine
// for manual moves but makes the servo lag far behind a controller. 20 ms
// = one servo update period, so each move finishes before the next arrives.
const uint16_t SERVO_MOVE_MS = 20;

// How often to send servo packets (the old sketch's 20 ms, proven to work).
const unsigned long SERVO_UPDATE_MS = 20;


// ============================================================
// 3. ESC SETTINGS (same as the old sketch)
// ============================================================

const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;

// Max throttle command. WATCH THE WATT METER: the EDF branch fuse is 15 A.
// Step up 10, 15, 20 ... and stop raising it around 12 A.
const float MAX_THROTTLE = 60.0f;   // team raised to 60. Fuse is still 15 A: watch the meter.

// Ramp: 2 us every 50 ms = 4 % per second, up AND down.
// Slow ramp-down keeps the fan from back-feeding the PSU when stopping.
const int RAMP_STEP_US = 2;
const unsigned long RAMP_INTERVAL_MS = 50;

// Wait this long after boot before "arm" is allowed (ESC arming beeps).
const unsigned long ESC_ARM_WAIT_MS = 3000;


// ============================================================
// 4. IMU / FILTER SETTINGS
// ============================================================

// Control loop rate. Reading the IMU takes ~1.6 ms at the default 100 kHz
// I2C speed, so 200 Hz (5 ms) leaves plenty of room.
const unsigned long LOOP_US = 5000;
const float DT = LOOP_US * 1e-6f;

// Complementary filter time constant [s]. The gyro is smooth but drifts;
// the accelerometer doesn't drift but gets shaken by EDF vibration.
// Over periods shorter than this, trust the gyro; longer, trust the accel.
// Bigger = less vibration noise but slower to correct drift.
const float COMP_TAU = 1.0f;

// Low-pass on the gyro rate used by the D term [Hz]. Keeps vibration
// from making the servo buzz when kd is up.
const float D_LPF_HZ = 20.0f;

// Consecutive failed IMU reads before giving up (one glitch is OK).
const int IMU_MAX_MISSES = 5;


// ============================================================
// 5. TUNABLE SETTINGS (changed live, saved with "save")
// ============================================================

struct Tune {
  uint32_t magic;     // marks valid saved data
  float kp, ki, kd;   // gains (units in the header)
  float limitDeg;     // max fan tilt either way [deg]
  float tripDeg;      // tilt that stops the EDF [deg]
  int16_t trim;       // servo counts added to center (fixes a crooked mount)
  int8_t dir;         // +1 or -1: which way the servo turns for + fan tilt
  uint8_t axis;       // gyro axis the rocket pivots about: 0=X 1=Y 2=Z
};

const uint32_t TUNE_MAGIC = 0x54564331;   // "TVC1"

// Starting values. Deliberately gentle: tune up from here.
// (The MATLAB sim's estimate is roughly kp 5, kd 0.6 at much higher thrust
// than we're running. It's built on ESTIMATED mass/inertia/thrust.)
const Tune TUNE_DEFAULTS = {
  TUNE_MAGIC,
  2.0f, 0.0f, 0.20f,   // kp, ki, kd
  24.0f,               // limit deg (old sketch's proven 400..600 range)
  45.0f,               // trip deg
  0,                   // trim
  1,                   // dir
  2                    // axis Z: the one that read correctly in the old sketch
};

Tune tune = TUNE_DEFAULTS;


// ============================================================
// 6. STATE
// ============================================================

// Controller
bool  pidOn = false;
float refDeg = 0.0f;         // setpoint, deg
float integral = 0.0f;       // deg * s
float fanCmdDeg = 0.0f;      // fan tilt the controller (or you) asked for

// Servo
int servoCounts = SERVO_CENTER;   // last counts sent
int manualCounts = SERVO_CENTER;  // used when PID is off
unsigned long lastServoSend = 0;

// IMU
bool  imuOK = false;
int   imuMisses = 0;
float gyroBias[3] = {0, 0, 0};    // deg/s, from "zero"
float accUpright[3] = {0, 0, 1};  // averaged accel at "zero" (raw units)
float accOffsetDeg = 0.0f;        // accel angle that means "upright"
float thetaDeg = 0.0f;            // filtered tilt
float rateDps = 0.0f;             // gyro rate, bias removed
float rateFilt = 0.0f;            // low-passed rate for the D term

// ESC
int   currentPulse = ESC_MIN_US;
int   targetPulse = ESC_MIN_US;
float targetThrottle = 0.0f;
bool  armed = false;
unsigned long lastRampUpdate = 0;

// Output
enum PrintMode { PRINT_STATUS, PRINT_PLOT, PRINT_QUIET };
PrintMode printMode = PRINT_STATUS;
unsigned long lastPrint = 0;

// Timing
unsigned long nextLoopUs = 0;

// Serial input
char commandBuffer[64];
size_t commandLength = 0;


// ============================================================
// 7. HIWONDER SERVO (same packet as the old sketch)
// ============================================================

void sendServo(int position) {

  // Never past the hard ceiling (LIMIT_MAX_DEG either side of trimmed center)
  int lo = SERVO_CENTER + tune.trim - (int)(LIMIT_MAX_DEG * COUNTS_PER_DEG);
  int hi = SERVO_CENTER + tune.trim + (int)(LIMIT_MAX_DEG * COUNTS_PER_DEG);
  position = constrain(position, lo, hi);

  uint8_t packet[10] = {
    0x55, 0x55,                       // header
    SERVO_ID,
    0x07,                             // length
    0x01,                             // move command
    (uint8_t)(position & 0xFF),
    (uint8_t)(position >> 8),
    (uint8_t)(SERVO_MOVE_MS & 0xFF),
    (uint8_t)(SERVO_MOVE_MS >> 8),
    0x00                              // checksum below
  };

  uint16_t sum = 0;
  for (int i = 2; i < 9; i++) sum += packet[i];
  packet[9] = (uint8_t)(~sum);

  Serial2.write(packet, sizeof(packet));
  servoCounts = position;
}

// Fan tilt in degrees -> servo counts, with trim and direction.
int fanDegToCounts(float deg) {
  deg = constrain(deg, -tune.limitDeg, tune.limitDeg);
  return SERVO_CENTER + tune.trim + (int)lroundf(tune.dir * deg * COUNTS_PER_DEG);
}


// ============================================================
// 8. ESC / EDF (same ramp as the old sketch)
// ============================================================

bool edfSpinning() {
  return currentPulse > ESC_MIN_US || targetPulse > ESC_MIN_US;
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

// Normal stop: ramp down. The PID keeps running while it spins down.
void stopEDF(const char *why) {
  targetThrottle = 0;
  targetPulse = ESC_MIN_US;
  Serial.print("STOP (");
  Serial.print(why);
  Serial.println("): EDF ramping down to 0%.");
}

// Instant stop. Emergencies only (can trip the PSU).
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
// 9. IMU
// ============================================================

bool initializeIMU() {
  // Wake up
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  // Digital low-pass filter ~44 Hz: knocks down EDF vibration a bit
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  if (Wire.endTransmission() != 0) return false;

  // Gyro +/-500 deg/s (65.5 counts per deg/s). The old sketch used
  // +/-250; a falling rocket can beat that.
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  if (Wire.endTransmission() != 0) return false;

  // Accel +/-2 g (default)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  return Wire.endTransmission() == 0;
}

// Read accel (raw units; only their ratios matter) and gyro (deg/s, no bias
// removal) for all three axes in one 14-byte read.
bool readIMU(float acc[3], float gyro[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);   // ACCEL_XOUT_H; then accel Y, Z, temp, gyro X, Y, Z
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, true) != 14) return false;

  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    raw[i] = (Wire.read() << 8) | Wire.read();
  }
  for (int i = 0; i < 3; i++) {
    acc[i] = raw[i];
    gyro[i] = raw[4 + i] / 65.5f;
  }
  return true;
}

// Tilt angle from the accelerometer about the chosen axis [deg].
// Rotating about axis k moves gravity between the OTHER two axes, so the
// angle is atan2 of those two. The order (k+1, k+2) makes the sign match
// the gyro's (right-hand rule): about Z it's atan2(ax, ay), about X
// atan2(ay, az), about Y atan2(az, ax).
float accelAngleDeg(const float acc[3]) {
  int k = tune.axis;
  return degrees(atan2f(acc[(k + 1) % 3], acc[(k + 2) % 3]));
}

// Wrap to -180..+180 so crossing atan2's seam isn't a 360 degree jump.
float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

// "Upright" = the accel direction measured during zeroUpright().
// Recomputed when the axis changes, so no re-zero is needed for that.
void updateAccOffset() {
  accOffsetDeg = accelAngleDeg(accUpright);
  thetaDeg = 0.0f;
}

// Hold the rocket UPRIGHT and STILL. Averages ~1 s of data: gyro bias on
// all axes, and what "upright" looks like to the accelerometer.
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

// One filter step. Returns false if the read failed.
bool updateIMU() {
  float a[3], g[3];
  if (!readIMU(a, g)) return false;

  int k = tune.axis;
  rateDps = g[k] - gyroBias[k];
  float accDeg = wrap180(accelAngleDeg(a) - accOffsetDeg);

  // Complementary filter
  const float blend = COMP_TAU / (COMP_TAU + DT);
  thetaDeg = blend * (thetaDeg + rateDps * DT) + (1.0f - blend) * accDeg;

  // Low-pass the rate for the D term
  const float b = DT / (DT + 1.0f / (2.0f * PI * D_LPF_HZ));
  rateFilt += b * (rateDps - rateFilt);
  return true;
}


// ============================================================
// 10. PID
// ============================================================

void updatePID() {
  float error = refDeg - thetaDeg;

  // Only build up the I term while the EDF is actually pushing. Otherwise
  // it winds up while the rocket rests on a guard with the fan off.
  if (tune.ki > 0.0f && currentPulse > ESC_MIN_US) {
    integral += error * DT;
    // Anti-windup: the I term alone can't ask for more than the limit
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
// 11. SAVE / LOAD (Teensy EEPROM)
// ============================================================

void saveTune() {
  EEPROM.put(0, tune);
  Serial.println("Saved. These settings load automatically at boot.");
}

bool loadTune() {
  Tune t;
  EEPROM.get(0, t);
  bool ok = t.magic == TUNE_MAGIC && t.axis <= 2 && (t.dir == 1 || t.dir == -1) &&
            t.limitDeg > 0 && t.limitDeg <= LIMIT_MAX_DEG && isfinite(t.kp) &&
            isfinite(t.ki) && isfinite(t.kd);
  if (ok) tune = t;
  return ok;
}


// ============================================================
// 12. OUTPUT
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
}

void printStatus() {
  float pct = 100.0f * (currentPulse - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US);
  Serial.print("Tilt: ");     Serial.print(thetaDeg, 1);
  Serial.print(" | Rate: ");  Serial.print(rateDps, 0);
  Serial.print(" | Fan cmd: "); Serial.print(fanCmdDeg, 1);
  Serial.print(" | Servo: "); Serial.print(servoCounts);
  Serial.print(" | PID: ");   Serial.print(pidOn ? "ON" : "OFF");
  Serial.print(" | EDF: ");   Serial.print(pct, 1);
  Serial.print("% -> ");      Serial.print(targetThrottle, 1);
  Serial.print("% | Armed: "); Serial.println(armed ? "YES" : "NO");
}

// Arduino IDE 2 Serial Plotter format: "name:value" pairs.
void printPlot() {
  float pct = 100.0f * (currentPulse - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US);
  Serial.print("tilt:");     Serial.print(thetaDeg, 2);
  Serial.print(",ref:");     Serial.print(refDeg, 2);
  Serial.print(",fan_cmd:"); Serial.print(fanCmdDeg, 2);
  Serial.print(",edf_pct:"); Serial.println(pct, 1);
}

void printHelp() {
  Serial.println();
  Serial.println("============ TVC PID COMMANDS ============");
  Serial.println("SERVO (turns PID off):");
  Serial.println("  l / c / r       fan to -limit / center / +limit");
  Serial.println("  servo 5         fan to 5 deg");
  Serial.println("CONTROL:");
  Serial.println("  pid on / off    angle control on / off (off = center)");
  Serial.println("  kp 2.5          set gains live (any time)");
  Serial.println("  ki 0.5");
  Serial.println("  kd 0.3");
  Serial.println("  ref 0           setpoint tilt, deg (-10..10)");
  Serial.print("  limit 24        max fan tilt, deg (1..");
  Serial.print(LIMIT_MAX_DEG, 0); Serial.println(")");
  Serial.println("  trip 45         stop EDF past this tilt, deg");
  Serial.println("  flip            reverse servo direction");
  Serial.println("  trim 10         shift servo center, counts (-100..100)");
  Serial.println("  axis z          IMU axis it pivots about (x/y/z)");
  Serial.println("  zero            hold UPRIGHT + still: set 0 deg");
  Serial.println("EDF:");
  Serial.println("  arm             unlock throttle");
  Serial.print("  throttle 15     ramp to 15% (0..");
  Serial.print(MAX_THROTTLE, 0); Serial.println(")");
  Serial.println("  stop            ramp down to 0 (normal stop)");
  Serial.println("  estop / disarm  INSTANT cut (emergency only)");
  Serial.println("SETTINGS:");
  Serial.println("  save / load     store / reload settings (EEPROM)");
  Serial.println("  defaults        back to the starting settings");
  Serial.println("  set             show current settings");
  Serial.println("OUTPUT:");
  Serial.println("  status          status lines every 0.5 s (default)");
  Serial.println("  plot            Serial Plotter output, 20 per second");
  Serial.println("  quiet           no periodic output");
  Serial.println("  help");
  Serial.println("==========================================");
}


// ============================================================
// 13. COMMANDS
// ============================================================

// Parse a number after the command word. Returns false if missing/bad.
bool parseNumber(const char *s, float &out) {
  while (*s == ' ') s++;
  if (*s == '\0') return false;
  char *end;
  out = strtod(s, &end);
  while (*end == ' ') end++;
  return *end == '\0' && isfinite(out);
}

void handleCommand(char *cmd) {

  // lowercase, trim leading spaces
  for (char *p = cmd; *p; p++) *p = tolower(*p);
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

  // split "word value"
  char *arg = strchr(cmd, ' ');
  if (arg) { *arg = '\0'; arg++; } else { arg = (char *)""; }
  float v = 0.0f;
  bool hasNum = parseNumber(arg, v);

  // ---- emergency ----
  if (!strcmp(cmd, "estop") || !strcmp(cmd, "disarm")) {
    emergencyStopEDF("command");
    setPID(false);
    return;
  }

  // ---- manual servo ----
  if (!strcmp(cmd, "l") || !strcmp(cmd, "c") || !strcmp(cmd, "r")) {
    setPID(false);
    float deg = (cmd[0] == 'l') ? -tune.limitDeg : (cmd[0] == 'r') ? tune.limitDeg : 0.0f;
    fanCmdDeg = deg;
    manualCounts = fanDegToCounts(deg);
    Serial.print("Manual: fan "); Serial.print(deg, 1); Serial.println(" deg (PID off)");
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
    stopEDF("command");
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

// Non-blocking line reader (same idea as the old sketch). Needs the
// Serial Monitor's line ending set to "Newline".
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
// 14. SETUP
// ============================================================

void setup() {

  // FIRST: hold the ESC at minimum so it arms and never sees junk
  esc.attach(ESC_PIN, ESC_MIN_US, ESC_MAX_US);
  esc.writeMicroseconds(ESC_MIN_US);

  Serial.begin(115200);
  Serial2.begin(115200);
  Wire.begin();

  // Give the Serial Monitor up to 3 s to connect (also the ESC arming time)
  while (!Serial && millis() < ESC_ARM_WAIT_MS) {}

  Serial.println();
  Serial.println("TVC PID CONTROLLER (live tuning) STARTING");

  if (loadTune()) Serial.println("Loaded saved settings from EEPROM.");
  else            Serial.println("No saved settings: using defaults.");
  printSettings();

  imuOK = initializeIMU();
  if (imuOK) {
    delay(100);
    imuOK = zeroUpright();
  } else {
    Serial.println("ERROR: MPU6050 not found. Check SDA=18, SCL=19, 3.3V, GND.");
  }

  // Center the servo (through trim) and hold there
  manualCounts = fanDegToCounts(0.0f);
  sendServo(manualCounts);

  printHelp();
  Serial.println("Ready. PID is OFF. If you didn't hold it upright, do that and type 'zero'.");

  lastRampUpdate = millis();
  lastServoSend = millis();
  lastPrint = millis();
  nextLoopUs = micros();
}


// ============================================================
// 15. MAIN LOOP
// ============================================================

void loop() {

  readSerialCommands();
  updateThrottleRamp();

  // Safety: Serial Monitor closed / USB unplugged while spinning -> ramp down
  if (!Serial && targetPulse > ESC_MIN_US) stopEDF("USB serial lost");

  // ---- fixed-rate control step (200 Hz) ----
  if ((long)(micros() - nextLoopUs) >= 0) {
    nextLoopUs += LOOP_US;
    // If we fell far behind (e.g. during 'zero'), don't try to catch up
    if ((long)(micros() - nextLoopUs) > (long)(10 * LOOP_US)) nextLoopUs = micros() + LOOP_US;

    if (imuOK) {
      if (updateIMU()) {
        imuMisses = 0;
      } else if (++imuMisses >= IMU_MAX_MISSES) {
        imuOK = false;
        setPID(false);
        emergencyStopEDF("IMU stopped answering");
        Serial.println("Fix the IMU wiring, then type 'zero' to restart it.");
      }
    }

    if (pidOn && imuOK) updatePID();

    // Safety: tipped too far with the EDF running -> ramp down, PID off
    if (pidOn && edfSpinning() && fabsf(thetaDeg) > tune.tripDeg) {
      stopEDF("tilt past trip angle");
      setPID(false);
    }
  }

  // ---- servo output ----
  unsigned long now = millis();
  if (now - lastServoSend >= SERVO_UPDATE_MS) {
    lastServoSend = now;
    if (pidOn) {
      sendServo(fanDegToCounts(fanCmdDeg));        // every 20 ms
    } else if (manualCounts != servoCounts) {
      sendServo(manualCounts);                     // only when it changes
    }
  }

  // ---- periodic output ----
  if (printMode == PRINT_STATUS && now - lastPrint >= 500) {
    lastPrint = now;
    printStatus();
  } else if (printMode == PRINT_PLOT && now - lastPrint >= 50) {
    lastPrint = now;
    printPlot();
  }

  // Discard anything the BusLinker sends back (echo of our own packets)
  while (Serial2.available() > 0) Serial2.read();
}
