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
 *   - JOYSTICK: the button toggles PID on (AUTOMATIC) / off (MANUAL).
 *     Boots in MANUAL (PID off). In MANUAL the stick's Y axis tilts the
 *     fan (stick released = fan centered). In AUTOMATIC the stick is ignored.
 *   - RIGHT-ARM ZEROING: no holding it upright. Resting on the RIGHT ARM,
 *     the rocket is a fixed REST_ARM_DEG (-30.0 since the Dec 4 guard move)
 *     from upright. At boot it zeroes itself there: gyro bias from the
 *     stillness, and "upright" = arm position + 30 deg. So after zeroing,
 *     Tilt reads -30.0 on the arm and 0.0 upright. "zero" redoes it (on the
 *     arm); "zero up" is the old hold-it-upright method, for re-measuring.
 *     POWER IT UP WITH THE ROCKET ON THE RIGHT ARM AND NOBODY TOUCHING IT.
 *   - HALL SENSOR CHECK (TLE4961-3L latch on pin 3, magnet's SOUTH face at
 *     the sensor when the rocket rests on the RIGHT arm): zeroing on the
 *     arm only happens when the sensor says it's there. It zeroes ONCE, at
 *     power-up (and when you type "zero"); landing on the arm later does
 *     NOT re-zero.
 *     The sensor is a LATCH: after the south pole it stays LOW even once
 *     the rocket leaves the arm, until a NORTH pole passes it. So manual
 *     "zero" also checks the IMU agrees it's near -30. "zero force" skips
 *     both checks (sensor unplugged / broken).
 *   - EXHIBIT MODE ("exhibit on"): the laptop page ground/exhibit/index.html
 *     shows a start menu the visitor works with the joystick (tilt = move,
 *     button = pick): "How it works" (page only), "You fly", "Computer
 *     flies", "You vs computer". The page sends 'go user / auto / both';
 *     from then on the Teensy runs the session (fan spin-up, the visitor's
 *     and/or the computer's turn, ramped landing) and the page only SHOWS
 *     it (from "@S" telemetry lines, "tele on"). Section 10c.
 *     LANDING: the computer leans the rocket over onto a guard (the right
 *     arm, unless it's already well over on the left side) while the fan
 *     ramps down, so it can't end up stuck balanced upright when the fan
 *     stops (the wires can hold it there).
 *
 * NOT TESTED ON HARDWARE YET. Compiled for Teensy 4.1 only.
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
 * HALL LATCH (Infineon TLE4961-3L):
 *   red   -> Teensy VIN (5 V)
 *   black -> Teensy GND
 *   white -> Teensy pin 3 (internal pull-up to 3.3 V; NEVER pull up to 5 V)
 *   LOW = south pole seen (on the right arm), HIGH = power-up / north pole.
 *
 * JOYSTICK MODULE:
 *   +5V -> Teensy 3.3V (NOT 5 V: Teensy 4.1 pins are not 5 V tolerant)
 *   GND -> Teensy GND
 *   VRY -> Teensy pin 15 (A1)
 *   SW  -> Teensy pin 16 (internal pull-up; pressed = LOW)
 *   VRX -> not used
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
const float LIMIT_MAX_DEG = 90.0f;

// Servo move time in each packet. The old sketch used 200 ms, which is fine
// for manual moves but makes the servo lag far behind a controller. 20 ms
// = one servo update period, so each move finishes before the next arrives.
const uint16_t SERVO_MOVE_MS = 20;

// How often to send servo packets (the old sketch's 20 ms, proven to work).
const unsigned long SERVO_UPDATE_MS = 20;


// ============================================================
// 2b. JOYSTICK SETTINGS
// ============================================================

const int JOY_Y_PIN  = 15;   // VRY (A1)
const int JOY_SW_PIN = 16;   // SW, pressed = LOW

// Stick travel near center that counts as "centered" (fraction of full
// travel). Cheap joysticks don't spring back to exactly the same spot.
const float JOY_DEADBAND = 0.08f;

// Smoothing on the stick reading, per 5 ms control step (0..1, lower =
// smoother but laggier). 0.2 is roughly a 7 Hz low-pass.
const float JOY_ALPHA = 0.2f;

// In MANUAL mode the stick only takes over the servo once it moves this
// much, so serial commands like "servo 5" or "l" aren't overwritten by a
// stick that's just sitting there.
const float JOY_CHANGE_DEG = 0.5f;

// Set true if pushing the stick up tilts the fan the wrong way.
const bool JOY_INVERT = false;

// Button debounce time.
const unsigned long JOY_DEBOUNCE_MS = 30;


// ============================================================
// 2c. RIGHT-ARM ZEROING
// ============================================================

// Tilt when resting on the RIGHT arm [deg]. Was -38.0 (measured with a
// level); the guards were moved on Dec 4 and the team gives -30.0 for the
// right guard (+30.0 for the left one, which zeroing doesn't use: the Hall
// sensor is on the right arm). Re-measure if the arm / stand ever changes:
// "zero up" held upright with a level, then rest it on the arm, read Tilt.
const float REST_ARM_DEG = -30.0f;

// Gyro wobble allowed while zeroing on the arm [deg/s, std dev]. More than
// this = someone's touching it / it's still rocking: zero is rejected.
const float ZERO_MAX_STD_DPS = 1.5f;

// Hall latch: LOW when the magnet's south pole is at the sensor (on the arm).
const int HALL_PIN = 3;

// Power-up zero: if it fails (someone touching it / still rocking), try
// again once a second for this long, while the sensor still says "on arm".
const unsigned long AUTO_ZERO_WINDOW_MS = 10000;

// Manual "zero" after an earlier zero: Tilt must already read within this
// many degrees of REST_ARM_DEG. Catches a stale LOW from the latch.
const float ARM_CHECK_DEG = 6.0f;


// ============================================================
// 3. ESC SETTINGS (same as the old sketch)
// ============================================================

const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;

// Max throttle command. WATCH THE WATT METER: the EDF branch fuse is 15 A.
// Step up 10, 15, 20 ... and stop raising it around 12 A.
const float MAX_THROTTLE = 65.0f;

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

// Older saves ("TVC1", and "TVC2" from the hall-sensor version, which only
// added a field at the end) have the same layout and still load.
const uint32_t TUNE_MAGIC    = 0x54564333;   // "TVC3"
const uint32_t TUNE_MAGIC_V1 = 0x54564331;
const uint32_t TUNE_MAGIC_V2 = 0x54564332;

// Starting values: the gains the team tuned on the rig (Dec 6).
// (The MATLAB sim's estimate is roughly kp 5, kd 0.6 at much higher thrust
// than we're running. It's built on ESTIMATED mass/inertia/thrust.)
// NOTE: settings saved with "save" load at boot INSTEAD of these. After
// uploading new defaults, type "defaults" then "save" to use them.
const Tune TUNE_DEFAULTS = {
  TUNE_MAGIC,
  7.0f, 1.0f, 0.60f,   // kp, ki, kd
  90.0f,               // limit deg: full LIMIT_MAX_DEG (old proven value was 24)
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
bool  zeroed = false;             // no PID / arming until this is true
bool  zeroWasRest = false;        // last zero: true = on right arm, false = upright
bool  seedTheta = true;           // next IMU read sets tilt straight from accel
float accZero[3] = {0, 0, 1};     // averaged accel at the last zero (raw units)
float accOffsetDeg = 0.0f;        // accel angle that means "upright"
float thetaDeg = 0.0f;            // filtered tilt
float rateDps = 0.0f;             // gyro rate, bias removed
float rateFilt = 0.0f;            // low-passed rate for the D term

// Hall latch
int   hallLast = HIGH;                // last reading
bool  autoZeroPending = false;        // power-up zero still being retried
unsigned long hallEdgeMs = 0;         // when the power-up retries started
unsigned long autoZeroNextMs = 0;     // next auto-zero attempt

// ESC
int   currentPulse = ESC_MIN_US;
int   targetPulse = ESC_MIN_US;
float targetThrottle = 0.0f;
bool  armed = false;
unsigned long lastRampUpdate = 0;

// Joystick
float joyCenter = 512.0f;     // raw reading at rest, measured at boot
float joyRaw = 512.0f;        // smoothed raw reading
float joyLastDeg = 0.0f;      // last fan angle the stick commanded
bool  joyApplyNow = false;    // apply stick immediately (just entered MANUAL)
int   btnStable = HIGH;       // debounced button state
int   btnLastRead = HIGH;
unsigned long btnChangeMs = 0;

// Output
enum PrintMode { PRINT_STATUS, PRINT_PLOT, PRINT_QUIET };
PrintMode printMode = PRINT_STATUS;
unsigned long lastPrint = 0;

// Timing
unsigned long nextLoopUs = 0;

// Exhibit mode state (the rest of it is in section 10c)
enum ExState { EX_OFF, EX_SLEEP, EX_SPINUP, EX_MANUAL, EX_AUTO, EX_LANDING };
const char *const EX_NAMES[] = { "OFF", "SLEEP", "SPINUP", "MANUAL", "AUTO", "LANDING" };
ExState exState = EX_OFF;
// Which session the visitor picked on the page's menu ('go user/auto/both')
enum ExMode { EXM_USER, EXM_AUTO, EXM_BOTH };
const char *const EXM_NAMES[] = { "USER", "AUTO", "BOTH" };
ExMode exMode = EXM_USER;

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

// Accel angle that means "upright". The zero was taken either upright
// (angle there = 0) or on the right arm (angle there = REST_ARM_DEG).
// Example: arm zero, accel reads A on the arm -> upright is A - (-30) =
// A + 30, so Tilt = -30 on the arm and 0 upright.
// Recomputed when the axis changes: no re-zero needed.
void updateAccOffset() {
  float angleAtZero = zeroWasRest ? REST_ARM_DEG : 0.0f;
  accOffsetDeg = accelAngleDeg(accZero) - angleAtZero;
  seedTheta = true;
}

// Average ~1 s of IMU data. gyroStd = worst axis wobble [deg/s].
// Returns false if the IMU didn't answer.
bool averageIMU(float acc[3], float gyro[3], float &gyroStd) {
  float aS[3] = {0, 0, 0}, gS[3] = {0, 0, 0}, gSq[3] = {0, 0, 0};
  int good = 0;
  for (int i = 0; i < 200; i++) {
    float a[3], g[3];
    if (readIMU(a, g)) {
      for (int j = 0; j < 3; j++) { aS[j] += a[j]; gS[j] += g[j]; gSq[j] += g[j] * g[j]; }
      good++;
    }
    delay(5);
  }
  if (good < 190) return false;
  gyroStd = 0.0f;
  for (int j = 0; j < 3; j++) {
    acc[j] = aS[j] / good;
    gyro[j] = gS[j] / good;
    float var = gSq[j] / good - gyro[j] * gyro[j];
    gyroStd = max(gyroStd, sqrtf(max(var, 0.0f)));
  }
  return true;
}

void applyZero(const float acc[3], const float gyro[3], bool atRest) {
  for (int j = 0; j < 3; j++) { accZero[j] = acc[j]; gyroBias[j] = gyro[j]; }
  zeroWasRest = atRest;
  zeroed = true;
  imuMisses = 0;
  updateAccOffset();
  rateFilt = 0.0f;
  integral = 0.0f;
  Serial.print(atRest ? "Zeroed on RIGHT ARM (Tilt there = " : "Zeroed UPRIGHT (Tilt there = ");
  Serial.print(atRest ? REST_ARM_DEG : 0.0f, 1);
  Serial.print(" deg). Gyro bias X/Y/Z: ");
  Serial.print(gyroBias[0], 2); Serial.print(" ");
  Serial.print(gyroBias[1], 2); Serial.print(" ");
  Serial.println(gyroBias[2], 2);
}

// Make sure the MPU is awake before zeroing (e.g. after a wiring fault).
bool imuReadyToZero() {
  if (!imuOK) imuOK = initializeIMU();
  if (!imuOK) Serial.println("ERROR: MPU6050 not answering. Check SDA=18, SCL=19, 3.3V, GND.");
  return imuOK;
}

bool hallOnArm() { return digitalRead(HALL_PIN) == LOW; }

// MAIN METHOD: rocket resting on the RIGHT arm, still.
// Checks (unless force): the Hall sensor says it's on the arm, and if it
// was zeroed before, the IMU agrees it's near REST_ARM_DEG.
bool zeroOnRest(bool force) {
  if (!force) {
    if (!hallOnArm()) {
      Serial.println("ERROR: Hall sensor says it's NOT on the right arm (reads HIGH).");
      Serial.println("       Rest it on the right arm. ('zero force' skips this check.)");
      return false;
    }
    if (zeroed && fabsf(thetaDeg - REST_ARM_DEG) > ARM_CHECK_DEG) {
      Serial.print("ERROR: Tilt reads ");
      Serial.print(thetaDeg, 1);
      Serial.print(", not ~");
      Serial.print(REST_ARM_DEG, 1);
      Serial.println(". Not on the arm? (The latch can stay LOW after it leaves.)");
      Serial.println("       Rest it on the right arm, or 'zero force' / 'zero up'.");
      return false;
    }
  }
  if (!imuReadyToZero()) return false;
  Serial.println("Zeroing on RIGHT ARM: it must be resting there, don't touch it...");
  float a[3], g[3], wobble;
  if (!averageIMU(a, g, wobble)) {
    imuOK = false;
    Serial.println("ERROR: IMU zeroing failed (check SDA/SCL/3.3V/GND).");
    return false;
  }
  if (wobble > ZERO_MAX_STD_DPS) {
    Serial.print("ERROR: it was moving while zeroing (");
    Serial.print(wobble, 2);
    Serial.println(" deg/s). Let it settle on the arm and type 'zero'.");
    return false;
  }
  applyZero(a, g, true);
  autoZeroPending = false;
  return true;
}

// Watch the Hall latch (prints changes), and finish the power-up zero if
// it failed the first time. Landing on the arm later does NOT re-zero.
void updateHall() {
  int h = digitalRead(HALL_PIN);
  unsigned long now = millis();
  if (h != hallLast) {
    hallLast = h;
    Serial.println(h == LOW ? "Hall: on the RIGHT ARM (south pole seen)."
                            : "Hall: north pole seen (off the right arm).");
    if (h == HIGH) autoZeroPending = false;   // it left the arm: stop retrying
  }

  if (!autoZeroPending) return;
  if (now - hallEdgeMs > AUTO_ZERO_WINDOW_MS) {
    autoZeroPending = false;
    Serial.println("Power-up zero gave up (never still). Rest it on the arm, hands off, type 'zero'.");
    return;
  }
  if (h == LOW && !edfSpinning() && !pidOn && (long)(now - autoZeroNextMs) >= 0) {
    autoZeroNextMs = now + 1000;
    Serial.println("Retrying power-up zero...");
    zeroOnRest(true);   // still fresh from power-up; stillness is still checked
  }
}

// OLD METHOD: hold it exactly UPRIGHT and still. Use it to re-measure
// REST_ARM_DEG: "zero up" with a level, rest it on the arm, read Tilt.
bool zeroUpright() {
  if (!imuReadyToZero()) return false;
  Serial.println("Zeroing: hold the rocket UPRIGHT and STILL...");
  float a[3], g[3], wobble;
  if (!averageIMU(a, g, wobble)) {
    imuOK = false;
    Serial.println("ERROR: IMU zeroing failed (check SDA/SCL/3.3V/GND).");
    return false;
  }
  applyZero(a, g, false);
  return true;
}

// nullptr if PID / arming is allowed, else the reason it isn't.
const char *notReadyReason() {
  if (!imuOK)  return "IMU not working.";
  if (!zeroed) return "not zeroed yet: rest it on the RIGHT arm and type 'zero'.";
  return nullptr;
}

// One filter step. Returns false if the read failed.
bool updateIMU() {
  float a[3], g[3];
  if (!readIMU(a, g)) return false;

  int k = tune.axis;
  rateDps = g[k] - gyroBias[k];
  float accDeg = wrap180(accelAngleDeg(a) - accOffsetDeg);

  // Complementary filter (right after a zero, start from the accel angle)
  if (seedTheta) {
    thetaDeg = accDeg;
    seedTheta = false;
  } else {
    const float blend = COMP_TAU / (COMP_TAU + DT);
    thetaDeg = blend * (thetaDeg + rateDps * DT) + (1.0f - blend) * accDeg;
  }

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
// 10b. JOYSTICK
// ============================================================

// Measure where the stick rests. DON'T touch the stick during boot.
void initJoystick() {
  pinMode(JOY_SW_PIN, INPUT_PULLUP);
  btnStable = btnLastRead = digitalRead(JOY_SW_PIN);  // held at boot != a press
  btnChangeMs = millis();

  long sum = 0;
  for (int i = 0; i < 32; i++) { sum += analogRead(JOY_Y_PIN); delay(2); }
  joyCenter = sum / 32.0f;

  // A rest reading far from mid-scale means it's unplugged or was held.
  if (joyCenter < 300.0f || joyCenter > 724.0f) {
    Serial.print("WARNING: joystick center reads ");
    Serial.print(joyCenter, 0);
    Serial.println(" (expected ~512). Check VRY=15, 3.3V, GND. Using 512.");
    joyCenter = 512.0f;
  } else {
    Serial.print("Joystick center: ");
    Serial.println(joyCenter, 0);
  }
  joyRaw = joyCenter;
}

// Stick position -1..1, with deadband (0 = centered).
// Each side is scaled separately since the rest point isn't exactly 512.
float joystickNorm() {
  float x = (joyRaw >= joyCenter) ? (joyRaw - joyCenter) / (1023.0f - joyCenter)
                                  : (joyRaw - joyCenter) / joyCenter;
  if (JOY_INVERT) x = -x;
  if (fabsf(x) < JOY_DEADBAND) return 0.0f;
  x = (x - copysignf(JOY_DEADBAND, x)) / (1.0f - JOY_DEADBAND);  // no jump at deadband edge
  return constrain(x, -1.0f, 1.0f);
}

// Stick position -> fan angle [deg], scaled to +/-limit.
float joystickDeg() {
  return joystickNorm() * tune.limitDeg;
}

// Called every control step (200 Hz). Stick is ignored while PID is on.
void updateJoystick() {
  joyRaw += JOY_ALPHA * (analogRead(JOY_Y_PIN) - joyRaw);
  if (pidOn) return;
  if (exState != EX_OFF && exState != EX_MANUAL) return;   // exhibit: stick only in MANUAL

  float deg = joystickDeg();
  bool moved = fabsf(deg - joyLastDeg) >= JOY_CHANGE_DEG;
  bool returnedToCenter = (deg == 0.0f && joyLastDeg != 0.0f);
  if (joyApplyNow || moved || returnedToCenter) {
    joyApplyNow = false;
    joyLastDeg = deg;
    fanCmdDeg = deg;
    manualCounts = fanDegToCounts(deg);
  }
}


// ============================================================
// 10c. EXHIBIT MODE (science-center visitor sessions)
// ============================================================
//
// "exhibit on" lets the laptop page (ground/exhibit/index.html) run visitor
// sessions. The page shows a START MENU; the visitor picks with the
// joystick (tilt = move, button = pick) and the page sends one of:
//
//   go user   "You fly"          the visitor flies it, then it lands
//   go auto   "Computer flies"   the PID flies it, then it lands
//   go both   "You vs computer"  the visitor flies for 'excomp' s, then the
//                                computer flies for the same time; the page
//                                compares their scores
//   ("How it works" is page-only: no fan.)
//
// The Teensy runs the whole session once it starts (timing, fan, safety);
// the page only SHOWS it, from the "@S" telemetry lines. If the laptop
// dies, the session still ends safely here.
//
// While the exhibit waits in SLEEP the button does NOT start anything: it
// only counts presses ('btn' in the telemetry), because the page uses the
// button to work its menu. To run without the page, type 'go user' etc.
//
//   SLEEP    fan off, rocket on a guard, page shows the menu.
//   SPINUP   EDF ramps to 'exthr' (4 %/s). Fan held CENTERED, PID off, so
//            the rocket stays on its guard (centered thrust runs along the
//            body, through the pivot: no torque). At full throttle ->
//              user / both -> MANUAL,   auto -> AUTO
//   MANUAL   the VISITOR flies it: the joystick tilts the fan. They have
//            to stand it up themselves.
//              user: until they press the button again (ignored for the
//                    first EX_MIN_MANUAL_MS, so a double-press doesn't skip
//                    their turn), or 'exman' s (60) at most, so a visitor
//                    who walks away doesn't leave the fan running -> LANDING
//              both: exactly 'excomp' s, button ignored (a fair race) -> AUTO
//   AUTO     PID ON, the computer flies it toward 'ref' (0 = upright).
//              auto: 'exauto' s (10)        both: 'excomp' s (15)  -> LANDING
//   LANDING  EDF ramps down by itself. PID ON (the computer lands it, in
//            every mode) as long as the thrust allows. The page shows the
//            results here. Fan stopped -> back to SLEEP (fan centered).
//
// Score: time within EX_UPRIGHT_DEG of upright, as a share of the visitor's
// time in MANUAL, and of the computer's time in AUTO. The page also works
// out overshoot / settling time / rise time from the telemetry.
//
// What ends a session early:
//   - anything that zeroes the EDF target (stop, trip angle, IMU fault)
//                                       -> SLEEP (exhibit stays on)
//   - estop / disarm, USB serial lost   -> OFF
//   - an operator manual command (pid, servo, l / c / r, throttle)
//                                       -> OFF (the operator took over)
//
// With the exhibit on, the joystick only moves the fan in MANUAL. (Its
// position is still reported, 'joy', so the page can use it for the menu.)
// The throttle has NO default: 'exthr' must be set (the % that actually
// holds the rocket up, found by testing), and is capped at MAX_THROTTLE.
// Exhibit settings are NOT saved in EEPROM; the page re-sends them on connect.

// (ExState / ExMode and their names are up in section 6: the Arduino IDE
// puts its auto-generated function prototypes above the first function, so
// a type used in a function's arguments has to be declared before that.)

const unsigned long EX_MIN_MANUAL_MS = 1000;  // button ignored this long into MANUAL
const float EX_UPRIGHT_DEG = 10.0f;   // counts as upright for the score

// LANDING lean: while the fan ramps down, the PID's goal slides from where
// the rocket is to this far over, at EX_LAND_LEAN_DPS, so the rocket is
// steered onto a guard instead of being held upright (where the wires can
// keep it balanced after the fan stops). The goal is a bit PAST the guard
// (guards are at about -30 / +30) so the fan presses it onto the guard.
// Keep it under the trip angle ('trip', default 45) or the EDF cuts out early.
const float EX_LAND_LEAN_DEG = 35.0f;   // how far over to aim [deg]
const float EX_LAND_LEAN_DPS = 30.0f;   // how fast the goal slides over [deg/s]
const float EX_LAND_LEFT_DEG = 10.0f;   // already past this on the LEFT (+) side:
                                        // land on the left guard instead of
                                        // dragging it all the way across
float exLandTarget = 0.0f;       // where LANDING is aiming [deg]
float exRefBeforeLand = 0.0f;    // 'ref' to put back after LANDING

unsigned long exStateMs = 0;     // millis() when the current state started
unsigned long exUpMs = 0;        // visitor's upright time this session [ms]
unsigned long exManMs = 0;       // visitor's time in MANUAL this session [ms]
unsigned long exAutoUpMs = 0;    // computer's upright time this session [ms]
unsigned long exBtnCount = 0;    // joystick button presses since boot (menu)
float exThrottle = 0.0f;         // 0 = not set yet ('exthr')
float exManualS = 60.0f;         // 'exman': MAX visitor time ("You fly")
float exAutoS = 10.0f;           // 'exauto': computer's time ("Computer flies")
float exCompS = 15.0f;           // 'excomp': EACH turn in "You vs computer"

// Telemetry for the exhibit page ('tele on')
bool teleOn = false;
unsigned long lastTele = 0;

// States where the EDF is supposed to be running at exthr.
bool exRunning() { return exState == EX_SPINUP || exState == EX_MANUAL || exState == EX_AUTO; }

// How long a timed state lasts at most [ms] in the current mode (0 = not timed).
unsigned long exDurationMs(ExState s) {
  float secs = 0.0f;
  if (s == EX_MANUAL) secs = (exMode == EXM_BOTH) ? exCompS : exManualS;
  if (s == EX_AUTO)   secs = (exMode == EXM_BOTH) ? exCompS : exAutoS;
  return (unsigned long)(secs * 1000.0f);
}

// Switch state and do the one-time action for the new state.
// Prints "EXHIBIT: <STATE>" (and why) so the Serial Monitor shows it too.
void exEnter(ExState s, const char *why) {
  // Leaving LANDING (fan stopped, stop, e-stop, USB lost ...): put the
  // normal setpoint back.
  if (exState == EX_LANDING && s != EX_LANDING) refDeg = exRefBeforeLand;
  exState = s;
  exStateMs = millis();
  Serial.print("EXHIBIT: ");
  Serial.print(EX_NAMES[s]);
  if (why) { Serial.print(" ("); Serial.print(why); Serial.print(")"); }
  Serial.println();

  switch (s) {
    case EX_OFF:
    case EX_SLEEP:
      // Ramped stop. If the PID is on it keeps holding the rocket while the
      // fan spins down (switched off in SLEEP once the fan has stopped).
      if (targetPulse > ESC_MIN_US) stopEDF("exhibit");
      if (!pidOn) setPID(false);        // the visitor had the fan: center it
      break;
    case EX_LANDING:
      // The computer lands it: PID on (it already is after AUTO) while the
      // fan ramps down, and it leans the rocket over onto a guard (see
      // EX_LAND_LEAN_DEG) so it doesn't stay balanced when the fan stops.
      if (targetPulse > ESC_MIN_US) stopEDF("exhibit: session over");
      if (!pidOn) setPID(true);
      exRefBeforeLand = refDeg;
      exLandTarget = (thetaDeg > EX_LAND_LEFT_DEG) ? EX_LAND_LEAN_DEG : -EX_LAND_LEAN_DEG;
      // Start the goal where the rocket IS (no jerk back toward upright),
      // but never past the target.
      refDeg = (exLandTarget < 0.0f) ? max(thetaDeg, exLandTarget) : min(thetaDeg, exLandTarget);
      integral = 0.0f;
      Serial.print("EXHIBIT: landing, leaning it onto the ");
      Serial.println(exLandTarget < 0.0f ? "right arm" : "left guard");
      break;
    case EX_SPINUP:
      setPID(false);                    // fan centered while it spins up
      exUpMs = exManMs = exAutoUpMs = 0;
      setThrottleTarget(exThrottle);
      break;
    case EX_MANUAL:
      setPID(false);
      joyApplyNow = true;               // the stick takes the fan right away
      break;
    case EX_AUTO:
      setPID(true);
      break;
    default:
      break;
  }
}

// Start a session in mode m ('go user' / 'go auto' / 'go both'). SLEEP only.
void exStart(ExMode m, const char *source) {
  if (exState != EX_SLEEP) {
    Serial.print("EXHIBIT: can't start, ");
    Serial.println(exState == EX_LANDING ? "still landing (wait for the fan to stop)." : "a session is already running.");
    return;
  }
  const char *why = notReadyReason();
  if (why) { Serial.print("EXHIBIT: can't start, "); Serial.println(why); return; }
  exMode = m;
  Serial.print("EXHIBIT: mode ");
  Serial.println(EXM_NAMES[m]);
  exEnter(EX_SPINUP, source);
}

// Joystick button while the exhibit is on. (exBtnCount is counted in
// onButtonPress, for every press: the page's menu watches it.)
void exButtonPressed() {
  if (exState == EX_MANUAL && exMode == EXM_USER && millis() - exStateMs >= EX_MIN_MANUAL_MS) {
    exEnter(EX_LANDING, "visitor done");   // "You fly": the visitor ends it
  }
  // SLEEP: the page's menu uses it.  "You vs computer" MANUAL: timed, ignored.
  // SPINUP / AUTO / LANDING: ignored.
}

// 'exhibit on': needs zeroed + IMU + a throttle; arms the EDF itself.
void exTurnOn() {
  if (exThrottle <= 0.0f) {
    Serial.println("ERROR: set 'exthr <percent>' first: the throttle that holds it up.");
    return;
  }
  const char *why = notReadyReason();
  if (why) { Serial.print("ERROR: "); Serial.println(why); return; }
  if (edfSpinning()) { Serial.println("ERROR: 'stop' the EDF first."); return; }
  if (!armed) {
    if (millis() < ESC_ARM_WAIT_MS) { Serial.println("ERROR: ESC still starting, wait."); return; }
    armed = true;
    Serial.println("EDF ARMED (by 'exhibit on').");
  }
  exEnter(EX_SLEEP, "exhibit on");
  Serial.println("Pick a mode on the exhibit page, or type: go user / go auto / go both.");
}

void exPrintScore() {
  Serial.print("EXHIBIT: score (");
  Serial.print(EXM_NAMES[exMode]);
  Serial.print("):");
  if (exMode != EXM_AUTO) {
    Serial.print(" visitor upright "); Serial.print(exUpMs / 1000.0f, 1);
    Serial.print(" of "); Serial.print(exManMs / 1000.0f, 1); Serial.print(" s");
  }
  if (exMode != EXM_USER) {
    Serial.print(" computer upright "); Serial.print(exAutoUpMs / 1000.0f, 1);
    Serial.print(" of "); Serial.print(exDurationMs(EX_AUTO) / 1000.0f, 1); Serial.print(" s");
  }
  Serial.println();
}

// Called every control step (200 Hz), after the safety checks.
void updateExhibit() {
  if (exState == EX_OFF) return;
  unsigned long inState = millis() - exStateMs;

  // Something outside the exhibit stopped things: end the session.
  if (!Serial)  { exEnter(EX_OFF, "USB serial lost"); return; }
  if (!armed)   { exEnter(EX_OFF, "disarmed"); return; }
  if (exRunning() && targetPulse == ESC_MIN_US) { exEnter(EX_SLEEP, "EDF stopped"); return; }

  const unsigned long stepMs = LOOP_US / 1000;
  bool upright = fabsf(thetaDeg) < EX_UPRIGHT_DEG;

  switch (exState) {
    case EX_SLEEP:
      if (pidOn && !edfSpinning()) setPID(false);   // fan stopped: center it
      break;

    case EX_SPINUP:
      if (currentPulse >= targetPulse) exEnter(exMode == EXM_AUTO ? EX_AUTO : EX_MANUAL, nullptr);
      break;

    case EX_MANUAL:
      exManMs += stepMs;
      if (upright) exUpMs += stepMs;
      if (inState >= exDurationMs(EX_MANUAL)) {
        if (exMode == EXM_BOTH) {
          exEnter(EX_AUTO, "computer's turn");
        } else {
          exEnter(EX_LANDING, "visitor time limit");
          exPrintScore();
        }
      }
      break;

    case EX_AUTO:
      if (upright) exAutoUpMs += stepMs;
      if (inState >= exDurationMs(EX_AUTO)) {
        exEnter(EX_LANDING, nullptr);
        exPrintScore();
      }
      break;

    case EX_LANDING: {
      // Slide the goal over toward the guard (see EX_LAND_LEAN_DEG).
      float stepDeg = EX_LAND_LEAN_DPS * DT;
      if (refDeg < exLandTarget) refDeg = min(refDeg + stepDeg, exLandTarget);
      else                       refDeg = max(refDeg - stepDeg, exLandTarget);
      if (!edfSpinning()) exEnter(EX_SLEEP, nullptr);   // fan stopped: ready again
      break;
    }

    default:
      break;
  }
}

void printExhibitSettings() {
  Serial.print("Exhibit: "); Serial.print(exState == EX_OFF ? "OFF" : "ON");
  Serial.print(" state="); Serial.print(EX_NAMES[exState]);
  Serial.print(" mode=");  Serial.print(EXM_NAMES[exMode]);
  Serial.print(" exthr=");  Serial.print(exThrottle, 1);
  Serial.print(" exman=");  Serial.print(exManualS, 0);
  Serial.print(" exauto="); Serial.print(exAutoS, 0);
  Serial.print(" excomp="); Serial.println(exCompS, 0);
}

// One machine-readable line for the exhibit page (20 per second, 'tele on'):
// @S,ms,state,left_ms,tilt,rate,fan_cmd,edf_pct,edf_target,pid,armed,zeroed,
//    imu,hall,visitor_up_ms,computer_up_ms,visitor_ms,auto_ms,exthr,joy_deg,
//    mode,btn,ref,joy
// left_ms    = time left in MANUAL (until the limit) or AUTO, else 0.
// visitor_ms = the visitor's time in MANUAL so far (their score's total).
// auto_ms    = how long the computer's turn is in the current mode.
// mode       = USER / AUTO / BOTH (the last session's mode while in SLEEP).
// btn        = joystick button presses since boot; the page's menu watches
//              it go up, so a press is never missed between two lines.
// ref        = the goal tilt the PID aims for [deg] (the graph's goal line).
// joy        = stick position, -1..1 (deadband applied), for the menu.
// The page checks the field count: keep this order, add new fields at the END.
void printTelemetry() {
  float pct = 100.0f * (currentPulse - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US);
  unsigned long dur = exDurationMs(exState), inState = millis() - exStateMs;
  unsigned long left = (dur > inState) ? dur - inState : 0;
  Serial.print("@S,");
  Serial.print(millis());              Serial.print(',');
  Serial.print(EX_NAMES[exState]);     Serial.print(',');
  Serial.print(left);                  Serial.print(',');
  Serial.print(thetaDeg, 2);           Serial.print(',');
  Serial.print(rateDps, 1);            Serial.print(',');
  Serial.print(fanCmdDeg, 1);          Serial.print(',');
  Serial.print(pct, 1);                Serial.print(',');
  Serial.print(targetThrottle, 1);     Serial.print(',');
  Serial.print(pidOn ? 1 : 0);         Serial.print(',');
  Serial.print(armed ? 1 : 0);         Serial.print(',');
  Serial.print(zeroed ? 1 : 0);        Serial.print(',');
  Serial.print(imuOK ? 1 : 0);         Serial.print(',');
  Serial.print(hallOnArm() ? 1 : 0);   Serial.print(',');
  Serial.print(exUpMs);                Serial.print(',');
  Serial.print(exAutoUpMs);            Serial.print(',');
  Serial.print(exManMs);               Serial.print(',');
  Serial.print(exDurationMs(EX_AUTO)); Serial.print(',');
  Serial.print(exThrottle, 1);         Serial.print(',');
  Serial.print(joystickDeg(), 1);      Serial.print(',');
  Serial.print(EXM_NAMES[exMode]);     Serial.print(',');
  Serial.print(exBtnCount);            Serial.print(',');
  Serial.print(refDeg, 1);             Serial.print(',');
  Serial.println(joystickNorm(), 2);
}

void onButtonPress() {
  exBtnCount++;                                         // for the page's menu
  if (exState != EX_OFF) { exButtonPressed(); return; } // exhibit: see 10c
  if (!pidOn) {
    const char *why = notReadyReason();
    if (why) { Serial.print("Button: can't start PID, "); Serial.println(why); return; }
    setPID(true);
    Serial.println("Button: PID ON (AUTOMATIC). Joystick ignored.");
  } else {
    setPID(false);
    joyApplyNow = true;
    Serial.println("Button: PID OFF (MANUAL). Joystick controls the fan.");
  }
}

// Debounced; toggles on the press (HIGH -> LOW), not on release.
void updateButton() {
  int r = digitalRead(JOY_SW_PIN);
  unsigned long now = millis();
  if (r != btnLastRead) { btnLastRead = r; btnChangeMs = now; }
  if (now - btnChangeMs >= JOY_DEBOUNCE_MS && r != btnStable) {
    btnStable = r;
    if (btnStable == LOW) onButtonPress();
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
  if (t.magic == TUNE_MAGIC_V1 || t.magic == TUNE_MAGIC_V2) t.magic = TUNE_MAGIC;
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
  Serial.print(" axis="); Serial.print("XYZ"[tune.axis]);
  Serial.print(" arm="); Serial.println(REST_ARM_DEG, 1);
}

void printStatus() {
  float pct = 100.0f * (currentPulse - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US);
  Serial.print("Tilt: ");     Serial.print(thetaDeg, 1);
  Serial.print(" | Rate: ");  Serial.print(rateDps, 0);
  Serial.print(" | Fan cmd: "); Serial.print(fanCmdDeg, 1);
  Serial.print(" | Servo: "); Serial.print(servoCounts);
  Serial.print(" | Mode: ");  Serial.print(pidOn ? "AUTO (PID)" : "MANUAL");
  Serial.print(" | Joy: ");   Serial.print(joystickDeg(), 1);
  Serial.print(" | Zeroed: "); Serial.print(!zeroed ? "NO" : zeroWasRest ? "arm" : "upright");
  Serial.print(" | Hall: ");   Serial.print(hallOnArm() ? "ARM" : "-");
  Serial.print(" | EDF: ");   Serial.print(pct, 1);
  Serial.print("% -> ");      Serial.print(targetThrottle, 1);
  Serial.print("% | Armed: "); Serial.print(armed ? "YES" : "NO");
  if (exState != EX_OFF) { Serial.print(" | Exhibit: "); Serial.print(EX_NAMES[exState]); }
  Serial.println();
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
  Serial.println("JOYSTICK:");
  Serial.println("  button          toggle PID on (AUTO) / off (MANUAL)");
  Serial.println("  stick Y         MANUAL only: tilts the fan, +/-limit");
  Serial.println("SERVO (turns PID off):");
  Serial.println("  l / c / r       fan to -limit / center / +limit");
  Serial.println("  servo 5         fan to 5 deg");
  Serial.println("CONTROL:");
  Serial.println("  pid on / off    angle control on / off (off = center)");
  Serial.println("  kp 2.5          set gains live (any time)");
  Serial.println("  ki 0.5");
  Serial.println("  kd 0.3");
  Serial.println("  ref 0           setpoint tilt, deg (-10..10)");
  Serial.println("  limit 24        max fan tilt, deg (1..90)");
  Serial.println("  trip 30         stop EDF past this tilt, deg");
  Serial.println("  flip            reverse servo direction");
  Serial.println("  trim 10         shift servo center, counts (-100..100)");
  Serial.println("  axis z          IMU axis it pivots about (x/y/z)");
  Serial.print  ("ZEROING (rocket on the RIGHT arm = "); Serial.print(REST_ARM_DEG, 1); Serial.println(" deg):");
  Serial.println("  (at boot)       zeroes itself: power up ON THE ARM, hands off");
  Serial.println("  zero            re-zero now: resting on the RIGHT arm, still");
  Serial.println("                  (needs Hall = on arm; auto only at power-up)");
  Serial.println("  zero force      same, but skip the Hall / angle checks");
  Serial.println("  zero up         old way: hold UPRIGHT + still (re-measuring)");
  Serial.println("EDF:");
  Serial.println("  arm             unlock throttle");
  Serial.print  ("  throttle 15     ramp to 15% (0.."); Serial.print(MAX_THROTTLE, 0); Serial.println(")");
  Serial.println("  stop            ramp down to 0 (normal stop)");
  Serial.println("  estop / disarm  INSTANT cut (emergency only)");
  Serial.println("EXHIBIT (visitor sessions, see section 10c):");
  Serial.println("  exthr 35        exhibit throttle, % (must be set first)");
  Serial.println("  exman 60        'You fly': MAX visitor time, s (10..300)");
  Serial.println("  exauto 10       'Computer flies': computer's time, s (3..60)");
  Serial.println("  excomp 15       'You vs computer': EACH turn, s (5..60)");
  Serial.println("  exhibit on/off  sessions from the page's menu (arms the EDF) / normal");
  Serial.println("  exhibit         show exhibit settings");
  Serial.println("  go user         start 'You fly' (button again = done)");
  Serial.println("  go auto         start 'Computer flies'");
  Serial.println("  go both         start 'You vs computer'");
  Serial.println("  tele on/off     @S lines for the exhibit page, 20 per second");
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

  // ---- a manual control command while the exhibit is on: the operator
  //      takes over, so the exhibit turns off first (fan ramps down) ----
  if (exState != EX_OFF &&
      (!strcmp(cmd, "pid") || !strcmp(cmd, "servo") || !strcmp(cmd, "throttle") ||
       !strcmp(cmd, "l") || !strcmp(cmd, "c") || !strcmp(cmd, "r"))) {
    exEnter(EX_OFF, "operator command");
  }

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
      const char *why = notReadyReason();
      if (why) { Serial.print("ERROR: "); Serial.println(why); return; }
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
    setPID(false);
    if (!strcmp(arg, "up")) zeroUpright();
    else if (!strcmp(arg, "force")) zeroOnRest(true);
    else if (*arg == '\0') zeroOnRest(false);
    else Serial.println("ERROR: zero / zero force / zero up");
  }

  // ---- EDF ----
  else if (!strcmp(cmd, "arm")) {
    if (millis() < ESC_ARM_WAIT_MS) { Serial.println("ERROR: ESC still starting, wait."); return; }
    if (edfSpinning()) { Serial.println("ERROR: Throttle must be at zero."); return; }
    const char *why = notReadyReason();
    if (why) { Serial.print("ERROR: "); Serial.println(why); return; }
    armed = true;
    Serial.print("EDF ARMED. 'throttle <0-"); Serial.print(MAX_THROTTLE, 0);
    Serial.println(">' to spin, 'stop' to ramp down.");
  }
  else if (!strcmp(cmd, "throttle")) {
    if (!hasNum || v < 0.0f || v > MAX_THROTTLE) {
      Serial.print("ERROR: throttle 0 through "); Serial.println(MAX_THROTTLE, 0);
      return;
    }
    setThrottleTarget(v);
  }
  else if (!strcmp(cmd, "stop")) {
    stopEDF("command");
  }

  // ---- exhibit ----
  else if (!strcmp(cmd, "exhibit")) {
    if (!strcmp(arg, "on"))        exTurnOn();
    else if (!strcmp(arg, "off"))  { if (exState != EX_OFF) exEnter(EX_OFF, "exhibit off"); }
    else if (*arg != '\0')         { Serial.println("ERROR: exhibit on / exhibit off"); return; }
    printExhibitSettings();
  }
  else if (!strcmp(cmd, "exthr")) {
    if (!hasNum || v <= 0.0f || v > MAX_THROTTLE) {
      Serial.print("ERROR: exthr 1 through "); Serial.println(MAX_THROTTLE, 0);
      return;
    }
    exThrottle = v;
    if (exRunning()) setThrottleTarget(exThrottle);   // live change mid-session
    printExhibitSettings();
  }
  else if (!strcmp(cmd, "exman") || !strcmp(cmd, "exauto") || !strcmp(cmd, "excomp")) {
    // exman 10..300 (visitor's max, "You fly"), exauto 3..60 ("Computer
    // flies"), excomp 5..60 (each turn in "You vs computer")
    char which = cmd[2];   // 'm', 'a' or 'c'
    float lo = (which == 'm') ? 10 : (which == 'a') ? 3 : 5;
    float hi = (which == 'm') ? 300 : 60;
    if (!hasNum || v < lo || v > hi) {
      Serial.print("ERROR: "); Serial.print(cmd); Serial.print(" ");
      Serial.print(lo, 0); Serial.print(".."); Serial.println(hi, 0);
      return;
    }
    if (which == 'm') exManualS = v; else if (which == 'a') exAutoS = v; else exCompS = v;
    printExhibitSettings();
  }
  else if (!strcmp(cmd, "go")) {
    if (exState == EX_OFF) { Serial.println("ERROR: 'exhibit on' first."); return; }
    if (*arg == '\0' || !strcmp(arg, "user")) exStart(EXM_USER, "go user");
    else if (!strcmp(arg, "auto"))          exStart(EXM_AUTO, "go auto");
    else if (!strcmp(arg, "both"))          exStart(EXM_BOTH, "go both");
    else Serial.println("ERROR: go user / go auto / go both");
  }
  else if (!strcmp(cmd, "tele")) {
    if (!strcmp(arg, "on")) teleOn = true;
    else if (!strcmp(arg, "off")) teleOn = false;
    else { Serial.println("ERROR: tele on / tele off"); return; }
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

  pinMode(HALL_PIN, INPUT_PULLUP);   // Hall latch output is open-drain
  delay(5);
  hallLast = digitalRead(HALL_PIN);

  imuOK = initializeIMU();
  if (imuOK) {
    delay(100);
    // Right after power-up the latch is fresh: LOW really means "on the arm"
    if (hallOnArm()) {
      if (!zeroOnRest(true)) {          // moving? keep retrying for a few seconds
        autoZeroPending = true;
        hallEdgeMs = millis();
        autoZeroNextMs = millis() + 1000;
      }
    } else {
      Serial.println("Hall sensor: NOT on the right arm. Rest it there and type 'zero'.");
    }
  } else {
    Serial.println("ERROR: MPU6050 not found. Check SDA=18, SCL=19, 3.3V, GND.");
  }

  initJoystick();

  // Center the servo (through trim) and hold there
  manualCounts = fanDegToCounts(0.0f);
  sendServo(manualCounts);

  printHelp();
  Serial.println("Ready. MANUAL mode (PID OFF): joystick moves the fan, button starts PID.");
  if (!zeroed) Serial.println("NOT ZEROED: rest it on the RIGHT arm, hands off, and type 'zero'.");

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
  updateButton();
  updateHall();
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
        Serial.println("Fix the IMU wiring, rest it on the arm, then type 'zero'.");
      }
    }

    if (pidOn && imuOK) updatePID();

    // Safety: tipped too far with the EDF running -> ramp down, PID off
    if (pidOn && edfSpinning() && fabsf(thetaDeg) > tune.tripDeg) {
      stopEDF("tilt past trip angle");
      setPID(false);
    }

    updateExhibit();    // visitor session timing (does nothing if exhibit off)

    updateJoystick();   // MANUAL mode only; ignored while PID is on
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
  if (teleOn && now - lastTele >= 50) {
    lastTele = now;
    printTelemetry();
  }

  // Discard anything the BusLinker sends back (echo of our own packets)
  while (Serial2.available() > 0) Serial2.read();
}
