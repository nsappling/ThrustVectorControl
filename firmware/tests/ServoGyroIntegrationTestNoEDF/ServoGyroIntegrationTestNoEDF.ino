#include <Arduino.h>
#include <Wire.h>

/*
 * ============================================================
 * TVC ROCKET - SERVO + IMU ONLY (NO EDF/ESC)
 * ============================================================
 *
 * This is a trimmed version of the full integrated controller
 * (servo + IMU + EDF/ESC) with ALL EDF/ESC code removed, for
 * bench testing before the EDF/ESC is physically wired up.
 * Once that hardware is ready, pull the throttle-ramp logic
 * back in from the full integrated sketch.
 *
 * HARDWARE:
 *   Teensy 4.1
 *   MPU6050 / GY-521 IMU
 *   HiWonder HTD-30H serial bus servo
 *   HiWonder BusLinker
 *   (EDF / ESC: NOT USED in this sketch)
 *
 * FEATURES:
 *   - Manual servo positioning
 *   - Gyroscope-responsive servo positioning
 *   - Adjustable gyro gain
 *   - Live status output
 *
 * IMPORTANT:
 *   Gyro control uses angular VELOCITY, not absolute tilt.
 *   This is not a complete stabilization controller.
 *
 * ============================================================
 * WIRING
 * ============================================================
 *
 * MPU6050:
 *   VCC -> Teensy 3.3V
 *   GND -> Teensy GND
 *   SDA -> Teensy pin 18
 *   SCL -> Teensy pin 19
 *
 * BUSLINKER:
 *   RX  -> Teensy pin 8 (TX2)
 *   TX  -> Teensy pin 7 (RX2)
 *   GND -> Teensy GND
 *
 *   IMPORTANT: this sketch wires the BusLinker on Serial2 (pins 7/8),
 *   matching the integrated sketch this was trimmed from -- but
 *   docs/icd/servo_bus.md still describes Serial1 (pins 0/1) through
 *   a level shifter. Confirm which is actually correct (and whether a
 *   level shifter is in the circuit) before powering this up -- see
 *   the discussion already flagged for this discrepancy.
 *
 *   BusLinker jumpers: Servo + TTL (previously tested configuration).
 *
 *   Servo power must NOT come from Teensy pins -- same brownout/
 *   damage risk as any high-current servo. Use a separate supply,
 *   ground tied back to the Teensy's GND.
 */

// ============================================================
// 1. HARDWARE CONFIGURATION
// ============================================================

// HiWonder servo ID
const uint8_t SERVO_ID = 1;

// MPU6050 I2C address
const uint8_t MPU_ADDR = 0x68;


// ============================================================
// 2. HIWONDER SERVO SETTINGS
// ============================================================

// HiWonder servo position units
const int SERVO_CENTER = 500;
const int SERVO_MIN = 400;
const int SERVO_MAX = 600;

// Requested movement duration
const uint16_t SERVO_MOVE_MS = 200;

// Last commanded servo position
int servoPosition = SERVO_CENTER;

// Whether gyro controls the servo
bool gyroControlEnabled = false;

// Servo response gain
float gyroGain = 0.15f;

// Reverse this to -1 if servo responds in wrong direction
const int CONTROL_DIRECTION = 1;

// Gyro control update interval
const unsigned long SERVO_UPDATE_MS = 20;

unsigned long lastServoUpdate = 0;


// ============================================================
// 3. IMU SETTINGS
// ============================================================

// Most recent Z-axis angular velocity
float gyroZ = 0.0f;

// Offset measured while stationary
float gyroZBias = 0.0f;

// Whether IMU initialized successfully
bool imuConnected = false;


// ============================================================
// 4. STATUS OUTPUT
// ============================================================

const unsigned long STATUS_INTERVAL_MS = 500;

unsigned long lastStatusPrint = 0;


// ============================================================
// 5. NONBLOCKING SERIAL INPUT
// ============================================================

/*
 * Read commands one character at a time.
 *
 * This avoids waiting inside readStringUntil(),
 * which could delay IMU updates.
 */

char commandBuffer[64];

size_t commandLength = 0;


// ============================================================
// 6. HIWONDER SERVO MOVEMENT
// ============================================================

void moveServo(int requestedPosition) {

  // Enforce safe software position limits
  int position = constrain(
    requestedPosition,
    SERVO_MIN,
    SERVO_MAX
  );

  // No need to resend the same position
  if (position == servoPosition) {
    return;
  }

  // HiWonder serial command packet
  uint8_t packet[10] = {
    0x55,
    0x55,
    SERVO_ID,
    0x07,
    0x01,
    (uint8_t)(position & 0xFF),
    (uint8_t)(position >> 8),
    (uint8_t)(SERVO_MOVE_MS & 0xFF),
    (uint8_t)(SERVO_MOVE_MS >> 8),
    0x00
  };

  // Calculate checksum
  uint16_t sum = 0;

  for (int i = 2; i < 9; i++) {
    sum += packet[i];
  }

  packet[9] = (uint8_t)(~sum);

  // Send command to BusLinker
  Serial2.write(packet, sizeof(packet));

  // Save last commanded position
  servoPosition = position;
}


// ============================================================
// 7. INITIALIZE MPU6050
// ============================================================

bool initializeIMU() {

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Set gyro to +/-250 degrees/second
  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x1B);
  Wire.write(0x00);

  return Wire.endTransmission() == 0;
}


// ============================================================
// 8. READ Z-AXIS GYROSCOPE
// ============================================================

bool readGyroZ(float &value) {

  // Point to Z-axis gyro registers
  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x47);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  // Read two bytes
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2, true) != 2) {
    return false;
  }

  // Combine high and low bytes
  int16_t raw =
    (Wire.read() << 8) | Wire.read();

  // Convert raw measurement to degrees/second
  value = raw / 131.0f;

  return true;
}


// ============================================================
// 9. CALIBRATE GYROSCOPE
// ============================================================

/*
 * Keep rocket stationary during this step.
 *
 * Collect 200 readings and calculate average offset.
 */

bool calibrateGyro() {

  Serial.println("Calibrating gyro...");
  Serial.println("Keep the rocket stationary.");

  float sum = 0.0f;
  int validSamples = 0;

  for (int i = 0; i < 200; i++) {

    float reading;

    if (readGyroZ(reading)) {

      sum += reading;

      validSamples++;
    }

    delay(5);
  }

  if (validSamples < 190) {

    Serial.println("ERROR: Gyro calibration failed.");

    return false;
  }

  gyroZBias = sum / validSamples;

  Serial.print("Gyro bias: ");
  Serial.println(gyroZBias, 4);

  return true;
}


// ============================================================
// 10. UPDATE GYRO AND SERVO
// ============================================================

/*
 * Read the rocket's angular velocity.
 *
 * If gyro control is enabled:
 *
 * correction = gain * angular velocity
 *
 * servo target = center - correction
 *
 * This is RATE feedback, not angle feedback.
 */

void updateGyroControl() {

  float rawGyroZ;

  // Read sensor
  if (!readGyroZ(rawGyroZ)) {

    imuConnected = false;

    gyroControlEnabled = false;

    // Fault response: disable gyro control and center the servo
    // (no EDF/throttle to reset in this sketch)
    moveServo(SERVO_CENTER);

    Serial.println("ERROR: MPU6050 communication lost.");

    return;
  }

  // Remove stationary offset
  gyroZ = rawGyroZ - gyroZBias;

  // Manual servo mode: don't change position
  if (!gyroControlEnabled) {
    return;
  }

  float rate = gyroZ;

  // Ignore very small rotation rates
  if (fabsf(rate) < 1.0f) {
    rate = 0.0f;
  }

  // Proportional rate correction
  int correction = roundf(
    CONTROL_DIRECTION * gyroGain * rate
  );

  // Calculate servo position
  int targetPosition =
    SERVO_CENTER - correction;

  // Apply servo movement limits
  targetPosition = constrain(
    targetPosition,
    SERVO_MIN,
    SERVO_MAX
  );

  // Send servo position
  moveServo(targetPosition);
}


// ============================================================
// 11. PRINT SYSTEM STATUS
// ============================================================

void printStatus() {

  Serial.print("Gyro Z: ");
  Serial.print(gyroZ, 2);
  Serial.print(" deg/s");

  Serial.print(" | Servo: ");
  Serial.print(servoPosition);

  Serial.print(" | Gyro control: ");
  Serial.print(gyroControlEnabled ? "ON" : "OFF");

  Serial.print(" | Gain: ");
  Serial.println(gyroGain, 2);
}


// ============================================================
// 12. HELP MENU
// ============================================================

void printHelp() {

  Serial.println();
  Serial.println("========== SERVO + IMU COMMANDS ==========");

  Serial.println();
  Serial.println("SERVO:");
  Serial.println("l             Servo position 400");
  Serial.println("c             Servo position 500");
  Serial.println("r             Servo position 600");

  Serial.println();
  Serial.println("GYROSCOPE:");
  Serial.println("gyro on       Enable gyro response");
  Serial.println("gyro off      Disable gyro response");
  Serial.println("gain 0.3      Set gyro gain to 0.3");
  Serial.println("gain 0.5      Set gyro gain to 0.5");

  Serial.println();
  Serial.println("GENERAL:");
  Serial.println("stop          Disable gyro control, center servo");
  Serial.println("status        Print current status");
  Serial.println("help          Show commands");

  Serial.println();
  Serial.println("EDF/ESC not included in this sketch.");
  Serial.println("===========================================");
}


// ============================================================
// 13. HANDLE SERIAL COMMANDS
// ============================================================

void handleCommand(String command) {

  command.trim();
  command.toLowerCase();

  if (command.length() == 0) {
    return;
  }

  // ----------------------------------------------------------
  // GENERAL SAFETY RESET (disable gyro control, center servo)
  // ----------------------------------------------------------

  if (command == "stop") {

    gyroControlEnabled = false;

    moveServo(SERVO_CENTER);

    Serial.println("Gyro control disabled, servo centered.");

    return;
  }

  // ----------------------------------------------------------
  // MANUAL SERVO CONTROL
  // ----------------------------------------------------------

  if (command == "l") {

    gyroControlEnabled = false;

    moveServo(SERVO_MIN);

    Serial.println("Servo commanded LEFT.");
  }

  else if (command == "c") {

    gyroControlEnabled = false;

    moveServo(SERVO_CENTER);

    Serial.println("Servo commanded CENTER.");
  }

  else if (command == "r") {

    gyroControlEnabled = false;

    moveServo(SERVO_MAX);

    Serial.println("Servo commanded RIGHT.");
  }

  // ----------------------------------------------------------
  // GYRO CONTROL
  // ----------------------------------------------------------

  else if (command == "gyro on") {

    if (!imuConnected) {

      Serial.println("ERROR: MPU6050 unavailable.");

      return;
    }

    gyroControlEnabled = true;

    Serial.println("Gyro servo response ENABLED.");
  }

  else if (command == "gyro off") {

    gyroControlEnabled = false;

    moveServo(SERVO_CENTER);

    Serial.println("Gyro servo response DISABLED.");
  }

  // ----------------------------------------------------------
  // GYRO GAIN
  // ----------------------------------------------------------

  else if (command.startsWith("gain ")) {

    String value = command.substring(5);
    value.trim();

    float requestedGain = value.toFloat();

    if (requestedGain < 0.0f || requestedGain > 1.0f) {

      Serial.println("ERROR: Gain must be 0.0 to 1.0.");

      return;
    }

    gyroGain = requestedGain;

    Serial.print("Gyro gain set to ");
    Serial.println(gyroGain, 3);
  }

  // ----------------------------------------------------------
  // STATUS AND HELP
  // ----------------------------------------------------------

  else if (command == "status") {

    printStatus();
  }

  else if (command == "help") {

    printHelp();
  }

  else {

    Serial.println("Unknown command. Type 'help'.");
  }
}


// ============================================================
// 14. NONBLOCKING SERIAL COMMAND READER
// ============================================================

void readSerialCommands() {

  while (Serial.available() > 0) {

    char incoming = Serial.read();

    // Ignore carriage return
    if (incoming == '\r') {
      continue;
    }

    // Newline means command is complete
    if (incoming == '\n') {

      commandBuffer[commandLength] = '\0';

      handleCommand(String(commandBuffer));

      commandLength = 0;

      continue;
    }

    // Store character if there is room
    if (commandLength < sizeof(commandBuffer) - 1) {

      commandBuffer[commandLength] = incoming;

      commandLength++;
    }

    else {

      commandLength = 0;

      Serial.println("ERROR: Command too long.");
    }
  }
}


// ============================================================
// 15. SETUP
// ============================================================

void setup() {

  // Computer USB Serial Monitor
  Serial.begin(115200);

  // BusLinker UART communication
  Serial2.begin(115200);

  // MPU6050 I2C communication
  Wire.begin();

  // NOTE: the original integrated sketch called Wire.setWireTimeout(3000, true)
  // here (an AVR Wire-library safety feature that aborts a hung I2C transaction
  // after a timeout). Teensyduino's TwoWire class doesn't implement that method
  // at all, so it's removed here rather than guessing at an equivalent. If an
  // I2C fault needs to be caught on Teensy, readGyroZ()'s own return-value
  // check (already handled in updateGyroControl()) is what currently does
  // that job, just without a hard timeout backstop.

  Serial.println();
  Serial.println("SERVO + IMU CONTROLLER STARTING (no EDF/ESC)");

  // ----------------------------------------------------------
  // Initialize MPU6050
  // ----------------------------------------------------------

  imuConnected = initializeIMU();

  if (imuConnected) {
    imuConnected = calibrateGyro();
  }

  if (imuConnected) {

    Serial.println("MPU6050 initialized.");
  }

  else {

    Serial.println("ERROR: MPU6050 initialization failed.");
  }

  // ----------------------------------------------------------
  // Center servo
  // ----------------------------------------------------------

  // Force the initial position command to be transmitted
  servoPosition = -1;

  moveServo(SERVO_CENTER);

  // ----------------------------------------------------------
  // Initial controller state
  // ----------------------------------------------------------

  gyroControlEnabled = false;

  lastServoUpdate = millis();
  lastStatusPrint = millis();

  Serial.println("Controller initialized.");

  printHelp();
}


// ============================================================
// 16. MAIN LOOP
// ============================================================

void loop() {

  unsigned long now = millis();

  // ----------------------------------------------------------
  // TASK 1: Read Serial Monitor commands
  // ----------------------------------------------------------

  readSerialCommands();

  // ----------------------------------------------------------
  // TASK 2: Read gyro and update servo
  // ----------------------------------------------------------

  if (now - lastServoUpdate >= SERVO_UPDATE_MS) {

    lastServoUpdate = now;

    if (imuConnected) {

      updateGyroControl();
    }
  }

  // ----------------------------------------------------------
  // TASK 3: Print system status
  // ----------------------------------------------------------

  if (now - lastStatusPrint >= STATUS_INTERVAL_MS) {

    lastStatusPrint = now;

    printStatus();
  }

  // ----------------------------------------------------------
  // TASK 4: Clear unused BusLinker responses
  // ----------------------------------------------------------

  while (Serial2.available() > 0) {

    Serial2.read();
  }
}
