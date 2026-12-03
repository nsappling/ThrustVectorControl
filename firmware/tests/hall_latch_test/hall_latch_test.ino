// hall_latch_test.ino -- does the Hall latch (Infineon TLE4961-3L) see the magnet?
// Board: Teensy 4.1 (USB Type: Serial). Self-contained on purpose.
//
// WHAT THE SENSOR DOES (datasheet: TLE4961-3L)
//   It's a magnetic ON/OFF switch with memory ("latch"):
//     SOUTH pole near the printed face (>= ~7.5 mT)  -> output LOW
//     NORTH pole near the printed face (<= ~-7.5 mT) -> output HIGH
//     no magnet / weak magnet                        -> KEEPS the last state
//   At power-up the output is always HIGH.
//   So one magnet face switches it ONE way; you need the OTHER face of the
//   magnet (or another magnet flipped over) to switch it back.
//
// WIRING (3 wires)
//   red   (pin 1, VDD: 3.0-32 V) -> Teensy VIN (5 V) [or 3.3V, just above its 3.0 V minimum]
//   black (pin 2, GND)           -> Teensy GND
//   white (pin 3, output)        -> Teensy pin HALL_PIN (below)
//   The output is OPEN-DRAIN: it can only pull the wire LOW. The Teensy's
//   internal pull-up (to 3.3 V) pulls it HIGH. NEVER add a pull-up to 5 V
//   or 12 V on the white wire: Teensy pins are NOT 5 V tolerant.
//   Long wire / flaky readings: add a 10k resistor from the white wire to 3.3V.
//   (Check the colors against the pins: pin 1 = VDD, 2 = GND, 3 = output.)
//
// HOW TO TEST
//   1. Upload, open the Serial Monitor (115200). It should say HIGH (no magnet yet).
//   2. Bring one face of the magnet to the PRINTED face of the sensor.
//      If it flips to LOW: that's the south pole. Take the magnet away: stays LOW.
//      If nothing happens: try the other face of the magnet.
//   3. Bring the OTHER face of the magnet up: it flips back to HIGH.
//   The orange LED on the Teensy is ON while the output is LOW.
//   PASS = it flips both ways, every time, and holds between.
//
// Serial Monitor commands (line ending "Newline"):
//   r   reset the toggle counter
//
// Spinning test (e.g. one magnet on the fan hub, both poles passing the
// sensor each turn): it also prints toggles per second and an RPM guess
// (2 toggles per turn per magnet).

const int HALL_PIN = 17;        // white wire. (Pin 14 also works: joystick VRx isn't used.)
const int LED_PIN  = 13;        // onboard LED
const uint32_t REPORT_MS = 1000;

volatile uint32_t toggles = 0;  // counted in the interrupt so fast spins aren't missed
volatile uint32_t lastEdgeUs = 0;

void onEdge() {
  toggles++;
  lastEdgeUs = micros();
}

void setup() {
  pinMode(HALL_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), onEdge, CHANGE);

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("# hall_latch_test: TLE4961-3L on pin " + String(HALL_PIN));
  Serial.println("# South pole to the printed face -> LOW. North pole -> HIGH. No magnet -> holds.");
  Serial.print("# Starting state: ");
  Serial.println(digitalRead(HALL_PIN) == LOW ? "LOW (south seen)" : "HIGH (power-up / north)");
}

void loop() {
  static int lastState = -1;
  static uint32_t lastReportMs = 0;
  static uint32_t lastReportToggles = 0;

  // Commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') {
      noInterrupts(); toggles = 0; interrupts();
      lastReportToggles = 0;
      Serial.println("# counter reset");
    }
  }

  // Print each change of state (at most 10 per second, so a spinning
  // magnet doesn't flood the monitor; the counter still catches every one)
  static uint32_t lastChangePrintMs = 0;
  int s = digitalRead(HALL_PIN);
  digitalWrite(LED_PIN, s == LOW ? HIGH : LOW);
  if (s != lastState && millis() - lastChangePrintMs >= 100) {
    lastState = s;
    lastChangePrintMs = millis();
    noInterrupts(); uint32_t n = toggles; interrupts();
    Serial.print(millis() / 1000.0, 2);
    Serial.print(" s  ");
    Serial.print(s == LOW ? "LOW  <- SOUTH pole seen" : "HIGH <- NORTH pole seen (or power-up)");
    Serial.print("   (toggles: ");
    Serial.print(n);
    Serial.println(")");
  }

  // Once a second while it's toggling fast: rate and RPM guess
  uint32_t now = millis();
  if (now - lastReportMs >= REPORT_MS) {
    noInterrupts(); uint32_t n = toggles; interrupts();
    uint32_t perSec = (n - lastReportToggles) * 1000UL / (now - lastReportMs);
    lastReportMs = now;
    lastReportToggles = n;
    if (perSec >= 4) {   // only when spinning; slow hand tests are printed above
      Serial.print("# ");
      Serial.print(perSec);
      Serial.print(" toggles/s  ~ ");
      Serial.print(perSec * 60UL / 2UL);
      Serial.println(" RPM (if 1 magnet, both poles passing)");
    }
  }
}
