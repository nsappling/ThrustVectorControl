// hall_latch_test.ino -- does the Hall latch (Infineon TLE4961-3L) see the magnet?
// Board: Teensy 4.1 (USB Type: Serial). Self-contained on purpose.
//
// SENSOR: SOUTH pole at the printed face -> LOW. NORTH pole -> HIGH.
//         No magnet -> keeps its last state. Starts HIGH at power-up.
//
// WIRING:
//   red   (VDD)    -> Teensy VIN (5 V)
//   black (GND)    -> Teensy GND
//   white (output) -> Teensy pin 3 (internal pull-up to 3.3 V; NEVER pull up to 5 V)
//
// Prints the reading 10 times a second. Serial Monitor at 115200.

const int HALL_PIN = 3;

void setup() {
  pinMode(HALL_PIN, INPUT_PULLUP);   // output is open-drain: needs this pull-up
  Serial.begin(115200);
}

void loop() {
  int s = digitalRead(HALL_PIN);
  Serial.print("Hall: ");
  Serial.print(s);
  Serial.println(s == LOW ? "   LOW  (south pole seen)" : "   HIGH (north pole / no change yet)");
  delay(100);
}
