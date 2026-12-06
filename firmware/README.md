# Firmware

Code that runs on the rocket's flight computer, a **Teensy 4.1** (Arduino IDE, Board: *Teensy 4.1*, USB Type: *Serial*).

## The sketches that run the exhibit

| Sketch | What it is |
|---|---|
| **[`TVCPIDLiveTuning/`](TVCPIDLiveTuning/)** | **Current flight software.** IMU → angle estimate → PID → servo, EDF ramping, joystick, Hall-sensor zeroing on the arm, safety stops, live tuning over serial (`help`), and **exhibit mode** (`exhibit on`, section 10c) that pairs with the exhibit screen in [`../ground/exhibit/`](../ground/exhibit/). |
| [`TVCExhibitJoystick/`](TVCExhibitJoystick/) | Variant of the above that drives a 16×2 LCD for visitor instructions instead of the laptop screen |
| [`flight_computer/`](flight_computer/) | Modular version (separate `imu`, `servo_bus`, `esc`, `config.h` files) with a SAFE/ARMED/RUN/FAULT state machine. A cleaner reference architecture; **not** the version the exhibit runs. |

## Bring-up and test sketches: [`tests/`](tests/)

Each one tests one piece of hardware at a time. The full order (wiring, sketch, pass criteria for each stage) is in [docs/bringup/](../docs/bringup/README.md).

| Sketch | Tests |
|---|---|
| `usb_hello` | Stage 1: blink + USB serial (flashing works) |
| `imu_test` | Stage 2: IMU found, data, noise, axis signs |
| `uart_loopback_test` | Stage 3: servo serial port with a jumper |
| `servo_bus_test`, `servo_bus_test_serial2` | Stage 5: first servo power-up through the BusLinker |
| `ServoHiwonderKeyboardControlBringupTest` | Move the servo from the keyboard |
| `imu_servo_follow` | Servo copies the IMU tilt (checks signs and servo center; no EDF) |
| `ServoGyroIntegrationTestNoEDF` | IMU + servo together, fan off |
| `esc_test`, `EDC10PercThrottleBringupTest`, `OnlyEDFRampingThrottleTest` | Stage 7: ESC arming, throttle calibration, ramped throttle |
| `ServoEDFGyroIntegrationTestingWRamping` | First IMU + servo + EDF integration (what `TVCPIDLiveTuning` was built on) |
| `hall_latch_test` | Hall-effect latch on pin 3 |

## Old hardware: [`legacy_uno/`](legacy_uno/)

Early sketches for an Arduino Uno and a PWM hobby servo, kept for the record. They can't drive the current HTD-30H bus servo. `tvc_controller` mirrors an **older** version of the simulation (different gains and units).

## Notes

- Arduino requires every sketch to be in a folder with the **same name as its `.ino` file**. New test: `tests/my_test/my_test.ino`.
- If compiling for Teensy fails with *"This library only supports boards with an AVR…"*, remove the generic Servo library from `Documents/Arduino/libraries/`; the Teensy package has its own.
- Pins: [`docs/pinout.md`](../docs/pinout.md). Wiring: [`docs/wiring/`](../docs/wiring/).
- Command line (optional): `arduino-cli compile --fqbn teensy:avr:teensy41 firmware/TVCPIDLiveTuning`, or `bash ground/flash.sh firmware/TVCPIDLiveTuning` from a Pi.
