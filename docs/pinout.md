# Teensy 4.1 Pin Assignments

This is the single source of truth. `firmware/flight_computer/config.h` must match this table. If you change a pin, change both files in the same commit.

| Teensy pin | Name in `config.h` | Direction | Connects to | Level | Interface doc |
|---|---|---|---|---|---|
| 2 | `PIN_ESC` | out | ESC signal (white/yellow) | 3.3 V PWM | [edf_esc](icd/edf_esc.md) |
| 7 (RX2) | `SERVO_BUS_SERIAL` | in | BusLinker **TX** (direct, no shifter) | ⚠️ must be ≤ 3.3 V [VERIFY] | [servo_bus](icd/servo_bus.md) |
| 8 (TX2) | `SERVO_BUS_SERIAL` | out | BusLinker **RX** (direct) | 3.3 V | [servo_bus](icd/servo_bus.md) |
| 13 | `PIN_LED` | out | Onboard LED (status) | — | — |
| 18 (SDA) | `Wire` | bidir | GY-521 SDA | 3.3 V | [imu_i2c](icd/imu_i2c.md) |
| 19 (SCL) | `Wire` | out | GY-521 SCL | 3.3 V | [imu_i2c](icd/imu_i2c.md) |
| 3.3V | — | power out | GY-521 VCC | 3.3 V | |
| GND | — | — | GY-521 GND, ESC signal GND, BusLinker GND | | |
| USB | `Serial` | bidir | Raspberry Pi 5 | — | [usb_link](icd/usb_link.md) |

**VIN is joined to USB 5 V on the board.** It may be used as a 5 V *output* (the exhibit LCD below), but never connect another 5 V *source* (such as the ESC's BEC) to VIN while USB is plugged in.

## Exhibit interface (joystick + LCD)
Joystick (14/15/16) and Hall latch (3): used by `firmware/TVCPIDLiveTuning`. LCD (5/6/9–12): wiring planned, code not added yet. `flight_computer` doesn't use these pins. Joystick and Hall latch are in `wiring/tvc_harness.yml` (rev C); the LCD is not.

| Teensy pin | Direction | Connects to | Level |
|---|---|---|---|
| 14 (A0) | analog in | Joystick VRx: **not connected**, only VRy is used (left/right) | 0–3.3 V |
| 15 (A1) | analog in | Joystick VRy (left/right steering) | 0–3.3 V |
| 16 | in, pull-up | Joystick SW (to GND when pressed) | 3.3 V |
| 3 | in, pull-up | Hall latch TLE4961-3L output (white). LOW = rocket on the RIGHT arm (magnet south pole). Open-drain: pull-up to 3.3 V only. Sensor red → VIN, black → GND. Used by `TVCPIDLiveTuning`. (Was the reserve for GY-521 INT, which isn't wired.) | 3.3 V |
| 3.3V | power out | Joystick "+5V" pin. ⚠️ **Must be 3.3 V, not 5 V**: the Teensy analog pins max out at 3.3 V. | 3.3 V |
| 5 | out | LCD1602 pin 4, RS | 3.3 V into a 5 V LCD [VERIFY] |
| 6 | out | LCD1602 pin 6, E | 3.3 V into a 5 V LCD [VERIFY] |
| 9, 10, 11, 12 | out | LCD1602 pins 11–14, DB4–DB7 (4-bit mode; DB0–DB3 unconnected) | 3.3 V into a 5 V LCD [VERIFY] |
| VIN (USB 5 V) | power out | LCD1602 VCC (pin 2), backlight LED+ (pin 15), contrast pot top | 5 V |
| GND | — | LCD VSS (1), **R/W (5)**, LED− (16), contrast pot bottom; joystick GND | |

LCD pin 3 (VEE, contrast) goes to the wiper of a 10 kΩ pot. **R/W must be tied to GND**, so the 5 V LCD never drives its data pins and can't put 5 V on the Teensy. The LCD's datasheet asks for a logic-high input of at least 0.7 × VDD (3.5 V at 5 V), which is above the Teensy's 3.3 V. This usually works in practice but isn't guaranteed [VERIFY]. If the screen shows garbage, add a 5 V-powered 74AHCT125 or 74HCT245 buffer on the 6 LCD signal lines.

## Reserved for later
| Pin | Planned use |
|---|---|
| 4 | Arm switch / E-stop sense input (pull-up, active low) |
| 0 (RX1), 1 (TX1) | Spare UART |
