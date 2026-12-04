# Exhibit screen

`index.html` is the visitor screen for the science-center exhibit. It runs on a team laptop next to the rocket, plugged into the Teensy by USB, in **Chrome or Edge** (they're the browsers with Web Serial). It is one self-contained file with no install and no internet needed.

**NOT TESTED ON HARDWARE YET.** The sketch side was run against mocked Arduino APIs with a toy pendulum, and the page against a mocked serial port and its own demo mode. Neither replaces a run on the real rig.

## Who does what

| | Teensy (`arduino software/TVCPIDLiveTuning`, section 10c) | This page |
|---|---|---|
| Session timing, fan, PID, joystick | **yes**, all of it | no |
| Safety (trip, stop, USB lost, IMU fault) | **yes** | no |
| What visitors see | no | **yes**, from the `@S` telemetry lines |
| Operator commands | runs them | sends them (operator panel) |

If the page crashes or the laptop is closed, the Teensy ends the session itself. When the USB link drops, it ramps the EDF down and turns the exhibit off.

## A visitor's turn

| State | Fan | Who flies | Screen | Ends when |
|---|---|---|---|---|
| `SLEEP` | off | — | "Ready to fly: press the joystick button to start the fan" | visitor presses the button |
| `SPINUP` | ramps to `exthr` (4 %/s), held **centered** | nobody: the rocket stays on its guard | "Fan starting" + progress bar | full throttle |
| `MANUAL` | on | **visitor (joystick)**: they stand it up themselves | "You're flying!", time flying, time upright | visitor presses the button again (ignored for the first 1 s), or `exman` s at most |
| `AUTO` | on | computer (PID) | "Computer's turn" + seconds left | `exauto` s |
| `LANDING` | ramps down by itself | computer, as long as the thrust lasts | visitor % vs computer % upright | fan stopped, then back to `SLEEP` |

"Upright" means within 10° of vertical: `EX_UPRIGHT_DEG` in the sketch and `UPRIGHT_DEG` in the page, which must match. The visitor's score is their upright time divided by their time in `MANUAL`; the computer's is its upright time divided by `exauto`.

With the exhibit on, the joystick only moves the fan in `MANUAL`. `exman` (default 60 s) is a safety limit, so a visitor who walks away doesn't leave the fan running; the screen warns in the last 10 s.

## Setup on exhibit day

1. Flash `TVCPIDLiveTuning`. Power it up **with the rocket resting on the right arm, hands off**, so it zeroes itself.
2. Close the Arduino Serial Monitor. Only one program can have the port open.
3. Open `ground/exhibit/index.html` in Chrome or Edge (double-click it, or drag it into the window).
4. Press **o** for the operator panel, then **Connect Teensy** and pick the Teensy.
5. Type the exhibit throttle into **exthr** (the % that actually holds the rocket up, found by testing) and press **Send settings**. The page remembers the settings and re-sends them every time it connects.
6. Press **Exhibit ON** (this also arms the EDF), then **o** to close the panel and **f** for fullscreen.

**Uploading a sketch while the page is open fails** ("Teensy did not respond to a USB-based request to enter program mode") because the page holds the port. Press **o** → **Disconnect** (it then stays disconnected until you press Connect Teensy) or close the tab, upload, then reconnect.

The page reconnects by itself after a reload, or after the Teensy resets, as long as it was allowed once. If the Teensy was reset, press **Exhibit ON** again: a reset turns the exhibit off.

Keep the laptop from sleeping (set the power settings to never sleep while plugged in). What a sleeping laptop does to the USB link hasn't been checked on hardware.

## Operator panel (press "o", or the faint gear bottom-right)

- **Connect / Disconnect / Demo mode / Fullscreen / Sound**.
- **Exhibit settings:** `exthr` (throttle), `exman` (the longest a visitor can fly before the computer takes over anyway, default 60 s), `exauto` (computer time before the fan ramps down, default 10 s).
- **Exhibit ON / OFF**, **Start session** (same as the joystick button: starts the fan, and in `MANUAL` hands over to the computer), **Stop** (ramped), **E-STOP** (instant cut, disarms; can trip the PSU's overvoltage latch, so emergencies only).
- **Console:** everything the sketch prints, plus a command box. Every normal command still works (`kp 2.5`, `set`, `zero`, ...). A manual control command (`pid`, `servo`, `l`/`c`/`r`, `throttle`) turns the exhibit off first, because the operator has taken over.
- **Today:** visitor count and best score, kept in this browser only.

## Demo mode (no hardware)

Operator panel → **Demo mode**. A made-up pendulum runs the same session logic so you can preview the screens. **Space** is the joystick button (start, then hand over); the **left/right arrows** are the joystick. The physics is fake: it says nothing about the real rocket.

## Serial protocol (for whoever edits either side)

Sent on connect: `tele on`, `quiet`, `exthr`, `exman`, `exauto`, then `exhibit`. The sketch then sends 20 lines a second of:

```
@S,ms,state,left_ms,tilt,rate,fan_cmd,edf_pct,edf_target,pid,armed,zeroed,imu,hall,visitor_up_ms,computer_up_ms,visitor_ms,auto_ms,exthr,joy_deg
```

`state` is one of `OFF SLEEP SPINUP MANUAL AUTO LANDING`. `left_ms` is the time left in `MANUAL` (until the `exman` limit) or `AUTO`, else 0. `visitor_ms` is how long the visitor has been in `MANUAL`. Every other line is human text and goes to the console. State changes also print as `EXHIBIT: <STATE> (why)`, so the Arduino Serial Monitor shows them too.

The page asserts DTR when it opens the port. The sketch treats "no DTR" (`!Serial`) as "USB lost" and ramps the EDF down.

If Chrome won't open the port from a `file://` page, serve the folder instead: `python3 -m http.server 8000` in `ground/exhibit`, then open `http://localhost:8000`. (Chromium does offer Web Serial on a `file://` page, checked here; it hasn't been tried with a real Teensy on the Mac yet.)
