# Exhibit screen

`index.html` is the visitor screen for the science-center exhibit. It runs on a team laptop next to the rocket, plugged into the Teensy by USB, in **Chrome or Edge** (they're the browsers with Web Serial). It is one self-contained file with no install and no internet needed.

**NOT TESTED ON HARDWARE YET.** The sketch side was run against mocked Arduino APIs with a toy pendulum, and the page against a mocked serial port and its own demo mode. Neither replaces a run on the real rig.

## Who does what

| | Teensy (`arduino software/TVCPIDLiveTuning`, section 10c) | This page |
|---|---|---|
| Start menu, "How it works" slides, graphs, results numbers | no | **yes** |
| Starting a session | runs `go user` / `go auto` / `go both` | sends it when the visitor picks |
| Session timing, fan, PID, joystick during a flight | **yes**, all of it | no |
| Safety (trip, stop, USB lost, IMU fault) | **yes** | no |
| Operator commands | runs them | sends them (operator panel) |

If the page crashes or the laptop is closed, the Teensy ends the session itself. When the USB link drops, it ramps the EDF down and turns the exhibit off.

## The start menu (works with the joystick)

The visitor **tilts the joystick** left/right to move between four cards and **presses its button** to pick one. (The arrow keys + Enter, or a mouse click, also work.) The joystick reaches the page through the telemetry: `joy` is the stick position and `btn` counts button presses. While the exhibit waits in `SLEEP`, the button does **not** start the fan by itself any more; the page decides what a press means.

| Card | What happens | Fan |
|---|---|---|
| **How it works** | 7 slides with animations for 10 to 15 year olds: thrust, thrust vectoring (an engine swiveling on its gimbal), who uses it (Falcon 9, Space Shuttle / SLS, F-22), balancing (broom on a hand), the sense / think / act control loop, PID and what overshoot and settling time mean, "your turn". Tilt = back / next, press = next, last slide's press = menu. Goes back to the menu after 2 min with nobody there. | off |
| **You fly** (`go user`) | Fan spins up centered, then the visitor flies until they press the button again (ignored in the first 1 s), or `exman` s at most. Then the computer lands it. | on |
| **Computer flies** (`go auto`) | Fan spins up centered, then the PID stands it up off the guard and holds it for `exauto` s, then lands it. Live graph of tilt vs goal. | on |
| **You vs computer** (`go both`) | The visitor flies for `excomp` s (the button is ignored, so it's a fair race), then the computer gets the same time. Who kept it upright longer? | on |

If the Teensy refuses a start (not zeroed, IMU fault, still landing), the reason shows on screen for a few seconds.

| State | Fan | Who flies | Screen |
|---|---|---|---|
| `SLEEP` | off | — | menu, slides, or the last results (press = menu; back to the menu by itself after 45 s) |
| `SPINUP` | ramps to `exthr` (4 %/s), held **centered** | nobody: the rocket stays on its guard | "Fan starting" + progress bar |
| `MANUAL` | on | **visitor (joystick)** | "You're flying!", time (or countdown in VS), live graph |
| `AUTO` | on | computer (PID, aiming for `ref`, normally 0) | "Computer's turn", countdown, live graph |
| `LANDING` | ramps down by itself | computer (PID on, in every mode): it leans the rocket over onto the right arm (or the left guard if it's already well over that side) so it can't stay balanced when the fan stops | results |

## Results screen

Score: time within 10° of upright (the green zone) as a share of each turn. `EX_UPRIGHT_DEG` in the sketch and `UPRIGHT_DEG` in the page must match. The page also works these out from the 20 Hz telemetry, for each turn, with `e = tilt − goal`:

| Number | How it's worked out | Shown when |
|---|---|---|
| Rise time | from 10 % to 90 % of the way from the start angle to the goal | the turn started ≥ 5° from the goal (e.g. on a guard) and got there |
| Overshoot | the farthest it went past the goal after first reaching it (°) | same |
| Settling time (±10°) | from the start of the turn until it stays in the green zone (within ±10° of the goal: our "hold it within ±10° of upright" goal), as long as it then stays there ≥ 1 s before the turn ends | it stayed in the zone |
| Settling time (±2°) | the same, but until it stays within ±2° of the goal (really steady) | it settled |
| Steady-state error | the average error over the last 2 s | it settled |
| Average error | RMS of the error over the whole turn | always |

The graph shows the rocket's tilt (green = visitor, purple = computer, grey = landing), the goal (dashed) and the upright zone, and marks the overshoot (yellow circle), when it stayed in the green zone (blue line) and when it settled within ±2° (green line). These numbers come from telemetry at 20 Hz, so times are good to about ±0.05 s. In "You vs computer", the better value in each row gets a star.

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
- **Exhibit settings:** `exthr` (throttle), `exman` (the longest "You fly" can last, default 60 s), `exauto` ("Computer flies", default 10 s), `excomp` (each turn in "You vs computer", default 15 s). **Flip the joystick's left/right in the menu** if tilting right moves the highlight left (it depends on how the stick sits in its holder).
- **Exhibit ON / OFF**, **go user / go auto / go both** (start a session without the menu), **Stop** (ramped), **E-STOP** (instant cut, disarms; can trip the PSU's overvoltage latch, so emergencies only).
- **Console:** everything the sketch prints, plus a command box. Every normal command still works (`kp 2.5`, `set`, `zero`, ...). A manual control command (`pid`, `servo`, `l`/`c`/`r`, `throttle`) turns the exhibit off first, because the operator has taken over.
- **Today:** visitor flights, best score and how often visitors beat the computer, kept in this browser only.

## Demo mode (no hardware)

Operator panel → **Demo mode**. A made-up pendulum runs the same session logic so you can preview the screens. **Space** is the joystick button and the **left/right arrows** are the joystick (they work the menu too, through the same telemetry path as the real stick). The physics is fake: it says nothing about the real rocket, and neither do the demo's results numbers.

## Serial protocol (for whoever edits either side)

Sent on connect: `tele on`, `quiet`, `exthr`, `exman`, `exauto`, `excomp`, then `exhibit`. When the visitor picks a flight: `go user`, `go auto` or `go both`. The sketch sends 20 lines a second of:

```
@S,ms,state,left_ms,tilt,rate,fan_cmd,edf_pct,edf_target,pid,armed,zeroed,imu,hall,visitor_up_ms,computer_up_ms,visitor_ms,auto_ms,exthr,joy_deg,mode,btn,ref,joy
```

`state` is one of `OFF SLEEP SPINUP MANUAL AUTO LANDING`; `mode` is `USER AUTO BOTH`. `left_ms` is the time left in `MANUAL` (until its limit) or `AUTO`, else 0. `visitor_ms` is how long the visitor has been in `MANUAL`; `auto_ms` is the length of the computer's turn in the current mode. `btn` counts joystick button presses since boot (the page acts when it goes up, so a press between two lines isn't lost). `ref` is the goal tilt the PID aims for (in `LANDING` it slides out to ±35° to put the rocket on a guard; the page's graph keeps the flight's goal there). `joy` is the stick, −1 to 1. **New fields go at the end**: the page treats a line with fewer than 24 fields as an older sketch and asks for a re-upload. Every other line is human text and goes to the console. State changes also print as `EXHIBIT: <STATE> (why)`, so the Arduino Serial Monitor shows them too.

The page asserts DTR when it opens the port. The sketch treats "no DTR" (`!Serial`) as "USB lost" and ramps the EDF down.

If Chrome won't open the port from a `file://` page, serve the folder instead: `python3 -m http.server 8000` in `ground/exhibit`, then open `http://localhost:8000`. (Chromium does offer Web Serial on a `file://` page, checked here; it hasn't been tried with a real Teensy on the Mac yet.)
