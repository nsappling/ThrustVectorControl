<p align="center">
  <img src="docs/media/banner.svg" alt="Thrust Vector Control: an interactive rocket-balancing exhibit" width="100%">
</p>

<p align="center">
  <img alt="Teensy 4.1" src="https://img.shields.io/badge/flight%20computer-Teensy%204.1-2e7d32">
  <img alt="Arduino C++" src="https://img.shields.io/badge/firmware-Arduino%20C%2B%2B-00979d">
  <img alt="MATLAB" src="https://img.shields.io/badge/simulation-MATLAB-e16737">
  <img alt="SolidWorks" src="https://img.shields.io/badge/CAD-SolidWorks-d71a20">
  <img alt="Status" src="https://img.shields.io/badge/status-prototype%20testing-f0a500">
</p>

<p align="center">
  <a href="#-what-is-this">What is this?</a> ·
  <a href="#-how-it-works">How it works</a> ·
  <a href="#-try-the-exhibit-screen">Try the exhibit screen</a> ·
  <a href="#-hardware">Hardware</a> ·
  <a href="#-whats-in-this-repository">Repository map</a> ·
  <a href="#-team">Team</a>
</p>

---

## 🚀 What is this?

Real rockets don't steer with fins. They **swivel their engines**: tilt the thrust a few degrees and the rocket turns. That's called **thrust vector control (TVC)**, and it's how a Falcon 9 balances on its way up and lands standing upright.

We built a safe, tabletop version for a **science-center exhibit**. A rocket-shaped body sits on a pivot, so on its own it simply falls over. A small fan in its tail acts as the "engine". A sensor feels which way the rocket is tipping, a tiny computer works out a correction **200 times a second**, and a motor swivels the fan to push the rocket back upright.

Visitors grab a joystick and try to balance it themselves, then watch the computer do it, then race it.

> **Senior design project, Washington University in St. Louis, Fall 2026.**
> Everything we designed, built, and wrote is in this repository: the code, the 3D models, the simulations, and the wiring.

## ⚙️ How it works

<p align="center">
  <img src="docs/media/system_diagram.svg" alt="System diagram: sensors feed the Teensy, which drives the servo and the fan" width="100%">
</p>

The loop runs continuously, every 5 milliseconds:

| Step | What happens | Parts |
|---|---|---|
| **1. Sense** | Measure how far and how fast the rocket is tipping | IMU (gyroscope + accelerometer) |
| **2. Think** | Compare that to "upright" and compute a correction with a **PID controller** | Teensy 4.1 microcontroller |
| **3. Act** | Swivel the fan so its thrust pushes the rocket back | Bus servo on a gimbal, 64 mm ducted fan |

The controller's rule, in one line:

```
fan tilt  =  kp · (how far it leans)  −  kd · (how fast it's falling)  +  ki · (how long it's been off)
              the spring                  the damper                       fixes a steady lean
```

We designed and tuned the controller in a MATLAB simulation of the rocket before trusting it on hardware:

<p align="center">
  <img src="sim/pid_animation/results/behavior/4_tip_recovery.png" alt="Simulated recovery from an 11.5 degree tip" width="72%">
  <br><sub>Simulation: knocked 11.5° off balance, the rocket is back near upright in under half a second.</sub>
</p>

## 🕹️ The exhibit

Visitors use the joystick to pick a mode on the exhibit screen:

| Mode | What you do |
|---|---|
| **How it works** | Short animated slides: thrust, swiveling engines, who uses TVC, and how the computer balances it |
| **You fly** | Tilt the joystick to steer the fan yourself. Balancing an unstable rocket is harder than it looks! |
| **Computer flies** | The autopilot stands the rocket up and holds it, with a live graph of the tilt |
| **You vs computer** | Same amount of time each. Who keeps it upright longer? |

Safety is built in: the fan always ramps down gently, sessions end on their own, and the rocket lands on a guard when it's done.

### 💻 Try the exhibit screen

On a computer, open **[the exhibit screen](https://nsappling.github.io/ThrustVectorControl/ground/exhibit/)**, press **`o`**, and click **Demo mode**. Then use the **arrow keys** as the joystick and **Space** as its button. The demo runs a simulated rocket, so its numbers aren't real measurements.

## 🔩 Hardware

| Part | Role |
|---|---|
| **Teensy 4.1** | Flight computer: runs the control loop and all the safety checks |
| **GY-521 (MPU-6050) IMU** | Measures tilt angle and tilt rate |
| **Hiwonder HTD-30H bus servo** + BusLinker | Swivels the fan; also reports its actual position |
| **JFtech 64 mm EDF** + Hobbywing 50 A ESC | The "engine": a ducted fan and its speed controller |
| **Mean Well LRS-600-12** (12 V, 600 W) | Wall power, so the exhibit runs all day with no batteries |
| **KY-023 joystick**, Hall-effect sensor | Visitor input; detects when the rocket is resting on its arm |
| **Laptop or Raspberry Pi 5** | Exhibit screen and data logging over USB |

Full specs, wiring, and design reasoning: [`docs/`](docs/).

## 📁 What's in this repository

```
firmware/   Code that runs on the rocket's computer (Teensy 4.1)
ground/     Exhibit screen (web page) and laptop/Pi tools
sim/        MATLAB simulations used to design and tune the controller
cad/        SolidWorks models and 3D-print files, one folder per design iteration
docs/       How it all connects: wiring, pinout, parts, design decisions
```

| If you want to… | Look here |
|---|---|
| See the code running the exhibit | [`firmware/TVCPIDLiveTuning`](firmware/TVCPIDLiveTuning/TVCPIDLiveTuning.ino) |
| See the exhibit screen's code | [`ground/exhibit/index.html`](ground/exhibit/index.html) |
| Follow how the design evolved | [`cad/`](cad/): iterations from Sept to Dec 2026 |
| Understand the wiring | [`docs/media/system_diagram.svg`](docs/media/system_diagram.svg), then [`docs/wiring/`](docs/wiring/) |
| See why we picked each part | [`docs/design_justification.md`](docs/design_justification.md) |
| Run the simulation | [`sim/`](sim/) |
| Build or test it yourself | [`docs/bringup/`](docs/bringup/README.md): step-by-step, one piece at a time |

## 👥 Team

| | |
|---|---|
| **Nate Sapp** | |
| **Warren Schindler** | |
| **Kailash Gupta-Verma** | |
| **Alec Garcia** | |

<sub>Team members: add your role in the right-hand column.</sub>

---

<sub>
<b>For the team:</b> <a href="docs/team_workflow.md">how we work in this repo</a> ·
<a href="docs/REORGANIZATION.md">where files moved (Dec 2026 reorganization)</a> ·
<a href="docs/media/qr_repo.png">QR code for this page</a>
</sub>
