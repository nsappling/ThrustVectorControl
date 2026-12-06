# Repo reorganization: December 6, 2026

Done to make the repo presentable for the project brochure (QR code → GitHub) and easier to navigate. **Nothing was deleted except one empty file**, and **no file contents changed** except documentation and path mentions in comments. Every move was a `git mv`, so `git log --follow <new path>` still shows a file's full history.

## Old path → new path

### Arduino sketches (everything Arduino now lives in `firmware/`)
The folder name `arduino software` (with a space) is gone. Sketch names are unchanged, so each folder still matches its `.ino`.

| Old | New |
|---|---|
| `arduino software/TVCPIDLiveTuning/` | `firmware/TVCPIDLiveTuning/` (the sketch the exhibit runs) |
| `arduino software/TVCExhibitJoystick/` | `firmware/TVCExhibitJoystick/` |
| `arduino software/EDC10PercThrottleBringupTest/` | `firmware/tests/EDC10PercThrottleBringupTest/` |
| `arduino software/OnlyEDFRampingThrottleTest/` | `firmware/tests/OnlyEDFRampingThrottleTest/` |
| `arduino software/ServoEDFGyroIntegrationTestingWRamping/` | `firmware/tests/ServoEDFGyroIntegrationTestingWRamping/` |
| `arduino software/ServoHiwonderKeyboardControlBringupTest/` | `firmware/tests/ServoHiwonderKeyboardControlBringupTest/` |
| `firmware/tvc_controller/` | `firmware/legacy_uno/tvc_controller/` |
| `firmware/tests/hardware_test/` | `firmware/legacy_uno/hardware_test/` |
| `firmware/tests/RotationMappedToServoTest/` | `firmware/legacy_uno/RotationMappedToServoTest/` |

Unchanged: `firmware/flight_computer/` and the other `firmware/tests/` sketches.

### CAD (folders renamed date-first; files inside NOT renamed)
| Old | New |
|---|---|
| `cad/rocket_assembly/` | `cad/2026-09-22_concept-body-tube/` |
| `cad/flat_body_prototype/` | `cad/2026-09-22_flat-body-prototype/` |
| `cad/gimbal_prototype/` | `cad/2026-09-22_simplified-gimbal/` |
| `cad/stl/` | `cad/2026-09-24_early-prints/` |
| `cad/edf_coupling_prototype/` | `cad/2026-10-16_edf-coupling/` |
| `cad/EDF Coupling Prototype Full Enclosure/` | `cad/2026-10-28_edf-full-enclosure/` |
| `cad/Oct30PrototypeDesign/` | `cad/2026-10-30_first-full-prototype/` |
| `urgentprints/PrototypePrints.zip` | `cad/2026-10-30_first-full-prototype/PrototypePrints_2026-10-27.zip` (same STLs as that folder, zipped on Oct 27) |
| `cad/improved_chassis/` | `cad/2026-11-04_improved-chassis/` |
| `cad/new_base/` | `cad/2026-11-04_improved-base/` |
| `cad/Nov14_Iteration/` | `cad/2026-11-14_iteration/` |
| `cad/Nov16_Mass_Optimization_Nate/` | `cad/2026-11-16_mass-optimization_nate/` (subfolders `EDF mounting take 1/`, `take 2/`, `STLs/` unchanged) |
| `cad/Nov16_New Servo Placement_Alec/` | `cad/2026-11-16_servo-linkage_alec/` |
| `cad/Nov22_Iteration/` | `cad/2026-11-22_iteration-with-guards/` (subfolder `prints/` unchanged) |
| `cad/user interface Dec02/` | `cad/2026-12-02_exhibit-ui_joystick-lcd/` (subfolder `12-5 STLs/` unchanged) |

**Why only folders:** SolidWorks assemblies find parts by file name, starting in the assembly's own folder, so renaming folders is safe and renaming part files is not. If an assembly pointed at a part in a *different* iteration folder, SolidWorks will ask for it once: click **Browse**, find the part using this table, and save.

### Docs and other
| Old | New |
|---|---|
| `docs/sketches/system_sketch_v0.jpg` | `docs/media/system_sketch_v0.jpg` |
| `ground/new_script.py` | **deleted** (it was an empty file) |
| bottom of `README.md` (team workflow) | `docs/team_workflow.md` |

**Not moved on purpose:** `ground/exhibit/`. GitHub Pages serves the live exhibit screen from it (https://nsappling.github.io/ThrustVectorControl/ground/exhibit/), so moving it would break that link.

## New files
| File | What |
|---|---|
| `README.md` (rewritten) | Front page for brochure visitors: what it is, how it works, exhibit modes, hardware, repository map, team |
| `docs/media/banner.svg` | README banner |
| `docs/media/system_diagram.svg` | One-picture overview of every part and connection |
| `docs/media/qr_repo.png`, `qr_repo.svg` | **QR code → https://github.com/nsappling/ThrustVectorControl** for the brochure (high error correction; decoded and checked). Use the SVG for print, since it scales without blurring. |
| `docs/team_workflow.md` | How we work in the repo |
| `docs/REORGANIZATION.md` | This file |
| `cad/README.md`, `firmware/README.md` (rewritten) | Design timeline with the latest iteration marked; which sketch is which |

## Also updated
- `docs/wiring/tvc_harness.yml` → rev C: adds the joystick (VRy → 15, SW → 16, powered from 3.3 V) and the Hall latch (OUT → 3, VCC → VIN, GND), taken from `TVCPIDLiveTuning`. Regenerated the `.png`, `.svg`, and `.bom.tsv`.
- Every mention of an old path in the docs, `CLAUDE.md`, and code comments now points to the new path.
- All 16 Teensy sketches and 3 Uno sketches were compiled at their new paths. Nothing was re-tested on hardware (no code changed).

## If you had local changes when this landed
`git pull` follows renames, so edits you made to a sketch or CAD file at its old path merge into the new path. If git still reports a conflict, see "If git gets into a mess" in [team_workflow.md](team_workflow.md).
