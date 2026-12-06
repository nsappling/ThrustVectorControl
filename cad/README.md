# CAD

SolidWorks models and 3D-print files, **one folder per design iteration**, named `YYYY-MM-DD_short-name` so they sort in the order the design evolved.

> **Latest rocket:** [`2026-11-22_iteration-with-guards/`](2026-11-22_iteration-with-guards/): open `11-22 Rocket Assy w Guards.SLDASM`. Print files are in its `prints/` folder.
> **Latest exhibit hardware:** [`2026-12-02_exhibit-ui_joystick-lcd/`](2026-12-02_exhibit-ui_joystick-lcd/): joystick holder and LCD.

## Design timeline

| Folder | By | What it is | Open this | Print files |
|---|---|---|---|---|
| `2026-09-22_concept-body-tube` | Nate | First concept: body tube on a pivot with a bearing. `CAD_Equations.txt` holds the global dimensions (inches). | `Rocket_Assembly.SLDASM` | — |
| `2026-09-22_flat-body-prototype` | Alec | Flat-plate body concept | `FlatRocketPrototype.SLDASM` | — |
| `2026-09-22_simplified-gimbal` | Kailash | Simplified gimbal with the original PWM servo (DS3218MG), EDF mock, McMaster hardware. Updated through Nov 23 (shaft mount block, retaining ring). | `TVCSimplifiedTLA.SLDASM` | — |
| `2026-09-24_early-prints` | Kailash | First printed body and EDF mock-ups, mount adapter | — | `*.STL` |
| `2026-10-16_edf-coupling` | Alec | EDF model, motor end piece, and the first EDF-to-servo coupling | `edfassembly prototype.SLDASM` | `*.STL` |
| `2026-10-28_edf-full-enclosure` | Alec | Copy of the EDF model to start a full enclosure mount (single part) | `EDF Model(1).SLDPRT` | — |
| `2026-10-30_first-full-prototype` | Kailash | First complete prototype: chassis plate, bearing plates, Hiwonder servo, IMU, ESC, breadboard. Includes a drawing. | `PrototypeAssy.SLDASM`, `FullAssemblyNov2.SLDASM` | `*.STL`, `PrototypePrints_2026-10-27.zip` |
| `2026-11-04_improved-chassis` | Kailash | Chassis plate V2 and bearing plates V2 | `ChassisPlateV2.SLDPRT` | `*.STL` |
| `2026-11-04_improved-base` | Kailash | Improved base | `ImprovedBaseAssy.SLDASM` | — |
| `2026-11-14_iteration` | Nate | Mass-optimization pass: chassis, EDF mounting, servo-to-body mount (takes 1 and 2), cone and hull shells | `11-14 Rocket_Assy.SLDASM` | — |
| `2026-11-16_mass-optimization_nate` | Nate | Further mass optimization; two EDF-mounting variants in the `EDF mounting take 1/` and `take 2/` subfolders | `11-16 Rocket_Assy.SLDASM` | `STLs/` |
| `2026-11-16_servo-linkage_alec` | Alec | Alternative: servo placed above the pivot, driving the EDF through a linkage | `ServoLinkageAssembly.SLDASM` | `*.STL` |
| **`2026-11-22_iteration-with-guards`** | Nate, Kailash | **Current rocket.** Adds the left/right guards (hard stops), ballast, servo mount, servo-to-EDF coupling | `11-22 Rocket Assy w Guards.SLDASM` | **`prints/`** |
| **`2026-12-02_exhibit-ui_joystick-lcd`** | Nate | **Exhibit interface:** joystick holder (base + cover) and LCD 1602 | `UI assembly.SLDASM`, `JOYSTICK ASSY.SLDASM` | `12-5 STLs/` (latest holder) |

The "By" column comes from the git history, so check with the team before relying on it.

## Rules (so assemblies keep opening)

- **Never rename or move a part outside SolidWorks.** An assembly finds its parts by file name, and looks first in its own folder. Renaming a part in File Explorer or git breaks every assembly that uses it. (Moving or renaming a whole iteration folder is fine; that's all the Dec 2026 reorganization did.)
- **A new iteration gets a new folder:** copy the previous one (or use SolidWorks *Pack and Go*) into `cad/YYYY-MM-DD_short-name/`.
- **SolidWorks files can't be merged by git.** Pull before you open anything, say in the group chat which assembly you're editing, and push right after you close it.
- **Put STL exports next to the assembly they came from**, in a `prints/` subfolder.

**If SolidWorks says it can't find a referenced part** after the reorganization: an assembly may have pointed at a part in a *different* iteration folder, whose name changed. Click **Browse** and find the part in its new folder using the table in [`../docs/REORGANIZATION.md`](../docs/REORGANIZATION.md). Save the assembly, and it remembers the new location.
