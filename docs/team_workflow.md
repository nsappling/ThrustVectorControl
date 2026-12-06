# Team workflow

How we keep this repo working for four people plus Claude. (This used to be the bottom of the main README.)

## Every time
1. **Pull before you start:** `git pull`. CAD files can't be merged, so **pull before you open SolidWorks**, and say in the group chat which assembly you're editing.
2. **Make the change.** Open sketches straight from `firmware/` in the Arduino IDE (Board: Teensy 4.1), or ask Claude to edit them. Upload and test.
3. **Commit what works**, with a message that says what changed and whether it was tested on hardware. For example: `TVCPIDLiveTuning: kd 0.6 -> 0.5, tested on the rig`.
4. **Push:** `git push`.

## Rules that save us pain
- **Keep the repo out of OneDrive/Dropbox/iCloud.** Sync tools corrupt git folders and create conflict copies. Clone to something like `C:\GitHub\ThrustVectorControl`.
- **Arduino:** a sketch must live in a folder with the same name as its `.ino` file. To make a new test: `firmware/tests/my_test/my_test.ino`.
- **SolidWorks:** never rename or move a part outside SolidWorks; assemblies find parts by file name. Moving a whole iteration folder is fine. A new design iteration gets a new folder: `cad/YYYY-MM-DD_short-name/`.
- **Wiring changes:** update `docs/pinout.md`, the relevant `docs/icd/` file, and `docs/wiring/tvc_harness.yml` (then run `wireviz docs/wiring/tvc_harness.yml`) in the same commit.
- **Commit gains you settle on** into the sketch's defaults. Keep only the test logs worth keeping.
- **The exhibit page is live** at https://nsappling.github.io/ThrustVectorControl/ground/exhibit/, served by GitHub Pages from `ground/exhibit/` on `main`. Don't move that folder or the link (and anything printed with it) breaks.

## If git gets into a mess
1. Back up your folder (copy it somewhere).
2. In the repo folder:
   ```
   git merge --abort
   git fetch origin
   git reset --hard origin/main
   ```
   This makes your copy match GitHub exactly and discards local changes, hence step 1.
3. Copy back any of your own files from the backup, then `git add`, `git commit`, `git push`.

For a SolidWorks file in conflict, pick one whole version: `git checkout --theirs "path/file.SLDPRT"` (GitHub's) or `--ours` (yours), then `git add` it and commit.
