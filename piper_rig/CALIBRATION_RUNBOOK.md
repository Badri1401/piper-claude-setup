# Calibration runbook: bimanual Piper X with the ChArUco board

One calibration of the rig, used by every controller (Claude: `claude_piper`, DreamZero: `dream_sample`, pi0.5 later).
The `piper_rig/` folder is **identical in both repos**. Run it from either; the results go to ONE file on the rig PC:
`~/piper_rig_data/calibration.json` (every change keeps the old one in `~/piper_rig_data/backups/`).

**Boards** (presets in `boards/`, the active one is `board.json`; see step 2):
- First board, from its printed label (photo `board_photo.jpg`): ChArUco **9 x 12**, square **30 mm**, marker **22 mm**,
  **DICT_5X5_100**, OpenCV **legacy=False**. The photo gives 88/88 corners with these settings and 0 with legacy=True.
  Too small for the external camera on the table (step 2).
- Table boards for steps 6-10 (A1 PDFs in `boards/`): **5 x 7, 110 mm squares, 82 mm markers** (24 corners, markers
  ~46 px in the external camera on the table) or **6 x 8, 90 mm, 68 mm** (35 corners, ~38 px). Both DICT_4X4_50,
  legacy=False.

**What gets measured, and by which step** (nothing typed by hand except the ruler readings and one x/y answer):

| Value in calibration.json | Step | Tool |
|---|---|---|
| board square size, thickness | 2 | `board_check.py --set-measured` (ruler) |
| camera devices, USB ports, stream size | 3 | `cam_probe.py` |
| CAN USB ports, firmware | 4 | `arm_probe.py` (read-only) |
| K, D of all 3 cameras | 5 | `capture.py intrinsics` + `solve.py intrinsics` |
| wrist camera on each flange (`T_flange_camera`) | 7-8 | `capture.py handeye` + `solve.py handeye` |
| base positions + yaw, table, external camera pose | 9 | `solve.py world` |
| `tcp_m`, approach axis, jaw axis, touch check | 10 | `capture.py pivot` + `solve.py pivot` |
| axes and e-stop gates | 11 | you, then `rig_calib.py gate` |

## Terminals (all on the Jetson's own screen: the capture windows need a display)
| Terminal | Used for |
|---|---|
| **T1** sudo | CAN bring-up, once per boot (you run it) |
| **T2** work | every `piper_rig` command below: `cd ~/dream_sample` (or your `claude_piper` clone) |
| **T3** watch | `claude_piper/pose_check.py --watch` in step 11 |

In T2, use the repo's own venv: `PY=.venv/bin/python` (dream_sample: `bash jetson/setup_jetson.sh`; claude_piper:
`bash jetson/setup.sh`). It needs numpy and opencv >= 4.8 (both are already in the requirements files).

## Safety (read before step 7)
- Only `capture.py ... --move` moves an arm: it enables it, then each key press = one small move (10 mm / 5 deg,
  3 mm / 2 deg or 1 mm / 1 deg) at `--speed 10` %, inside a +-20 cm box around where the arm started. It never disables the arm.
- E-stop in your hand whenever `--move` runs. One arm at a time; the other arm stays still.
- Without `--move` every tool only READS the arms.
- Do not loosen `--speed` (max 20) or `--box-cm` without a reason.

---

### 0. Offline check on the Jetson (T2, no hardware, ~5 s)
```bash
$PY piper_rig/selftest_calib.py      # expect: selftest_calib: 11/11 passed
$PY piper_rig/rig_calib.py selftest  # expect: rig_calib selftest: N/N groups passed (SKIP lines are fine when the other repo is not next to it)
```
Fail: paste the output; do not continue.

### 1. CAN up (T1, sudo, once per boot)
As `dream_sample/jetson/JETSON_STEPS.md` steps 3-6 (can-utils/ethtool, name ports `can_left` / `can_right`, activate).
Expected: `ip -br link | grep can` shows `can_left` and `can_right` UP.

### 2. Board: measure and prepare (T2)
**Two boards (2026-12-04).** The external camera is very wide-angle: on the table it cannot read the 9x12 / 30 mm board
(markers ~11 px, 0 corners; simulation: needs ~27-30 px). Use:
- 9x12 / 30 mm (`boards/charuco_9x12_30mm.json`): intrinsics (step 5) of the wrist cameras, and of the external camera
  held within ~40 cm of it.
- 5x7 / 110 mm, DICT_4X4_50 (`boards/charuco_5x7_110mm.json`): steps 6-10 (board on the table). Print
  `boards/charuco_5x7_110mm_A1.pdf` on A1 at 100 %, mount flat on foam board, matte. Then
  `$PY piper_rig/board_print.py charuco_5x7_110mm --use`, measure (`--squares-mm` = all 5 squares, about 550 mm), and
  use a NEW `--session` (a session keeps its board in `sessions/<s>/board.json` and refuses another one).

1. With a steel ruler, measure **9 squares along the short side** (label says 270.0 mm) and the **board thickness** (paper + backing).
2. `$PY piper_rig/board_check.py --set-measured --squares-mm <ALL squares along the short side> --thickness-mm <mm>`
   (9x12: 9 squares ~270 mm; 5x7: 5 squares ~550 mm; 6x8: 6 squares ~540 mm). Expected: `board.json: square ... mm`.
   Refused if more than 5 % off the printed size: re-measure (or re-print at 100 %).
   Switching boards: `$PY piper_rig/board_print.py <preset> --use` (keeps each board's measurement in
   `boards/<preset>.measured.json` and restores it when you switch back).
3. The board must be flat and rigid. Your photo shows a **strong glare** in the middle: turn the board or the light
   until no white patch covers squares (glare = missed corners or rejected captures).

### 3. Cameras (T2)
```bash
$PY piper_rig/cam_probe.py
```
Expected: one line per camera with `3840x1200 @ <fps>` and a snapshot in `~/piper_rig_data/cam_probe/`. Open the
snapshots to see which is which (cover one lens with a hand and run again if unsure). Then, with the three by-path names:
```bash
$PY piper_rig/cam_probe.py --assign external=/dev/v4l/by-path/<...>-video-index0 \
    left_wrist=/dev/v4l/by-path/<...>-video-index0 right_wrist=/dev/v4l/by-path/<...>-video-index0
```
Expected: three lines `layout side_by_side`, then `updated ~/piper_rig_data/calibration.json`.
Fail: `no frames` = camera busy (close other programs) or wrong node. A size other than 3840x1200 is recorded as it is
(the eye crop follows it); paste it to Claude if unexpected. The size a camera REPORTS can be wrong: the SC233HGS
units have the 1080/1200 modes swapped (ask 3840x1080 to get 3840x1200). `--assign` finds the mode that really gives
3840x1200 and stores it as `stream.request`; every line must say 3840x1200. `$PY piper_rig/cam_modes.py` reads the
real size of every mode from the stream itself. Details, frame rates, H.264 recording: `piper_rig/CAMERAS.md`. "Left/right wrist" = left/right ARM seen from behind the arms.

### 4. Arms, read-only (T2)
```bash
$PY piper_rig/arm_probe.py
```
Expected: per arm `usb ...  firmware {...}` and a flange pose. Fail: `CAN interface ... not found` -> step 1.

### 5-9 short route used on the rig (2026-12-05): board taped first, no board held by hand
The A0 5x7/140 board is taped on the table (session `s2`). Per arm, ONE `capture.py handeye --move` session (step 7)
gives both the wrist camera's lens and its hand-eye; the fixed external camera gets f only from its one view.
```bash
$PY piper_rig/capture.py handeye --arm left --session s2 --move     # 15-20 captures; no intrinsics yet = no PnP check, coverage grid shown
$PY piper_rig/solve.py intrinsics --cam left_wrist --from handeye --session s2
$PY piper_rig/solve.py intrinsics --cam external   --from fixed   --session s2   # merges the external views of all captures
$PY piper_rig/solve.py handeye --arm left --session s2               # then the same three for --arm right, then step 9
```
Limits as below (wrist: views >= 12, rms <= 1 px; hand-eye: >= 10 captures, rotation range >= 30 deg). The external
camera's distortion is NOT measured (one view): K = f only, principal point at the centre, D = 0; the solve prints how
far its pose moves when k1 is let free (about 40 mm on 2026-12-05). Good enough for the world solve, which takes the
arm bases from the two hand-eyes; not for turning external pixels into 3-D points.

### 5. Intrinsics of each camera (T2; no arm motion; ~5 min per camera)
```bash
$PY piper_rig/capture.py intrinsics --cam left_wrist  --session s1
$PY piper_rig/solve.py   intrinsics --cam left_wrist  --session s1
```
Hold the board in front of the camera, 25-60 cm away. **15-25 captures**: tilt it +-30 deg both ways, near and far, put
it in every corner of the picture. Hold still, SPACE. `x` deletes the last capture, `q` ends.
Pass: `views >= 12`, `reprojection rms <= 1.0 px` (proposed limit). Fail: drop the worst view (`--exclude N`) or add views.
Repeat for `--cam right_wrist` and `--cam external` (for the external camera, carry the board around the table).

### 6. Fix the board on the table (do not touch it until step 10 is done)
Flat, taped on all 4 sides, where **both wrist cameras can see it from above** and the **external camera sees all of it**.
Check: `$PY piper_rig/board_check.py --cam external` (many corners, ideally all: 24 on 5x7, 35 on 6x8). Use the table
board here and a new session (e.g. `s2`) for steps 7-10.

### 7. Hand-eye, left arm (T2; `--move` moves the arm: e-stop in hand)
```bash
$PY piper_rig/capture.py handeye --arm left --session s1 --move
```
Press Enter at the prompt (the arm enables and holds). Keys in the window: `w/s` x+-, `a/d` y+-, `r/f` z+- (base frame),
`i/k j/l u/o` turn about the flange x/y/z, `1/2/3` step size. **12-20 captures**: wrist camera 30-50 cm above the board,
tilted 10-30 deg, and turned about the flange z (`u/o`) between captures so that the window shows `rotation range` > 40 deg.
Each capture: stop jogging, wait 1 s, SPACE. Rejections (`moved`, `corners`, `PnP rms`) are not saved: just redo.
Then:
```bash
$PY piper_rig/solve.py handeye --arm left --session s1
```
Pass: `captures >= 10`, `rotation range >= 30`, `board spread <= 5 mm`, `leave-one-out <= 5 mm` (proposed limits),
camera within 0.2 m of the flange. Fail: more captures with more rotation, or `--exclude` the worst.

### 8. Hand-eye, right arm: same as 7 with `--arm right` (board NOT moved).

### 9. World frame (T2)
```bash
$PY piper_rig/solve.py world --session s1
```
It defines the world frame like `claude_piper/rig.py`: origin on the table midway between the bases, +y towards the left
base, +z up, +x forward. It writes both base positions and yaws, the external camera pose and (first time) a PROPOSED
box per arm. Pass: base tilt <= 2 deg each (rig.py models yaw only), board centre x > 0 (else the CAN names are swapped).
Look at the proposed `box_world_m` in `calibration.json`; change it if needed and delete its `_box` note.

### 10. Fingertip (TCP) by touching one corner, each arm (`--move`, e-stop in hand)
Pick a corner id near the board centre: `$PY piper_rig/board_check.py --cam left_wrist` shows the ids (centre
corners: 9x12 43 or 44, 5x7 9, 10, 13 or 14, 6x8 17; corner 40 of the 9x12 board is at its EDGE).
```bash
$PY piper_rig/capture.py pivot --arm left --corner 17 --session s2 --move
```
`c` closes the gripper. Bring the closed fingertips down onto the corner with step `3` (1 mm) until they **just touch**
(do not press), SPACE. Lift 2 cm (`r`), tilt 5-10 deg (`i/k/j/l`), come back onto the SAME corner, SPACE. **6 touches**
with different tilts (aim for 20-30 deg between them). Then point the gripper straight down, `q`, and answer whether the
jaws close along the base x or y. Then:
```bash
$PY piper_rig/solve.py pivot --arm left --session s1
```
Pass: `touches >= 5`, `tilt range >= 20`, `pivot rms <= 2 mm`, `tip off the approach axis <= 5 mm`,
`touch vs camera <= 10 mm` (all proposed). The last one checks hand-eye + world + TCP together against a real touch.
Repeat for `--arm right`. `tcp_m` is the closed fingertip end (safe for the table-height limits).

### 11. Manual gates (T2 + T3)
1. Generate Claude's rig.json: `$PY piper_rig/rig_calib.py claude -o <claude_piper>/rig.json`
   (refused while any automatic value is missing; the two manual gates may still be open: it then prints WARN).
2. Axes, T3: `cd <claude_piper> && .venv/bin/python pose_check.py --watch`, move each gripper (jog in step 10's tool,
   or leave it) +x forward / +y left / +z up: the printed pinch point must move the same way.
   Then `$PY piper_rig/rig_calib.py gate --gate axes --passed yes --evidence "pose_check, both arms, $(date +%F)"`.
3. E-stop: arm enabled and holding, press the e-stop, see it stop safely.
   `$PY piper_rig/rig_calib.py gate --gate estop --passed yes --evidence "<what you saw>"`.

### 12. Final check and controller settings (T2)
```bash
$PY piper_rig/rig_calib.py check                              # expect: 0 FAIL
$PY piper_rig/rig_calib.py claude -o <claude_piper>/rig.json  # Claude controller
$PY piper_rig/rig_calib.py dream --arm right                  # flags to paste into run_dream.py
$PY piper_rig/rig_calib.py pi05                               # camera keys + state order (ALOHA layout)
```

### 13. Keep it in both repos (T2)
```bash
cp ~/piper_rig_data/calibration.json ~/dream_sample/piper_rig/calibration.json
cp ~/piper_rig_data/calibration.json <claude_piper>/piper_rig/calibration.json
cd ~/dream_sample && git add piper_rig/calibration.json && git commit -m "piper_rig: calibration $(date +%F)" && git push
cd <claude_piper> && git add piper_rig/calibration.json && git commit -m "piper_rig: calibration $(date +%F)" && git push
```
Session data (images, captures) stays in `~/piper_rig_data/sessions/`. Paste the solve outputs to Claude for review.

## When to redo what
| Change | Redo |
|---|---|
| a wrist camera or its mount moved | 7 or 8 (+ 10 for the touch check) |
| an arm base moved | 7-10 (board fixed again) |
| the external camera moved | 6 + 9 (hand-eye stays valid if the wrist cameras did not move: one new `handeye` capture each is enough) |
| new fingers | 10 |
| camera focus / resolution changed | 5, then 7-9 |

## Limits of this calibration
- The pass limits marked "proposed" are suggestions, not agreed numbers (fr3 used 5.5 mm for its touch test).
- The hand-eye uses OpenCV `calibrateHandEye` (5 methods, the most consistent one kept); there is no joint bundle
  adjustment. The touch check in step 10 is the independent test.
- The controllers still read the camera through `hw.LiveCams` at 640x480 without the eye crop: the calibration is
  done on the full 1920x1200 left eye. Intrinsics do not carry over to another resolution.
- Only tested offline (synthetic images and the real board photo). Not yet run on the rig.
