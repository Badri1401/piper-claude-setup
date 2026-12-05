# Calibration 2026-12-05 (session s2, A0 board 5x7/140 taped on the table)
- Board: 5 squares = 700 mm (operator), thickness 0.1 mm (plain paper taped on the table, operator). Active board.json = A0 preset.
- New route (runbook "5-9 short route"): per arm ONE `capture.py handeye --move` gives the wrist lens
  (`solve.py intrinsics --from handeye`) and the hand-eye; the fixed external camera gets f only from its one view
  (`--from fixed`, corners merged over all captures, kept where >= 2 captures agree within 1 px).
- capture.py: other cameras shown beside the main view (fits 1920 px); started without a terminal, `--move` asks ENTER
  in the window (the operator at the rig enables the arm, not Claude).
- Results in ~/piper_rig_data/calibration.json:
  - left_wrist lens: 13 views, 0.55 px, fx 650.9 fy 653.5 cx 951.5 cy 578.4. PASS.
  - external: f 614.8 px, 19/24 corners, 0.89 px, distortion not measured; pose about +-20-30 mm (f moves 615-642 with
    the corner set). PASS.
  - left hand-eye: camera 99 mm from the flange; board spread 18.8 mm / ~1 deg, LOO 7.3 mm: FAILS the proposed 5 mm,
    ACCEPTED by the operator (TODO F4: play in arm and camera mount; joint fit 8.4 px = arm pose vs camera ~1 deg).
- Right side: `can_right` up; right wrist camera (USB 2.2) NOT detected since the 16:36 boot: reseat its cable.
- Git: 2026-12-04 22:51 commit lost in a power cut (8 empty objects); repaired, re-committed (e892239);
  core.fsyncObjectFiles=true; autopush.sh now logs a damaged repo as FAILED. Backup ~/piper-claude-setup.git-backup-2026-12-05.tgz.
- 17:27 right camera cable replaced (0 USB errors since). Right lens 0.55 px PASS; right hand-eye 12.0 mm ACCEPTED
  (#0-#2 excluded). World written: bases y +-0.2248 m, z 0.365 / 0.377 m, yaw 5.4 / 4.8 deg; left tilt 2.85 deg
  ACCEPTED (F5). All numbers: CALIBRATION_BASELINE.md. solve.py --accept REASON (handeye, world); rig_calib check shows
  an accepted tilt as WARN.
- Next: `arm_probe.py` (usb_port, firmware: read-only), touch test (pivot) both arms, check the PROPOSED boxes,
  axes + e-stop gates, then `rig_calib.py claude -o rig.json`; V6 (LiveCams 640x480, no eye crop) before the dry run.

# START HERE 2026-12-05: where calibration stopped (written 2026-12-04 23:00)
**Goal now:** intrinsics of BOTH wrist cameras (runbook step 5), session `s1`, 9x12 / 30 mm board held by hand, no arm.

**State**
- Left wrist (`port 2.1`, ar0234): 8 captures in `~/piper_rig_data/sessions/s1/intrinsics_left_wrist.jsonl`, all
  in the CENTRE ninth of the picture (corners reach x 565-1288 / 1920, y 130-750 / 1200). Solve: rms 0.33 px but only
  8 views (needs >= 12) -> **NOT written**. Edges of the picture are missing: the lens distortion there is unmeasured.
- Second try with the new coverage guide: 0 new captures; one SPACE was REJECTED with 8 corners (need >= 12). The
  operator said "not working". Cause NOT known (no frame was saved then). `capture.py` now saves every rejected frame
  to `sessions/s1/rejected/` so the next failure can be diagnosed from the picture.
- Right wrist (`port 2.2`): camera REPLACED 2026-12-04 22:30 by an ar0234 (sharp: edge width 1.92 px, old 3.2).
  `cam_probe --assign` redone (all three real 3840x1200; right wrist now asks 3840x1200). 0 intrinsics captures.
- External (`port 2.3`, SC233HGS): 0 intrinsics captures (window opened earlier, closed with 0).

**Changed today (tested 22:45 after the last change: test_claude 13/13, selftest_calib 17/17; dream-sample
selftest_calib 17/17; piper_rig mirrored to ~/Documents/dream-sample, NOT committed there. Not re-run tonight:
rig_calib selftest, dream-sample test_all)**
- `calib_core.detector_params()`: tuned marker decoding (cell centres, 10 px/cell, error correction 1.0). The default
  found 5-8 % of ChArUco corners at 20-38 px markers on these soft cameras; tuned 71-98 %; 0/2543 wrong corners.
- `capture.py` intrinsics: 3x3 coverage grid (red = needs 2 captures, green = done) + yellow "NEXT: put the board in
  the ..." line; rejected frames saved.
- `board_scale.py`: px/mm + marker size at a placement; `--guided` on-screen sweep (COME CLOSER / STEP BACK / HOLD
  STILL), `--sheet DICT_4X4_50:20-25` for the 38 mm marker sheet, `--preset`, `--exposure`; logs every frame.
- Board decision (piper_rig/CAMERAS.md "Board decision numbers"): DICT_4X4 decodes 100 % from 24.6 px on the external
  camera; print `boards/charuco_5x7_140mm_A0.pdf` (worst marker 28.6 px = 1.16x, 24 corners = 2x). TODO G7.

**Tomorrow, in order**
1. Open the left wrist window: `.venv/bin/python piper_rig/capture.py intrinsics --cam left_wrist --session s1`
   (CAN not needed). Hold the 9x12 board 25-60 cm from the LEFT gripper camera; follow the yellow NEXT line.
2. If REJECTED again: look at `~/piper_rig_data/sessions/s1/rejected/*.jpg` (board cut off? too small? glare? fingers
   on the pattern?). The capture needs >= 12 corners (`--min-corners`); near the picture edge part of the board may be
   outside: hold it so it OVERLAPS the red box, not centred in it.
3. `solve.py intrinsics --cam left_wrist --session s1` (pass: views >= 12, rms <= 1.0 px). Then right_wrist, then
   external (carry the board around the table).
4. Open questions for the operator: is 38 mm the black square of the sheet markers; were the arms moved by hand
   (left wrist view changed 21:55); board.json 270 / 5 mm still the runbook example, not measured.

# Handover update 2026-12-04 21:10: table board, board presets, test fixes
- External camera on the table: 0/88 corners of the 9x12/30 mm board (markers ~11 px; tuning/upscaling/CLAHE: still 0).
  Simulation: reliable from ~27-30 px. New presets `piper_rig/boards/`: 5x7/110 mm (~46 px, 24 corners, 24/24 when
  composited into the real frame) and 6x8/90 mm (~38 px, 35 corners). A1 PDFs made by `board_print.py`, checked by
  rendering back (24/24 at 110.04 mm, 35/35 at 90.04 mm). Not printed yet.
- Sessions keep their board (`sessions/<s>/board.json`); `board_print.py <preset> --use` switches the active board and
  keeps/restores each board's ruler measurement. Intrinsics in `s1` (9x12 held close), table steps in `s2`.
- Fixed: runbook pivot example `--corner 40` is at the 9x12 board's EDGE (centre: 43/44; 5x7: 9/10/13/14; 6x8: 17);
  capture.py now refuses a corner id the board does not have. selftest_calib used the ACTIVE board (broke on a big board)
  and had a half-pixel render offset (1.6-1.95 mm PnP error on big boards, 0.01-0.02 mm after the fix): now runs on a
  preset (`SELFTEST_BOARD=`), 16/16 (9x12), 14/14 (5x7, 6x8). capture.py shows CAPTURED / REJECTED in the window.
- `board_scale.py` (new): external at the base plane 0.386 px/mm (5th pct) -> 5x7 markers 30.3 px after the 4.6 %
  tool error (target 27 = 18 x 1.5): 5x7 passes, 6x8 (25.1) does not. Far edge needs >= 0.345 px/mm: MEASURE (CAMERAS.md).
  OpenCV's default floor rejects markers < 14.4 px on a 1920 eye. The big tags on the table: 0 decoded by all 4 OpenCV AprilTag families (bits outside the black ring: looks like tagStandard41h12, unverified; pupil-apriltags install was blocked).
- 21:40 placement (CAMERAS.md "Second set"): 9x12 farther out reads 0.308 px/mm -> 5x7 only 24.1 px there (target 27):
  keep the big board's far edge where board_scale reads >= 0.345. Right wrist camera is BLURRED (Laplacian 383 vs
  2010/2785): 0/54 decoded at 12-21 px; fix lens/focus. 38 mm DICT_4X4 at ~14 px on external: 1/6 decoded (real).
- 22:05 profile far->near 0.285..0.361 px/mm: the printed 5x7/110 gives only 22.3 px at the far side (1.24x). New
  presets meeting 1.5x at the worst measured spot: 4x6/135 A1 (27.5 px, 15 corners), 5x7/140 A0 (28.6 px, 24 corners),
  both PDFs verified, selftest 15/15 each (selftest now keeps its external camera <= 1.9 m). Operator to choose.
- 22:20 MAIN FIX: `calib_core.detector_params()` (read cell centres, 10 px/cell, error correction 1.0): ChArUco
  corners at 26-38 px went from 5-8 % to 71-77 % (manual exp) / 87-98 % (auto exp), 0/2543 wrong corners. Keep AUTO
  exposure. Default OpenCV decoding was unusable with these soft cameras. Next: print the A4 4x4 test board
  (`charuco_5x7_38mm_test_A4.pdf`) and run `board_scale.py --guided --preset charuco_5x7_38mm_test` to get the real
  4x4 curve, then pick the table board.
- 22:35 4x4 sheet sweep (external, auto exp, tuned decoder): 100 % decoded from 24.6 px (81-100 % at 18-24 px). Board
  pick: 5x7/140 on A0 (worst marker 28.6 px = 1.16x, 24 corners = 2x the 12 needed). Right wrist camera REPLACED by an
  ar0234 (edge width 1.92 px, was 3.2): re-assigned with cam_probe (asks 3840x1200 now); needs its own intrinsics.
- Open: wrist cameras' view of a 550x770 board at hand-eye height (needs >= 12 corners); board.json 270/5 mm unconfirmed.

# Handover update 2026-12-04 20:15: cameras at 3840x1200, H.264 recording
- Tests: test_claude 13/13 (new `t_h264_record`), selftest_calib 13/13, rig_calib selftest 8/8; dream-sample test_all 19/19.
- dream-sample pulled to `acf018a` (TODO.md conflict resolved: J1, J3 ticked; J2 unticked, bar now 19/19).
- SC233HGS cameras (external 2.3, right_wrist 2.2) swap the 1080/1200 UVC modes: ask 3840x1080 to get 3840x1200.
  `cam_probe --assign` now stores `stream.request`; `calib_core.Cam` and dream-sample `hw.py` ask it. Roles assigned:
  external 2.3, left_wrist 2.1 (ar0234), right_wrist 2.2. All three verified 1920x1200 per eye through `Cam`.
- `record_h264.py`: raw camera H.264 to `runs/rec/<time>/` (+ per-frame csv), 30.0 fps x3, 3.3 MB/s, no decode.
- New: `piper_rig/CAMERAS.md` (all findings + new-setup checklist), `piper_rig/cam_modes.py`, `piper_rig/uvc_xu.py`
  (read-only). piper_rig identical in both repos except `board.json` (270.0 / 5.0 mm = runbook example: confirm).
- Camera commands were run by Claude at the user's explicit request (cameras only; arms untouched).
- Next: confirm board numbers, then intrinsics x3 at 3840x1200 (runbook step 5).

# Handover — Jetson bring-up, before camera calibration — 2026-12-04 19:30 (G1 done)
**Start here.** Sections below this one are older history. Also read `TODO.md` and `CLAUDE.md`.
Project folder moved 2026-12-04 to `~/piper-claude-setup` (was `~/Documents/piper-claude-setup`). Outside it: the CAN
driver `~/piper_workspace/gs_usb_driver/gs_usb.ko`.

## Goal
Calibrate the cameras with `piper_rig/CALIBRATION_RUNBOOK.md`, then let Claude drive both Piper X arms.

## Done so far (verified in this chat)
- Pulled to `e78d3e6` (piper_rig, CLAUDE.md, HANDOVER.md); one `hw.py` conflict resolved, both sides kept.
- Fixed: `hw.PiperX.pose()` returned zeros for CAN frames not yet received (test `t_partial_pose`; real arms: 10 equal reads).
- New: `home.py` (enable + joints to 0°), `ee_check.py`, `gripper.py open|close`, `joint_test.py` (each motor + gripper).
  `hw.py` gained `joints()`, `move_joints()`, `motor_faults()`.
- Real arms: `can1` and `can2` both reached home; both grippers opened to 30 mm and closed.
- NOT run on the arms: `joint_test.py`, `gripper.py`, `ee_check.py --up`, `home.py` after its move_to refactor.

## Decisions and why
- "Home" = all six joints 0° (the user's "straight" was read the same way; not confirmed).
- `home.py` clamps goals to SDK joint limits: `move_j` clamps silently, and the arms rest slightly outside them.
- The user asked Claude to run arm commands several times; CLAUDE.md still says the user runs hardware. Rule unchanged.

## Key numbers (value — source)
- test_claude 12/12, sdk_check 4/4, selftest_calib 11/11, rig_calib selftest 8/8 with 1 SKIP — runs 2026-12-04.
- Home flange pose 97, 0, 217 mm in each base frame — CAN feedback. Gripper 30 mm read 28.6 early — ee_check.

## State at 18:50 (Jetson booted 17:10)
- `gs_usb` loaded; `can1`, `can2` DOWN. Their USB ports are now 1-2.4.3 and 1-2.4.2 (earlier 1-2.4 and 1-2.1), so
  do NOT assume `can1`/`can2` are the same physical arms as before. Arm power / enable state: unknown (CAN down).
- Three camera units listed (none probed or looked at since replug), by-path `...usb-0:2.1` ar0234_mic (video4),
  `...usb-0:2.2` SC233HGS (video2), `...usb-0:2.3` SC233HGS (video0). Which is external / left / right: unknown.

## Files and commands
- Uncommitted: CLAUDE.md HANDOVER.md README.md TODO.md hw.py test_claude.py; untracked ee_check.py gripper.py
  home.py joint_test.py. Pre-pull backup: `runs/backup_before_pull/`. Listen-only CAN tools: `runs/tools/state.py`,
  `runs/tools/faults.py` (hard-coded can1/can2). `runs/` is gitignored.
- CAN after reboot: `sudo insmod ~/piper_workspace/gs_usb_driver/gs_usb.ko` (skip if `lsmod` shows gs_usb), then
  `sudo ip link set canX type can bitrate 1000000 && sudo ip link set canX up`.
- Tests: `.venv/bin/python test_claude.py`, `.venv/bin/python piper_rig/selftest_calib.py`.

## Open problems
- G1 done 19:30: `.venv` now has `opencv-python==5.1.0.95` (QT5 GUI); `requirements.txt` says `opencv-python>=4.8`
  (was -headless). Test window opened on DISPLAY :1; 12/12, 11/11, 8/8 after. Fresh `setup.sh` with it not re-run.
- Board not measured (`piper_rig/board.json` `measured: false`). No `rig.json`. No API key file. Repo privacy (A4) unchecked.
- F2 unexplained wrist movement during read-only opens; F3 `can1` J2 stall/overcurrent, cause unknown (TODO).
- The jog in `capture.py --move` does not check motor driver faults.
- `hw.LiveCams` reads 640x480 without the eye crop (TODO V6).
- Local `dream-sample` was 7 commits behind; its GitHub `piper_rig/` matched this repo's.

## Exact next step
1. Bring CAN up; `.venv/bin/python gripper.py open --can can1 --width 30` to see which arm is `can1`; rename to
   `can_left` / `can_right` (`sudo ip link set can1 down && sudo ip link set can1 name can_left && sudo ip link set can_left up`).
2. `.venv/bin/python piper_rig/cam_probe.py` (runbook expects 3840x1200), assign roles; measure the board (step 2).

---

# HANDOVER: claude_piper (Claude Opus 5.5 on the bimanual Piper X), 2026-12-03

## Update 2026-12-04: shared rig calibration `piper_rig/` (same folder in dream-sample and piper-claude-setup)
- **What:** one calibration of the rig (`~/piper_rig_data/calibration.json` on the rig PC), used by every controller.
  Run it with `piper_rig/CALIBRATION_RUNBOOK.md` (terminals T1-T3, steps 0-13, pass limits, failure branches).
- **Board:** read off its label (`piper_rig/board_photo.jpg`): ChArUco 9x12, 30 mm squares, 22 mm markers, DICT_5X5_100,
  legacy=False. The photo gives 88/88 corners; legacy=True finds 0.
- **Fills:**
  - camera devices (by-path), USB ports, firmware;
  - K/D of all 3 cameras;
  - wrist camera on each flange (hand-eye);
  - base xyz/yaw, table, external camera pose;
  - tcp_m, approach/jaw axes (pivot on a board corner);
  - touch-vs-camera gate.

  Then it generates claude `rig.json`, the `run_dream.py` flags and the pi0.5 (ALOHA layout) keys.
- **Tests (laptop, OpenCV 5.1.0):** `piper_rig/selftest_calib.py` 11/11, `piper_rig/rig_calib.py selftest` 9/9,
  `test_claude.py` 11/11. **Not run on the rig yet.**
- **Open:**
  - "Proposed" pass limits (5 mm spread, 10 mm touch, 1 px) are not agreed.
  - The proposed boxes need your check.
  - `hw.LiveCams` still reads 640x480 with no eye crop.
  - The jog (`capture.py --move`) is the first `move_p` on the real arm.
- **Next:** runbook step 0 on the Jetson; paste each `solve.py` output.

## Goal (user, 2026-12-03)
Run **Claude Opus 5.5, effort high** (not DreamZero / Dream 0, not pi0.5 for now) as the controller of the bimanual
AgileX Piper X rig, first real run TODAY. Own repo https://github.com/Badri1401/piper-claude-setup (public; user makes it private
~2 h after 2026-12-03 17:45: TODO A4). Locally at `Teleop/dream_sample/claude_piper/` (gitignored by dream-sample).

## What it is (verified by reading and testing the code)
- Each turn Claude gets 3 pictures (external, left wrist, right wrist) + obs.json (both pinch points, yaw, pitch,
  gripper cm, holding, gap between grippers) and answers with ONE command: goto, move_by (≤10 cm), rotate_by (≤30°),
  open_gripper, close_gripper (grasp_failed if jaws close on nothing), home, done; each names `arm` left/right.
- Ported from FR3 repo `VLA Eval/fr3-hand-eye-calibration`, `kosha_real/baseline` on branch `roboharness-flow` @ 56dcf42:
  agent_loop caps (30 moves, 3 invalid in a row, $3 cap), hedged retry, logs; anthropic_client/hedge/progress copied.
  Hardware/CAN/progress/rig-check code copied from the sibling repo dream-sample.
- Safety before any motion: steps ≤5 cm/10°, every step checked (per-arm box, pinch ≥0.5 cm / wrist ≥5 cm above table,
  reach 0.55 m, no upward pitch, grippers ≥15 cm apart, one arm moves at a time). Dry run unless `--execute`;
  with `--execute` Enter before every motion. Never `disable()`. Elbow-vs-elbow NOT checked.

## Decisions and why
- No depth/calibration tools (look_at, deproject, mark_points, constrain, exec_plan, overlays): rig has no depth camera,
  no hand-eye calibration, no cuRobo. Claude estimates from pictures using the grippers as rulers.
- `unreach_grace_s` 0.5: a "no solution/singularity/joint limit" status counts only 0.5 s after a step is sent, in case
  the status is stale from the previous command (unverified on the arm, TODO V3).
- Dry run keeps a real 0.0 gripper reading (was `or`, which turned closed into open). Fixed 2026-12-03.
- Own `.venv` in this folder (anthropic 2.16.0 needs Python ≥3.10: laptop yes, JetPack 6 yes, JetPack 5 no).
- pyAgxArm facts checked in installed source (pinned d90e234): get_flange_pose [x,y,z,r,p,y] m/rad, XYZ extrinsic
  = Rz·Ry·Rx (matches rig.rpy_to_R); move_p roll/yaw in [-π,π], pitch [-π/2,π/2], MOVE P (joint-interpolated);
  arm_status 0 ok, 1 estop, 2 no solution, 3 singularity, 4 joint limit, 7 collision; Piper X driver subclasses Piper.

## Numbers (all from runs on 2026-12-03, laptop x86_64, Python 3.10.12)
- `test_claude.py` 11/11 groups (≈2 s); `sdk_check.py` 4/4 (pose round trip max err 7.4e-6); fresh clone +
  `jetson/setup.sh` all PASS in 10 s. No real Claude call made yet (no key file `~/.config/kosha/anthropic.json` on laptop).

## FR3 port coverage
7/18 FR3 commands ported. Could add next without new hardware: grasp, place, move_along (~1–2 h with tests),
openrouter.py, test_anthropic_client.py. Needs a Piper force/current check first: move_until_contact, place_until_contact.
Not looked at: adjust_eef.

## Exact next step
TODO.md section B: user creates the key file (chmod 600), runs `claude_check.py`, then the fake-arm run (B3), then C1–C6
(CAN up, check_rig, rig.json measurements, pose_check.py --watch axis check, e-stop), D1 dry run, E1 at 10 % speed.
