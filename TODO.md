# TODO: Claude Opus 5.5 (high effort) on the bimanual Piper X

Tick a box only when its **Done when** check passed; note the evidence (`runs/<time>/` or pasted output).
Nothing before **E1** moves an arm, except `piper_rig/capture.py ... --move` in C3 (10 %, 1-10 mm steps, e-stop in hand).
You run every `sudo` and hardware command.

## A. Software (laptop)
- [x] A1 `.venv/bin/python test_claude.py` → `11/11 test groups passed` (2026-12-03)
- [x] A2 `.venv/bin/python sdk_check.py` → `4/4 SDK checks passed` (2026-12-03)
- [x] A3 Fresh clone + `bash jetson/setup.sh` → 11/11, 4/4, pose_check PASS in 10 s (2026-12-03, laptop x86_64, Python 3.10)
- [x] A5 Jetson Orin NX (R36.5, Python 3.10.12): `bash jetson/setup.sh` → 11/11, 4/4, pose_check --fake PASS (2026-12-03, `runs/jetson_check/setup.log`)
- [ ] A4 Make the repo private (your call): `gh repo edit Badri1401/piper-claude-setup --visibility private --accept-visibility-change-consequences`

## B. Claude API (no arms)
- [ ] B1 (not needed while the plan login works: `claude_cli_client.py`, `--provider plan`, real tasks 2026-12-05) Key file in place (mode 600). Done when: `claude_check.py` prints PASS.
- [ ] B2 `claude_check.py --image <any.jpg>`. Done when: one real answer comes back; note the seconds and $.
- [ ] B3 Fake run: `run_claude.py --task "move the left gripper 10 cm forward, then done" --robot fake --cams synthetic`.
  Done when: ends `done`, `runs/<time>/moves.jsonl` shows sensible commands; note seconds per move and $ per move.

## C. Rig measurements (read-only; arms powered, CAN up)
- [x] C1 (2026-12-05: can_left 1-2.4.3, can_right 1-2.4.2 UP; right replugged 20:25, no motor faults) CAN: both adapters up as `can_left` / `can_right` (AgileX `jetson/can_scripts/can_muti_activate.sh`, sudo, you run).
  Done when: `ip -br link | grep can` shows both UP.
- [ ] C2 `check_rig.py --can can_left can_right`. Done when: both arms print a pose; you know which `/dev/video*` is
  external, left wrist, right wrist (look at `runs/rig_check/*.jpg`).
- [x] C3 (2026-12-05 s2+s3: `rig_calib.py check` 0 FAIL / 37 PASS; left hand-eye re-solved s3, accepted) **Rig calibration with the ChArUco board** (replaces typing rig.json by hand): `piper_rig/CALIBRATION_RUNBOOK.md`
  steps 0-10 (board ruler check, cam_probe, arm_probe, intrinsics x3, hand-eye both arms, world, pivot both arms).
  Done when: every `solve.py` prints no FAIL; outputs pasted for review. Fills cams, can, base_xyz/yaw, table, tcp_m,
  approach/jaw axes, boxes (PROPOSED: check them) in `~/piper_rig_data/calibration.json`.
- [x] C4 (2026-12-05: tcp 0.1425, speed 10 %, right box x 0.10-0.55) `rig.json` generated, never typed: `.venv/bin/python piper_rig/rig_calib.py claude -o rig.json` (runbook step 11.1).
- [ ] C5 (WAIVED by the operator 2026-12-05, recorded with `gate --passed waived`) Axes gate: `pose_check.py --watch`; 10 cm forward raises x by ~0.10, 10 cm left raises y by ~0.10, gripper
  straight down shows `pitch_deg` ≈ 90. Then `piper_rig/rig_calib.py gate --gate axes --passed yes --evidence "..."`.
- [ ] C6 (WAIVED by the operator 2026-12-05: "i can just turn off power") E-stop and power-off tested by hand; `piper_rig/rig_calib.py gate --gate estop --passed yes --evidence "..."`.
  Done when: `piper_rig/rig_calib.py check` says 0 FAIL.

## D. Dry run (real cameras and poses, arms do NOT move)
- [ ] D1 `run_claude.py --task "<simple task>" --robot piper --cams live`. Done when: obs.json at move 0 matches C4,
  commands look sane, no unexpected `refused`.

## E. First motion (e-stop in hand, clear table)
- [ ] E1 (real Claude tasks ran at 10 % in auto mode 2026-12-05: runs/*_win1, runs/*_web1; this exact check not run) `rig.json` `"speed_percent": 10`; `run_claude.py --task "move the left gripper 5 cm up, then done" --robot piper --cams live --execute --max-moves 3`.
  Done when: the arm moved only as printed at the Enter prompt and stopped.
- [ ] E2 One-arm pick of a soft object, then a two-arm task, at 20 %.
- [ ] E3 Evaluation protocol before judging: 3–5 tasks, ≥ 10 trials each, success rule, start poses, time limit.

## V. Unverified on the real arm (watch for these in D/E)
- V1 `move_p` is joint-interpolated (MOVE P), not a straight line: between ≤ 5 cm steps the path can bow a little.
- V2 Arrival: a step counts as reached within 5 mm / 3° in 6 s (`arrive_*` in rig.json); slow arms → `not_reached`.
- V3 A "no solution / singularity / joint limit" status counts only 0.5 s after a step is sent (`unreach_grace_s`), in case
  the status from the previous command is stale. If every move after one refusal says `not_reached`, report it.
- V4 Gripper width feedback units (m) and `gripper_open_m` 0.07 vs the real Piper X stroke; `holding_min_m` 4 mm.
- V6 Cameras: the calibration uses the full 1920x1200 left eye of each ORB; `hw.LiveCams` still asks for 640x480 and
  does not crop the side-by-side frame (`piper_rig/rig_calib.crop_eye` exists, not wired in). Check what Claude sees in D1.
  When wiring it: ask `stream.request` (SC233HGS: 3840x1080 gives 3840x1200), as `calib_core.Cam` and dream-sample `hw.py` do.
- V5 Seconds per Claude turn at high effort with three pictures (sets how long a task takes).

## Open findings (2026-12-03, Jetson, one arm on `can1`); resolve before D and E
- [x] F1 `hw.PiperX.pose()` can return a partial pose: unreceived fields read 0.0. Reproduced on virtual CAN (only 0x2a2
  sent → z, roll, pitch, yaw = 0) and seen on the real arm. Done when: pose() waits for 0x2a2, 0x2a3 and 0x2a4, with a test. Fixed 2026-12-04: `t_partial_pose`, 12/12 on virtual CAN; re-read on both real arms, see below.
- [ ] F2 The arm's wrist orientation changed during repeated read-only opens and held still in two idle listens. Cause
  unknown. `can1` TX count rose by 5 in each of two such loops (open + `disconnect()`); those frames were not identified.
  One `0x476` response (byte0 0x71) was seen. Afterwards: all joints 0.0°, control mode 1 (CAN), all six drivers enabled.
- [ ] F3 `can1` motor 2 (J2) driver fault: overcurrent + driver_error + stall, not enabled; `arm_status` still reads 0.
  J2 reads 2.8°, outside the SDK's 0..180°. Cause unknown. Done when: cause found, flags clear, all joints in limits.
  Update: flags cleared after a power cycle; `home.py` then reached home on `can1` and, earlier, `can2` (all joints 0.0°,
  6/6 enabled, no flags). The cause of the stall is still unknown, so F3 stays open.
- [ ] F4 Left hand-eye ACCEPTED at ~1° / 18.8 mm board spread (LOO 7.3 mm; proposed limit 5 mm), operator decision
  2026-12-05 (`calibration.json` → `cameras.left_wrist.extrinsics.accepted`). Each view fits the board at 0.4-0.7 px,
  but a joint fit (camera mount + board + lens free, arm poses fixed) still leaves 8.4 px: the arm's reported pose and
  the camera disagree by ~1° between poses, not the lens. Operator: slight play in the arm and in the wrist-camera mount.
  Effect: base position / table height from this arm good to ~1-2 cm; the touch test (pivot) is the independent check.
  Done when: mount stiffened (or arm joint zeros checked) and a recapture passes 5 mm, or the operator closes it.
  Right hand-eye also ACCEPTED: 12.0 mm (0.69 deg), 10 of 13 captures (#0-#2: camera shifted on its mount after the
  USB cable swap). Numbers: `CALIBRATION_BASELINE.md`.
- [ ] F5 Left base tilt 2.85 deg ACCEPTED by the operator 2026-12-05 (limit 2; right 0.51). rig.py models yaw only, so
  0.5 m out the left gripper height can be off by up to ~2.5 cm, more than the 0.5 cm table margin. Not checked with a
  level. Done when: the left touch test shows the real table height at several spots, or the base is shimmed level and
  the left captures redone, or rig.py models the full base rotation.

## Verification run 2026-12-04 (Jetson, both arms, nothing moved)
- Offline: `test_claude.py` 12/12, `sdk_check.py` 4/4; fake runs of pose_check, ee_check, home, joint_test, gripper pass.
- F1 on real arms: 10 opens each on `can1`, `can2`: first pose identical every time, no zero-filled reading.
- F2: those opens plus `check_rig.py` added 0 TX frames and changed no joint (no `disconnect()` calls). Still open.
- C1: `can1`, `can2` UP, not yet renamed `can_left` / `can_right`. Driver after each reboot:
  `sudo insmod ~/piper_workspace/gs_usb_driver/gs_usb.ko`.
- C2: both arms report a pose; only one dual camera found (`/dev/video0`, 3200x1200 side by side). Not met.
- B: no key file. C3: no `rig.json`. D, E: not run.

## Before calibration (C3) can start, checked 2026-12-04
- [x] G0 runbook step 0: `selftest_calib.py` 11/11; `rig_calib.py selftest` 8/8 (1 SKIP, dream_sample/retarget.py).
- [x] G1 OpenCV with windows in `.venv`: opencv-python 5.1.0.95 (QT5), requirements.txt switched off -headless; test window opened on :1, 12/12, 11/11, 8/8 (2026-12-04).
- [x] G2 C1: `can_left` / `can_right` up.
- [x] G3 three cameras on USB (2026-12-04 18:50: two SC233HGS, one ar0234_mic listed; not yet probed).
- [x] G4 (5 squares = 700 mm, 0.1 mm paper, operator 2026-12-05) runbook step 2: board measured with a ruler and its thickness.
- [x] G8 (done 2026-12-05 s2: both wrist lenses 0.55 px) Wrist intrinsics (2026-12-04, NOT done): left 8 captures, all centre -> solve refused (needs >= 12 + edges);
  right wrist camera replaced (ar0234), 0 captures. Start: HANDOVER.md "START HERE 2026-12-05".
- [x] G7 (A0 5x7/140 printed, taped, used for s2/s3) Print `piper_rig/boards/charuco_5x7_140mm_A0.pdf` (A0, 100 %, matte, rigid); `board_print.py charuco_5x7_140mm --use`;
  measure; tape it (long side across, far edge where `board_scale.py` reads >= 0.245 px/mm); `board_check.py --cam
  external` must show >= 20/24 corners. Numbers: piper_rig/CAMERAS.md "Board decision numbers".
- [x] G6 (superseded by G7 A0 board) Table board for steps 6-10 (2026-12-04): external camera reads 0 corners of the 9x12/30 mm board on the table
  (markers ~11 px). Print `piper_rig/boards/charuco_5x7_110mm_A1.pdf` (or `charuco_6x8_90mm_A1.pdf`) on A1 at 100 %,
  matte, on foam board; `board_print.py <preset> --use`; measure (`--squares-mm`); session `s2`.
  Done when: `board_check.py --cam external` with the board on the table shows all corners (24 or 35) AND
  `board_check.py --cam left_wrist` / `right_wrist` show >= 12 at hand-eye height (not known yet).
- [x] G5 Cameras at 3840x1200 (2026-12-04 20:10): SC233HGS units have the 1080/1200 UVC modes swapped (ask 3840x1080
  -> real 3840x1200; template match: 1080 = 1200 minus 60 rows top and bottom). `cam_probe --assign` stores
  `stream.request`; `calib_core.Cam` opens all three at 1920x1200 per eye. `record_h264.py`: H.264 30.0 fps x3, real
  3840x1200, every frame decodes (`runs/rec/20261204_200551`). Details: `piper_rig/CAMERAS.md`.
  Unconfirmed: board.json says 270.0 mm / 5.0 mm, the runbook's example numbers: measured or copied?

## Audit vs official guides (2026-12-05; AgileX pyAgxArm/piper_sdk/agx_arm_urdf docs, Anthropic docs/AUP, OpenCV)
- [x] tcp_m 0.1425 (official Piper X URDF + TCP example; was 0.136 from the plain-Piper URDF). Jaws along flange x:
  Piper X URDF agrees with the wrist camera. End pose = flange (link6), no TCP offset in the controller.
- [x] Plan client $: `total_cost_usd` is cumulative per session; was summed per call (cap hit at "$11", real $1.26).
- [ ] F6 Crash (collision) protection rating reads 0 on all 12 joints = no collision detection (pyAgxArm: 0 = off;
  higher = more sensitive, piper_sdk wording ambiguous). Auto mode runs without it. Decide a level (set_crash_protection_rating),
  test it gently, log it.
- [ ] F7 Usage Policy (anthropic.com/legal/aup, High-risk Physical Actions): a qualified person watches and can stop at any
  time; equipment holds a safe state on intervention or lost connection; limits enforced outside model output (rig.py: yes).
  RUN-click mode = reviewed commands; auto mode needs the watcher + STOP. Check: arms hold when the claude process dies.
- [ ] F8 Software stop/disable: `disable()`/`reset()` drop raised joints; `electronic_emergency_stop()` sinks slowly
  (piper_api.md). Our STOP never calls them (arm holds); power-off = arm falls: support it first.
- [ ] F9 Plan login for automation: consumer terms allow OAuth for "ordinary, individual use" of Claude Code; products
  should use an API key. Personal use on own machine is not a listed ban (inference). Long runs: API key is the safe route.
- [ ] Gripper stroke set to 0.1 m on both arms (max_range_config); we cap at 0.07 (TODO V4: can raise to 0.10).
- [ ] pyAgxArm firmware profile: we use PiperFW.DEFAULT; official says V189 for S-V1.8-9+ (adds IK feedback). Low risk.
- [ ] Compare get_flange_pose() with fk(joints) on the real arms once (confirms the frame used for hand-eye).
- [ ] External camera: only f from one view (valid per Zhang n=1, unvalidated); redo with >= 10 tilted views if pixel->3-D needed.
- Read on both arms (2026-12-05): joint-limit clamping in SDK OFF; flange limits 1.0 m/s, 0.25 rad/s, 1.5 m/s2, 0.3 rad/s2.

## 2026-12-05 evening (calibration s3, depth, FR3 port, web control)
- [x] Opus via plan login (`claude -p`, no API key): `claude_cli_client.py`, batch 1-4 commands per turn, per-call $ delta.
- [x] `web_control.py` (127.0.0.1:8780: stats, camera views, task box, STOP, auto + batch 4); `prompt_window.py` (Tk).
- [x] FR3 grasp / place / look_at / transit height ported (merge 1529001); test_claude 18/18.
- [x] Stereo depth: `depth_stereo.py` (VPI CUDA or SGBM, FR3 robust patch), `piper_rig/stereo_calib.py`; left wrist
  53.4 mm (depth vs board median 0.85 %, p95 2.96 %), right wrist 56.0 mm, written to calibration.json.
- [x] Left hand-eye re-solved from s3 (camera turned 36 deg / ~3 cm on the flimsy mount): 23 mm / 0.7 deg, LOO 8.9 mm, accepted.
- [x] DreamZero told (message to session piper-claude-setup-b2, not yet read): new calibration, flags, speed 10 % first.
- [ ] Tighten the left wrist camera mount (operator); after any knock re-check: `capture.py handeye --arm left` + `solve.py handeye`.
- [x] Depth in the runtime: `deproject(arm, u, v)` (FR3) on the wrist stereo, snapshot with the pictures, pixel rulers;
  offline test t_deproject. NOT yet tried on the live cameras: first check = deproject the bare table, z must be ~0.
- [ ] FR3 mark_points / adjust_eef (named 3-D points) on top of deproject.
- [ ] External camera stereo FAILS (one fixed view, rows off 42 px): skip (wrist depth + look_at) or moving-board captures.
- [ ] Restart `web_control.py` and retry "put the coke bottle into the tape hole" (last: 30 cmds, 4 grasp_failed, no success).
- [ ] `jetson/can_scripts/can_config.sh` port map: 1-2.4.3 = can_left, 1-2.4.2 = can_right.
- [ ] dream-sample: piper_rig mirror identical (`diff -r` clean) but NOT committed there (that repo has other uncommitted work).
- [ ] CALIBRATION_BASELINE.md: add the s3 numbers (left hand-eye, stereo blocks).
