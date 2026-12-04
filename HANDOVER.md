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
