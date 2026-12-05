# claude_piper: Claude Opus 5.5 drives a bimanual Piper X

**Calibration (shared with the other repo):** `piper_rig/` - one calibration file for the rig, whatever software drives it. Run it with `piper_rig/CALIBRATION_RUNBOOK.md`. The folder is identical in dream-sample and piper-claude-setup.

Claude (`claude-opus-5-5`, effort `high`, the defaults) controls two AgileX Piper X arms, one command per turn.
Each turn it sees three pictures (external camera, left wrist, right wrist) plus `obs.json`
(both pinch points, yaw, pitch, gripper opening, whether something is held, distance between grippers), and answers with
exactly one command:

| command | what it does |
|---|---|
| `goto(arm, x, y, z, yaw_deg?, pitch_deg?)` | straight line to a world pinch point |
| `move_by(arm, dx, dy, dz)` | relative move, at most 10 cm |
| `rotate_by(arm, dyaw_deg, dpitch_deg)` | turn about the pinch point, at most 30° per axis |
| `open_gripper(arm, width_cm?)` / `close_gripper(arm)` | close reports `grasp_failed` when the jaws close on nothing |
| `look_at(arm, x, y, z)` | wrist camera 25 cm above the point, looking straight down (FR3) |
| `grasp(arm, x, y, z, yaw_deg?, pitch_deg=90)` | open, pre-grasp 10 cm back along the approach, approach, close, check, lift 10 cm; top-down retried once with yaw+180 (FR3) |
| `place(arm, x, y, z, yaw_deg?, pitch_deg?)` | 10 cm above (transit height if holding), lower, open, rise 10 cm (FR3) |
| `home(arm)` | back to the pose at the start of the attempt |
| `done()` | task finished |

No depth camera and no camera calibration: Claude estimates positions from the pictures, using the grippers (whose
positions `obs.json` gives exactly) as rulers. Ported from the FR3 agent loop (caps, hedged retries, $ cap, logs).

## Safety (all checked BEFORE anything moves; a refused command moves nothing)
- Every motion is cut into steps of ≤ 5 cm and ≤ 10°; every step is checked: per-arm box, pinch ≥ 0.5 cm and wrist
  ≥ 5 cm above the table, wrist within reach, never pointing upward, the two grippers ≥ 15 cm apart. Only one arm moves at a time.
- Without `--execute` the real arms never move (dry run: simulated arms that start from the real poses).
- grasp/place/look_at plan every leg first; every waypoint of every leg is checked before anything moves (and before
  the gripper opens). While holding, moves of more than 10 cm sideways rise to `transit_z_above_table_m` (0.15 m, capped
  at the box top) first. A target within 5 mm / 3° of the current pose returns ok and sends nothing.
- With `--execute`: you press Enter before every motion (`s` = skip, `q` = stop); one question per command, also for grasp/place. Collision or e-stop status ends the attempt.
- Never calls `disable()` (drops the arm). Ctrl+C stops after the current ≤ 5 cm step; the arms hold.
- **Not checked:** arm links other than the gripper (elbows) against each other or the scene. Keep the boxes apart.

## Install (laptop or Jetson with JetPack 6; Python ≥ 3.10)
```bash
git clone https://github.com/Badri1401/piper-claude-setup.git claude_piper
cd claude_piper && bash jetson/setup.sh   # venv + deps + offline tests + virtual-CAN SDK check
```
API key: `~/.config/kosha/anthropic.json` = `{"api_key": "sk-ant-..."}`, then `chmod 600` it (or set `KB_ANTHROPIC_JSON`).

## Run (in this order; details and pass checks in TODO.md)
```bash
.venv/bin/python test_claude.py                          # offline, no key, ~2 s
.venv/bin/python claude_check.py                         # free ping: key + model reachable
.venv/bin/python run_claude.py --task "move the left gripper 10 cm forward, then done" --robot fake --cams synthetic
.venv/bin/python check_rig.py --can can_left can_right   # read-only: camera snapshots, arm poses
.venv/bin/python pose_check.py --watch                   # read-only: poses as Claude sees them (needs rig.json)
.venv/bin/python run_claude.py --task "..." --robot piper --cams live              # DRY RUN, arms do not move
.venv/bin/python run_claude.py --task "..." --robot piper --cams live --execute    # moves; Enter before each motion
```
Logs: `runs/<time>/` (`moves.jsonl`, `calls.jsonl`, `attempts.jsonl`, the pictures sent to Claude). Caps: `--max-moves 30`,
`--max-api-usd 3`.

## Files
`run_claude.py` loop and CLI · `bimanual.py` commands, briefing, execution · `rig.py` world frame, gripper geometry,
safety limits · `rig.json` → generated from the calibration (`piper_rig/rig_calib.py claude -o rig.json`; `rig.example.json` is only the shape) · `hw.py` cameras and Piper X (pyAgxArm) · `anthropic_client.py`
Claude API + cost · `hedge.py` resend slow calls · `test_claude.py`, `sdk_check.py`, `claude_check.py`, `check_rig.py`, `pose_check.py` checks. Hardware helpers (they MOVE hardware, no collision checks): `gripper.py open|close`, `ee_check.py` (jaws, optional 2 cm lift), `home.py` (enable + all joints to 0°), `joint_test.py` (each motor, then gripper).
