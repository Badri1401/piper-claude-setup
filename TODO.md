# TODO: Claude Opus 5.5 (high effort) on the bimanual Piper X

Tick a box only when its **Done when** check passed; note the evidence (`runs/<time>/` or pasted output).
Nothing before **E1** moves an arm. You run every `sudo` and hardware command.

## A. Software (laptop)
- [x] A1 `.venv/bin/python test_claude.py` → `11/11 test groups passed` (2026-12-03)
- [x] A2 `.venv/bin/python sdk_check.py` → `4/4 SDK checks passed` (2026-12-03)
- [x] A3 Fresh clone + `bash jetson/setup.sh` → 11/11, 4/4, pose_check PASS in 10 s (2026-12-03, laptop x86_64, Python 3.10)
- [ ] A4 Make the repo private (your call): `gh repo edit Badri1401/piper-claude-setup --visibility private --accept-visibility-change-consequences`

## B. Claude API (no arms)
- [ ] B1 Key file in place (mode 600). Done when: `claude_check.py` prints PASS.
- [ ] B2 `claude_check.py --image <any.jpg>`. Done when: one real answer comes back; note the seconds and $.
- [ ] B3 Fake run: `run_claude.py --task "move the left gripper 10 cm forward, then done" --robot fake --cams synthetic`.
  Done when: ends `done`, `runs/<time>/moves.jsonl` shows sensible commands; note seconds per move and $ per move.

## C. Rig measurements (read-only; arms powered, CAN up)
- [ ] C1 CAN: both adapters up as `can_left` / `can_right` (AgileX `jetson/can_scripts/can_muti_activate.sh`, sudo, you run).
  Done when: `ip -br link | grep can` shows both UP.
- [ ] C2 `check_rig.py --can can_left can_right`. Done when: both arms print a pose; you know which `/dev/video*` is
  external, left wrist, right wrist (look at `runs/rig_check/*.jpg`).
- [ ] C3 `cp rig.example.json rig.json`; fill `cams`, each arm's `can`, `base_xyz` (base centre in the world frame:
  origin on the table midway between the bases, +x forward, +y left, +z up), `base_yaw_deg`, `table_z` (table top in that
  frame; if the bases stand on the table, 0), `tcp_m` (flange face to the centre between the fingertips), and `box`es.
- [ ] C4 `pose_check.py --watch`, move each arm by hand / teach pendant. Done when: 10 cm forward raises x by ~0.10,
  10 cm left raises y by ~0.10, and the two arms agree on a point both touch (≤ 1 cm).
- [ ] C5 Axes: with a gripper pointing straight down, `pitch_deg` ≈ 90; the jaws close along the `yaw_deg` heading.
  Done when both hold. If not: change `approach_axis` / `jaw_axis` in rig.json (e.g. `"z"`, `"-z"`, `"x"`, `"y"`) and repeat.
- [ ] C6 E-stop and power-off tested by hand.

## D. Dry run (real cameras and poses, arms do NOT move)
- [ ] D1 `run_claude.py --task "<simple task>" --robot piper --cams live`. Done when: obs.json at move 0 matches C4,
  commands look sane, no unexpected `refused`.

## E. First motion (e-stop in hand, clear table)
- [ ] E1 `rig.json` `"speed_percent": 10`; `run_claude.py --task "move the left gripper 5 cm up, then done" --robot piper --cams live --execute --max-moves 3`.
  Done when: the arm moved only as printed at the Enter prompt and stopped.
- [ ] E2 One-arm pick of a soft object, then a two-arm task, at 20 %.
- [ ] E3 Evaluation protocol before judging: 3–5 tasks, ≥ 10 trials each, success rule, start poses, time limit.

## V. Unverified on the real arm (watch for these in D/E)
- V1 `move_p` is joint-interpolated (MOVE P), not a straight line: between ≤ 5 cm steps the path can bow a little.
- V2 Arrival: a step counts as reached within 5 mm / 3° in 6 s (`arrive_*` in rig.json); slow arms → `not_reached`.
- V3 A "no solution / singularity / joint limit" status counts only 0.5 s after a step is sent (`unreach_grace_s`), in case
  the status from the previous command is stale. If every move after one refusal says `not_reached`, report it.
- V4 Gripper width feedback units (m) and `gripper_open_m` 0.07 vs the real Piper X stroke; `holding_min_m` 4 mm.
- V5 Seconds per Claude turn at high effort with three pictures (sets how long a task takes).
