# leader_follower: right Piper X leads, left Piper X follows

You move the **right** arm by hand; the **left** arm copies its six joints and its gripper.
Everything for this lives in this folder. It opens **no camera** (the cameras stay free for whatever is using them,
e.g. `record_h264.py`), never calls `disable()`, and changes nothing in the rest of the repo.

| File | What it does | Moves an arm? |
|---|---|---|
| `identify.py` | Which CAN interface is the right arm (you turn a joint by hand or switch its power off) | no, sends nothing |
| `leader_mode.py status` | Is the right arm in leader mode? Frame rates, joints, gripper, motor faults | no, sends nothing |
| `leader_mode.py set` | Right arm → AgileX leader mode (CAN 0x470 = 0xFA): zero-force drag, gravity-compensated | goes limp-ish: hold it |
| `leader_mode.py home` | Firmware drives the leader to all joints 0° and holds it (0x191 = 1) | **right arm moves** |
| `leader_mode.py restore` | Right arm back to a normal arm (0x470 = 0xFC), needed again for `run_claude.py` | may stop holding: home it first |
| `teleop.py` | The relay: leader frames → left arm MOVE J + gripper, with checks | **left arm moves** |
| `lf.py` | Shared code: leader/follower classes, joint limits, mirror, rate limit | - |
| `test_lf.py` | 10 tests on virtual CAN and simulated arms | no |

## How it works
In leader mode the right arm itself transmits its joint angles as frames 0x155-0x157 and its gripper as 0x159
(AgileX's leader/follower protocol, `pyAgxArm` `set_leader_mode()`); its status frame reports ctrl_mode 6.
The arms are on two separate CAN adapters, so `teleop.py` reads those frames on the right arm's bus and sends the left
arm `move_j` and `move_gripper_m` on the left arm's bus, at 100 Hz.

Safety in `teleop.py`:
- Startup: the left arm starts from where it **is**. SYNC creeps toward the leader at ≤ 10°/s per joint (hold the
  leader still); TRACK starts only within 2°, then the target moves at ≤ 90°/s per joint. The left arm itself runs at
  `--speed` 30 %.
- Every target is clamped to the Piper X joint limits (J1 ±150, J2 0..180, J3 -170..0, J4 ±89, J5 ±89, J6 ±170 deg).
- The gripper follows only after SYNC, capped at 70 mm.
- **Holds** (sends nothing; the left arm holds its last target) when leader frames are > 0.1 s old.
- **Stops** sending, motors stay enabled and holding, when any of these happens:
  - leader frames lost for 1 s;
  - the leader jumps > 15° in one 10 ms tick (a glitch);
  - left `arm_status` ≠ 0;
  - any left motor driver fault (checked separately, see TODO F3);
  - the left arm is > 30° behind its target for 1.5 s (blocked).
  - Ctrl+C.
- Copy, not mirror, by default: both arms move in parallel. `--mirror` (J1, J4, J6 negated) makes the arms reach
  **toward each other**; use it only after checking clearance.
- Every run is logged to `leader_follower/runs/<time>/teleop.csv` (leader, target, measured joints and gripper,
  100 rows/s; gitignored).

**No table or collision checks.** Clear both arms' space and keep the e-stop in hand.

## Steps (you run them; paste the output if anything differs)
Terminal in `~/piper-claude-setup`. Both arms powered, both USB-CAN adapters plugged in.

1. **CAN driver and links** (after every reboot):
   ```
   lsmod | grep -q gs_usb || sudo insmod ~/piper_workspace/gs_usb_driver/gs_usb.ko
   for c in can1 can2; do sudo ip link set $c down; sudo ip link set $c type can bitrate 1000000 && sudo ip link set $c up; done
   ip -br link | grep can
   ```
   Expect: `can1` and `can2` `UP` (names may differ: use the ones listed). If an interface is missing, re-plug its
   adapter and repeat.
2. **Which one is the right arm** (sends nothing):
   ```
   .venv/bin/python leader_follower/identify.py --can can1 can2 --seconds 30
   ```
   While it runs, either turn the right arm's base or wrist by hand by ≥ 10° (only if its motors are not enabled),
   or switch the right arm's power off for 3 s and back on. Expect: `RIGHT arm (leader) = canX, LEFT arm (follower) = canY`.
   If it says `not decided`, do it again with exactly one arm.
3. **Name them** (optional, makes the defaults work; replace canX/canY with step 2's answer):
   ```
   sudo ip link set canX down && sudo ip link set canX name can_right && sudo ip link set can_right up
   sudo ip link set canY down && sudo ip link set canY name can_left && sudo ip link set can_left up
   ```
   If you skip this, add `--can canX` / `--leader canX --follower canY` to the commands below.
4. **Leader mode on the right arm.** Hold the right arm, then:
   ```
   .venv/bin/python leader_follower/leader_mode.py set --can can_right
   ```
   Expect: `OK: leader mode` and `leader frames 0x155-0x157 at ~200 Hz`. The arm should float and move freely by
   hand. If it prints `NOT in leader mode yet`: power-cycle the right arm, wait 10 s, run
   `leader_mode.py status --can can_right`.
5. **Dry check of the loop without hardware** (optional): `.venv/bin/python leader_follower/teleop.py --fake --yes --max-s 5`
6. **Teleop.** E-stop in hand, left arm's space clear:
   ```
   .venv/bin/python leader_follower/teleop.py --leader can_right --follower can_left
   ```
   It prints both arms' joints and how long SYNC will take, then asks Enter twice (enable left arm; start).
   Hold the leader still until `SYNCED` prints, then move it slowly. Ctrl+C stops sending.
   Live line: state, rate (≈ 100 Hz), leader-to-target gap, left arm error, gripper width, frames sent.
   Once it behaves, faster following: `--speed 60` (left arm) and/or `--track-vel 150`.
7. **Give the right arm back** (before `run_claude.py`, `home.py`, calibration):
   ```
   .venv/bin/python leader_follower/leader_mode.py home    --can can_right   # right arm moves to 0 deg and holds
   .venv/bin/python leader_follower/leader_mode.py restore --can can_right
   ```
   Expect: `OK: normal arm again`. If `STILL in leader mode`: power-cycle the right arm, then `status`.

## Tests
```
.venv/bin/python leader_follower/test_lf.py      # 10/10 test groups passed (~20 s, no hardware)
```
They cover:
- the math (copy, mirror, joint limits, rate limit);
- leader frame reading (no partial pose, stale frames, gripper source);
- what the follower puts on the bus (clamped MOVE J, gripper, never 0x471 enable/disable);
- SYNC speed, then TRACK;
- every stop condition, and a short leader dropout that holds and resumes;
- an end-to-end relay between two simulated arms on virtual CAN (nothing sent to the leader bus);
- `leader_mode.py` status/set/restore (status sends nothing; set sends only 0xFA; restore only 0xFC);
- no `disable()` and no camera code in this folder.

## Not verified on the real arms yet (check these on the first run)
- That this Piper X firmware enters leader mode from `set` without a power cycle, and returns from `restore`.
  AgileX notes the leader/follower setting can need a restart.
- That the leader frames arrive at ~200 Hz in leader mode, and whether the right arm still sends 0x2A5-0x2A7 and its
  motor-driver frames there (`leader_mode.py status` shows all of it).
- Whether the right arm's gripper is free to move by hand in leader mode, and whether its width comes as 0x159 or
  only 0x2A8. `teleop.py` shows the source next to the width; `--no-gripper` turns gripper following off.
- `leader_mode.py home` (0x191; AgileX: firmware ≥ V1.7-4).
- Lag at `--speed 30`: the left arm may trail a fast leader; raise `--speed` after the first slow run.
- Which way the arms face: with the default copy both move the same way in their own base frames. Mirror signs
  assume both bases face the same direction.
