#!/usr/bin/env python3
"""Put the RIGHT Piper X into AgileX leader mode, check it, or give it back as a normal arm.

  .venv/bin/python leader_follower/leader_mode.py status  --can can_right   # read-only, nothing sent
  .venv/bin/python leader_follower/leader_mode.py set     --can can_right   # 0x470 = 0xFA: leader, zero-force drag
  .venv/bin/python leader_follower/leader_mode.py home    --can can_right   # 0x191 = 1: leader drives itself to 0 deg
  .venv/bin/python leader_follower/leader_mode.py restore --can can_right   # 0x470 = 0xFC: normal CAN-controlled arm

set:     the arm becomes zero-force with gravity compensation: SUPPORT IT before pressing Enter.
home:    firmware moves the leader to all joints 0 deg under power (AgileX: firmware >= V1.7-4; unverified on this
         Piper X), then holds it there. `set` on an arm already in leader mode sends 0x191 = 0: zero-force drag again.
restore: run `home` first so the arm is held at a safe pose; then restore. The Claude controller (run_claude.py) and
         the repo's other scripts need the right arm back in this normal mode.
If the change does not show within a few seconds, power-cycle the arm (AgileX documents that the leader/follower
setting may need a restart) and run `status`. Only the frames named above are sent; disable() is never called.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lf  # noqa: E402


def snapshot(arm, listen_s=1.0, out=sys.stderr):
    """Listen for listen_s with a live line; return a dict of what was seen."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < listen_s:
        q = arm.joints(max_age=0.2)
        out.write(f"\r\033[K  listening {time.monotonic() - t0:3.1f}/{listen_s:.1f} s | leader frames "
                  f"{'yes' if q is not None else 'no '} | ctrl_mode {arm.ctrl_mode()}")
        out.flush()
        time.sleep(0.05)
    out.write("\r\033[K")
    mode = arm.ctrl_mode()
    g = arm.gripper()
    return {"talking": arm.talking(), "ctrl_mode": mode, "mode_name": lf.CTRL_MODE.get(mode, "no 0x2A1 feedback"),
            "arm_status": arm.status(), "leader_joints": arm.joints(max_age=0.2),
            "feedback_joints": arm.feedback_joints(), "leader_hz": arm.leader_hz(), "gripper": g,
            "faults": arm.motor_faults()}


def show(arm, s):
    if not s["talking"]:
        print(f"{arm.channel}: SILENT: no frames from the arm at all (off, rebooting, or not sending in this mode)")
        return
    print(f"{arm.channel}: ctrl_mode {s['ctrl_mode']} ({s['mode_name']}), arm_status {s['arm_status']} "
          f"({lf.ARM_STATUS.get(s['arm_status'], '?')})")
    if s["leader_joints"] is not None:
        print(f"  leader frames 0x155-0x157 at {s['leader_hz']:.0f} Hz: {lf.deg(s['leader_joints'])} deg")
    else:
        print("  no leader frames (0x155-0x157): NOT in leader mode")
    fb = s["feedback_joints"]
    print(f"  measured joints 0x2A5-0x2A7: {lf.deg(fb) if fb is not None else 'none'}")
    g = s["gripper"]
    print(f"  gripper: {f'{g[0] * 1000:.1f} mm from {g[1]}' if g else 'no frames'}")
    print(f"  motor faults: {s['faults'] or 'none'}")


def is_leader(s):
    return s["ctrl_mode"] == 6 or s["leader_joints"] is not None


def ask(text):
    if input(f"\n{text}\n  Enter = send, q = quit: ").strip().lower().startswith("q"):
        raise SystemExit("quit: nothing sent")


def wait_for(arm, want_leader, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        s = snapshot(arm, 0.5)
        if s["talking"] and is_leader(s) == want_leader:
            return s
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["status", "set", "home", "restore"])
    ap.add_argument("--can", default="can_right", help="CAN interface of the RIGHT arm (default can_right)")
    ap.add_argument("--interface", default="socketcan", help=argparse.SUPPRESS)   # tests: virtual
    ap.add_argument("--yes", action="store_true", help=argparse.SUPPRESS)          # tests: no prompt
    a = ap.parse_args(argv)
    arm = lf.Leader(a.can, a.interface)
    try:
        s = snapshot(arm, 1.0)
        show(arm, s)
        if a.action == "status":
            return 0
        if a.action == "set":
            if not a.yes:
                ask(f"SET {a.can} TO LEADER MODE: it goes zero-force (gravity-compensated). Hold the arm.")
            already = is_leader(s)
            for _ in range(3):
                if already:
                    arm.r.restore_leader_drag_mode()   # 0x191 = 0: back to zero-force drag after `home`
                else:
                    arm.r.set_leader_mode()            # 0x470 = 0xFA
                time.sleep(0.05)
            s = wait_for(arm, True)
            show(arm, s)
            if not s["talking"]:
                print("the arm went SILENT after the command (seen on this Piper X): power-cycle it, then `status`.")
                return 1
            if not is_leader(s):
                print("NOT in leader mode yet: power-cycle the right arm (keep CAN up), then run `status`.")
                return 1
            print("OK: leader mode. Move it by hand; run teleop.py.")
            return 0
        if a.action == "home":
            if not is_leader(s):
                print("not in leader mode: nothing sent (use home.py in the repo root for a normal arm)")
                return 1
            if not a.yes:
                ask(f"HOME {a.can}: the LEADER ARM MOVES under power to all joints 0 deg. Clear its space.")
            arm.r.move_leader_to_home()                # 0x191 = 1
            t0 = time.monotonic()
            while time.monotonic() - t0 < 20:
                q = arm.feedback_joints()
                q = q if q is not None else arm.joints(max_age=0.2)
                err = np.rad2deg(np.abs(q).max()) if q is not None else float("nan")
                sys.stderr.write(f"\r\033[K  homing {time.monotonic() - t0:4.1f}/20 s | farthest joint {err:5.1f} deg")
                sys.stderr.flush()
                if q is not None and err < 2.0:
                    print(f"\nOK: leader at home {lf.deg(q)}; it holds there until `set` or `restore`.")
                    return 0
                time.sleep(0.1)
            print("\nnot at home after 20 s: firmware may not support 0x191; check the arm, then `set` to free it.")
            return 1
        if a.action == "restore":
            if not a.yes:
                ask(f"RESTORE {a.can} to a normal arm (0xFC). If it was not homed with `home`, HOLD IT: it may stop "
                    f"gravity compensation.")
            for _ in range(3):
                arm.r.set_follower_mode()              # 0x470 = 0xFC
                time.sleep(0.05)
            s = wait_for(arm, False)
            show(arm, s)
            if not s["talking"]:
                print("the arm is SILENT, so the restore cannot be confirmed: power-cycle it, then run `status`.")
                return 1
            if is_leader(s):
                print("STILL in leader mode: power-cycle the right arm, then run `status`.")
                return 1
            print("OK: normal arm again (enable it with home.py before commanding it).")
            return 0
    finally:
        arm.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("\nCtrl+C")
