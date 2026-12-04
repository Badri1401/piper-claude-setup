#!/usr/bin/env python3
"""Move each motor (J1..J6) of each arm a little, one at a time, and put the arm straight again (all joints 0 deg,
the home pose) after every one. Then open and close that arm's gripper. THE ARMS MOVE.

  .venv/bin/python joint_test.py                          # both arms (can1 can2), 10 deg per motor
  .venv/bin/python joint_test.py --can can2 --joints 4 5 6 --angle 5
  .venv/bin/python joint_test.py --fake                   # no hardware
Enter before enabling, homing, each motor and each gripper command (--width 0 skips the gripper). 10 % speed. NO table or collision checks: clear the space and hold the
e-stop. Stops on any arm status or motor fault. Ctrl+C sends no further steps. Never disables.
"""
import argparse

import numpy as np

import gripper as gr
import home as hm
import hw

# direction that stays inside the Piper X limits from 0 deg: J2 only goes positive, J3 only negative
SIGN = {1: 1, 2: 1, 3: -1, 4: 1, 5: 1, 6: 1}


def gripper_test(name, arm, width):
    """Open to width mm, then close. Returns True when the jaws got there both times."""
    ok = True
    for action, target in (("open", width), ("close", 0.0)):
        hm.ask(f"{name} gripper: {action} (jaws to {target:.0f} mm), keep fingers clear")
        hm.check(name, arm)
        arm.set_gripper(target / 1000, 1.0)
        w = gr.settled_width(arm)
        good = w is not None and abs(w - target) <= gr.TOL_MM
        ok &= good
        print(f"  {name} gripper {action}: {'no feedback' if w is None else f'{w:.1f} mm'}{'' if good else '  NOT REACHED'}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", nargs="+", default=["can1", "can2"], help="CAN interfaces (default: can1 can2)")
    ap.add_argument("--joints", nargs="+", type=int, choices=range(1, 7), default=list(range(1, 7)))
    ap.add_argument("--angle", type=float, default=10.0, help="degrees to move each motor, 3 to 20 (default 10)")
    ap.add_argument("--width", type=float, default=30.0,
                    help=f"gripper opening in mm, up to {gr.OPEN_MM:.0f} (default 30); 0 skips the gripper")
    ap.add_argument("--fake", action="store_true", help="fake arms, no hardware")
    a = ap.parse_args()
    if not 3 <= a.angle <= 20:         # below 3 the arrival tolerance would hide a motor that never moved
        ap.error("--angle must be 3 to 20")
    if not (a.width == 0 or 5 <= a.width <= gr.OPEN_MM):
        ap.error(f"--width must be 0, or 5 to {gr.OPEN_MM:.0f}")
    arms = {n: hw.FakeArm() for n in ("fake1", "fake2")} if a.fake else {c: hw.PiperX(channel=c) for c in a.can}
    for name, arm in arms.items():
        hm.check(name, arm)            # before enabling: never re-enable a faulted motor
    for name, arm in arms.items():
        hm.ask(f"ENABLE {name} and put it straight: joints {hm.deg(arm.joints())} -> all 0 deg")
        arm.enable(hm.SPEED)
        hm.home(name, arm)
    done, bad_grippers = 0, []
    for name, arm in arms.items():
        for j in a.joints:
            goal = np.zeros(6)
            goal[j - 1] = np.deg2rad(SIGN[j] * a.angle)
            hm.ask(f"{name} motor {j}: move to {SIGN[j] * a.angle:+.0f} deg, then back to straight")
            hm.move_to(name, arm, goal)
            print(f"  {name} motor {j} reached {hm.deg(arm.joints())[j - 1]:+.1f} deg")
            hm.home(name, arm)
            done += 1
        if a.width and not gripper_test(name, arm, a.width):
            bad_grippers.append(name)
    print(f"\n{done}/{len(arms) * len(a.joints)} motor tests done; arms are straight")
    if a.width:
        print(f"gripper: {len(arms) - len(bad_grippers)}/{len(arms)} opened and closed"
              + (f"; check {', '.join(bad_grippers)}" if bad_grippers else ""))
    raise SystemExit(1 if bad_grippers else 0)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("\nCtrl+C: no further steps sent. Motors stay enabled and hold.")
