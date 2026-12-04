#!/usr/bin/env python3
"""Enable the motors of one or more Piper X arms, then move each to home (all six joints 0 deg). THE ARMS MOVE.

  .venv/bin/python home.py --can can1 can2
  .venv/bin/python home.py --fake              # no hardware
Enter before every enable and every arm's motion. Arms move one at a time, at 10 % speed, in steps of <= 10 deg.
NO table or collision checks: clear the space and hold the e-stop. Ctrl+C sends no further steps. Never disables.
"""
import argparse
import time

import numpy as np
from pyAgxArm import ArmModel, PiperFW, create_agx_arm_config

import hw

STEP_DEG, TOL_DEG, SPEED = 10.0, 1.5, 10
# move_j silently clamps to these, so each goal is clamped the same way before comparing it with the feedback
LIMITS = np.array(list(create_agx_arm_config(robot=ArmModel.PIPER_X, firmeware_version=PiperFW.DEFAULT,
                                             interface="virtual", channel="limits")["joint_limits"].values())).T


def deg(q):
    return np.round(np.rad2deg(q), 1).tolist()


def ask(text):
    if input(f"\n{text}\n  Enter = run, q = quit: ").strip().lower().startswith("q"):
        raise SystemExit("quit (motors that were enabled stay enabled and hold)")


def check(name, arm):
    s = arm.status()
    if s != 0:
        raise SystemExit(f"\nSTOP: {name} arm_status {s} (0 = normal), joints {deg(arm.joints())}")
    bad = arm.motor_faults()
    if bad:
        raise SystemExit(f"\nSTOP: {name} motor fault {bad}, joints {deg(arm.joints())}. Find the cause before re-enabling.")


def move_to(name, arm, target, timeout=8.0):
    """Joint move from where the arm is to target (rad), in steps of <= STEP_DEG, checking status and faults."""
    start = arm.joints()
    n = max(1, int(np.ceil(np.rad2deg(np.abs(target - start).max()) / STEP_DEG)))
    for i in range(1, n + 1):
        goal, t0, sent = np.clip(start + (target - start) * (i / n), *LIMITS), time.time(), 0.0
        while True:
            check(name, arm)
            err = np.rad2deg(np.abs(arm.joints() - goal).max())
            print(f"\r  {name} step {i}/{n} ({100 * i // n}%) {time.time() - t0:4.1f}s off by {err:5.1f} deg   ",
                  end="", flush=True)
            if err < TOL_DEG:
                break
            if time.time() - t0 > timeout:
                raise SystemExit(f"\nSTOP: {name} did not reach step {i}: joints {deg(arm.joints())}, goal {deg(goal)}")
            if time.time() - sent > 0.5:       # resend: the first command after enable can arrive before the mode switch
                arm.move_joints(goal)
                sent = time.time()
            time.sleep(0.05)
    print()


def home(name, arm, timeout=8.0):
    move_to(name, arm, np.zeros(6), timeout)
    print(f"  {name} HOME: joints {deg(arm.joints())}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", nargs="+", help="CAN interfaces of the arms")
    ap.add_argument("--fake", action="store_true")
    a = ap.parse_args()
    if bool(a.can) == a.fake:
        ap.error("give exactly one of --can or --fake")
    if a.fake:
        arms = {"fake1": hw.FakeArm(), "fake2": hw.FakeArm()}
        for arm in arms.values():
            arm._joints = np.deg2rad([-1.2, -2.8, 2.9, -90.0, -94.7, -5.1])
    else:
        arms = {c: hw.PiperX(channel=c) for c in a.can}
    for name, arm in arms.items():
        print(f"{name}: joints {deg(arm.joints())} deg | arm_status {arm.status()}")
        check(name, arm)
    for name, arm in arms.items():
        ask(f"ENABLE motors of {name} (hold the e-stop; the arm may twitch)")
        arm.enable(SPEED)
        time.sleep(1.0)
        check(name, arm)
        print(f"  {name} enabled: joints {deg(arm.joints())}")
    for name, arm in arms.items():
        ask(f"MOVE {name} to home: joints {deg(arm.joints())} -> all 0 deg")
        home(name, arm)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("\nCtrl+C: no further steps sent. Motors stay enabled and hold.")
