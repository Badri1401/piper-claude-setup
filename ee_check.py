#!/usr/bin/env python3
"""Move ONE arm's end effector a little and compare command with feedback. Enter before every command.

  .venv/bin/python ee_check.py --can can_left               # gripper jaws only: open 3 cm, then close
  .venv/bin/python ee_check.py --can can_left --up 0.02     # then also flange 2 cm up and back (the ARM moves, 10 % speed)
  .venv/bin/python ee_check.py --fake                       # no hardware
No rig.json, so NO table or collision checks: clear the space around the arm and hold the e-stop. Never disables.
"""
import argparse
import time

import numpy as np

import hw

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--can", help="CAN interface of ONE arm")
ap.add_argument("--fake", action="store_true")
ap.add_argument("--up", type=float, default=0.0, help="also move the flange this far up and back, metres (max 0.03)")
a = ap.parse_args()
if bool(a.can) == a.fake:
    ap.error("give exactly one of --can or --fake")
if not 0.0 <= a.up <= 0.03:
    ap.error("--up must be 0 to 0.03")
arm = hw.FakeArm() if a.fake else hw.PiperX(channel=a.can)


def mm(w):
    return "unknown" if w is None else f"{w * 1000:.1f} mm"


def ask(text):
    if arm.status() != 0:
        raise SystemExit(f"STOP: arm_status {arm.status()} (0 = normal)")
    if input(f"\n{text}\n  Enter = run, q = quit: ").strip().lower().startswith("q"):
        raise SystemExit("quit")


def watch(done, show, timeout=6.0):
    t0 = time.time()
    while True:
        ok = done()
        print(f"\r  {time.time() - t0:4.1f}s {show()} status {arm.status()}   ", end="", flush=True)
        if ok or time.time() - t0 > timeout or arm.status() != 0:
            break
        time.sleep(0.1)
    print("\n  " + ("REACHED" if ok else "NOT REACHED"))
    return ok


results = []
print(f"flange {np.round(arm.pose(), 4).tolist()} | gripper {mm(arm.gripper_width())} | arm_status {arm.status()}")
for width in (0.03, 0.0):
    ask(f"GRIPPER jaws to {mm(width)}")
    arm.set_gripper(width, 1.0)
    results.append(watch(lambda: arm.gripper_width() is not None and abs(arm.gripper_width() - width) < 0.003,
                         lambda: f"width {mm(arm.gripper_width())}"))
if a.up:
    start = arm.pose()
    top = start + np.array([0, 0, a.up, 0, 0, 0])
    for text, goal in ((f"ARM MOVES: flange {a.up * 100:.0f} cm up", top), ("ARM MOVES: flange back to start", start)):
        ask(text)
        arm.enable(10)
        arm.move_pose(goal)
        results.append(watch(lambda: np.abs(arm.pose()[:3] - goal[:3]).max() < 0.005,
                             lambda: f"xyz {np.round(arm.pose()[:3], 4).tolist()}"))
        if not results[-1]:
            break
print(f"\n{sum(results)}/{len(results)} commands reached")
raise SystemExit(0 if all(results) else 1)
