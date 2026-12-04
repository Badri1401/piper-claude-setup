#!/usr/bin/env python3
"""Open or close Piper X grippers. Only the jaws move; the arm motors are not enabled or commanded.

  .venv/bin/python gripper.py open                     # both arms, 70 mm
  .venv/bin/python gripper.py close                    # both arms
  .venv/bin/python gripper.py open --can can1 --width 30
  .venv/bin/python gripper.py close --fake             # no hardware
Runs at once, with no Enter prompt: keep fingers clear.
"""
import argparse
import time

import hw

OPEN_MM, TOL_MM = 70.0, 3.0


def settled_width(arm, timeout=4.0):
    """Width in mm once it has stopped changing (< 0.3 mm over 0.3 s), or the last reading after timeout."""
    t0, last = time.time(), None
    while True:
        time.sleep(0.3)
        w = arm.gripper_width()
        if w is None:
            return None
        w *= 1000
        if (last is not None and abs(w - last) < 0.3) or time.time() - t0 > timeout:
            return w
        last = w


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["open", "close"])
    ap.add_argument("--can", nargs="+", default=["can1", "can2"], help="CAN interfaces (default: can1 can2)")
    ap.add_argument("--width", type=float, help=f"open only: opening in mm, 0 to {OPEN_MM:.0f} (default {OPEN_MM:.0f})")
    ap.add_argument("--force", type=float, default=1.0, help="grip force in N, above 0 up to 2 (default 1)")
    ap.add_argument("--fake", action="store_true", help="fake arms, no hardware")
    a = ap.parse_args()
    if a.action == "close" and a.width is not None:
        ap.error("--width is only for open")
    if a.width is not None and not 0 <= a.width <= OPEN_MM:
        ap.error(f"--width must be 0 to {OPEN_MM:.0f}")
    if not 0 < a.force <= 2:
        ap.error("--force must be above 0 and at most 2")
    target = 0.0 if a.action == "close" else OPEN_MM if a.width is None else a.width
    names = ["fake1", "fake2"] if a.fake else a.can
    arms = {n: hw.FakeArm() if a.fake else hw.PiperX(channel=n) for n in names}   # open all before moving any
    failed = 0
    for name, arm in arms.items():
        arm.set_gripper(target / 1000, a.force)
        w = settled_width(arm)
        if w is None:
            msg, ok = "no gripper feedback", False
        elif abs(w - target) <= TOL_MM:
            msg, ok = f"{w:.1f} mm", True
        elif a.action == "close":
            msg, ok = f"stopped at {w:.1f} mm (holding something, or blocked)", True
        else:
            msg, ok = f"{w:.1f} mm, did NOT reach {target:.0f} mm", False
        failed += not ok
        print(f"{name}: {a.action} -> {msg}")
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
