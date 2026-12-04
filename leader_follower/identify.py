#!/usr/bin/env python3
"""Which CAN interface is the RIGHT arm? Read-only: sends nothing, moves nothing.

  .venv/bin/python leader_follower/identify.py --can can1 can2 --seconds 30

While it listens, do ONE of these to the RIGHT arm only:
  a) motors not enabled (just powered on): turn its base (J1) or wrist (J6) by hand by 10 deg or more, or
  b) switch the right arm's power off for 3 s (then on again).
The interface whose joints move (a) or whose feedback stops (b) is the right arm. Then rename it (sudo, you run):
  sudo ip link set can2 down && sudo ip link set can2 name can_right && sudo ip link set can_right up
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lf  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", nargs="+", default=["can1", "can2"])
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--interface", default="socketcan", help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    arms = {c: lf.Leader(c, a.interface) for c in a.can}     # Leader: read-only helpers, nothing is sent here
    try:
        start, moved, silent = {}, {c: 0.0 for c in arms}, {c: 0.0 for c in arms}
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.seconds:
            parts = []
            for c, arm in arms.items():
                q = arm.feedback_joints(max_age=0.5)
                if q is None:
                    q = arm.joints(max_age=0.5)           # an arm already in leader mode
                if q is None:
                    silent[c] += 0.1
                    parts.append(f"{c}: NO FEEDBACK")
                    continue
                start.setdefault(c, q)
                d = np.rad2deg(np.abs(q - start[c]))
                moved[c] = max(moved[c], float(d.max()))
                parts.append(f"{c}: J1 {np.rad2deg(q[0]):6.1f} J6 {np.rad2deg(q[5]):6.1f} moved {moved[c]:5.1f} deg "
                             f"mode {arm.ctrl_mode()}")
            sys.stderr.write(f"\r\033[K  {time.monotonic() - t0:4.1f}/{a.seconds:.0f} s | " + " | ".join(parts))
            sys.stderr.flush()
            time.sleep(0.1)
        print()
        for c in arms:
            print(f"{c}: moved up to {moved[c]:.1f} deg, without feedback for {silent[c]:.1f} s")
        moving = [c for c in arms if moved[c] >= 5.0]
        quiet = [c for c in arms if silent[c] >= 1.0]
        pick = moving if len(moving) == 1 else quiet if len(quiet) == 1 else []
        if pick:
            other = [c for c in arms if c != pick[0]]
            print(f"RIGHT arm (leader) = {pick[0]}" + (f", LEFT arm (follower) = {other[0]}" if len(other) == 1 else ""))
            return 0
        print("not decided: move or power-cycle exactly ONE arm (the right one) during the listen, then rerun")
        return 1
    finally:
        for arm in arms.values():
            arm.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("\nCtrl+C")
