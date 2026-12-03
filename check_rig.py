#!/usr/bin/env python3
"""Read-only rig check: snapshot every /dev/video* and read pose + gripper of each Piper X CAN channel. Moves nothing.

  python check_rig.py --can can_left can_right
Writes runs/rig_check/video*.jpg so you can pick the external / left_wrist / right_wrist devices for rig.json "cams",
and prints each arm's flange pose and gripper width.
"""
import argparse
import glob
import sys
from pathlib import Path

import cv2
import numpy as np

import hw

ap = argparse.ArgumentParser()
ap.add_argument("--can", nargs="*", default=[], help="CAN interfaces of the arms, e.g. can_left can_right")
a = ap.parse_args()
out = Path(__file__).resolve().parent / "runs" / "rig_check"
out.mkdir(parents=True, exist_ok=True)

devs = sorted(glob.glob("/dev/video*"), key=lambda s: int(s.replace("/dev/video", "")))
print(f"cameras: {len(devs)} device nodes")
for i, d in enumerate(devs, 1):
    sys.stderr.write(f"\r\033[K  [{i}/{len(devs)}] {d}"); sys.stderr.flush()
    cap = cv2.VideoCapture(d, cv2.CAP_V4L2)
    ok, f = (cap.read() if cap.isOpened() else (False, None))
    for _ in range(5):                      # let auto-exposure settle
        if ok:
            ok, f = cap.read()
    cap.release()
    if ok:
        p = out / f"{Path(d).name}.jpg"
        cv2.imwrite(str(p), f)
        sys.stderr.write("\n"); print(f"  {d}: {f.shape[1]}x{f.shape[0]} -> {p}")
sys.stderr.write("\n")

for ch in a.can:
    try:
        arm = hw.PiperX(channel=ch)
        pose, w = arm.pose(), arm.gripper_width()
        print(f"arm {ch}: flange xyz {np.round(pose[:3], 4).tolist()} m, rpy {np.round(np.rad2deg(pose[3:]), 1).tolist()} deg, "
              f"gripper {w if w is None else round(w * 1000, 1)} mm")
    except Exception as e:  # noqa: BLE001
        print(f"arm {ch}: FAILED {e}")
