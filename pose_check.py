#!/usr/bin/env python3
"""Read-only: print both arms' pinch point, yaw, pitch and gripper as Claude will see them (obs.json), from rig.json.
Moves nothing, never enables. Use it to check rig.json (TODO.md C3-C5): put a gripper pointing straight down by hand
(arm in teach mode or after homing) and pitch_deg must read about 90; move it 10 cm forward and x must grow by 0.10.

  .venv/bin/python pose_check.py                 # real arms on the CAN channels in rig.json
  .venv/bin/python pose_check.py --fake          # no hardware (self-check)
  .venv/bin/python pose_check.py --watch         # reprint every second until Ctrl+C
"""
import argparse
import json
import sys
import time
from pathlib import Path

import bimanual as bm_
import hw
import rig as rg

HERE = Path(__file__).resolve().parent

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--rig", default=str(HERE / "rig.json"))
ap.add_argument("--fake", action="store_true", help="fake arms, no hardware")
ap.add_argument("--watch", action="store_true", help="reprint every second")
a = ap.parse_args()
p = Path(a.rig)
if not p.exists():
    if not a.fake:
        sys.exit(f"{p} not found: cp rig.example.json rig.json first (TODO.md C)")
    p = HERE / "rig.example.json"
rig = rg.Rig.load(p)
if a.fake:
    import run_claude
    arms = run_claude.fake_arms(rig)
else:
    arms = {k: hw.PiperX(channel=rig.arms[k]["can"]) for k in ("left", "right")}
bm = bm_.Bimanual(rig, arms)
n = 0
try:
    while True:
        n += 1
        o = bm.obs("pose_check")
        for k in ("left", "right"):
            f = rig.describe(k, arms[k].pose())["flange"]
            o[k]["flange_world"] = f
            o[k]["safety"] = rig.violations(k, *bm.tool(k), *bm.tool(rig.arms[k]["other"])) or "ok"
        print(f"[{time.strftime('%H:%M:%S')} #{n}] " + json.dumps(o, indent=1), flush=True)
        if not a.watch:
            break
        time.sleep(1.0)
except KeyboardInterrupt:
    pass
