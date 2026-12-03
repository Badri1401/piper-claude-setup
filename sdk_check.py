#!/usr/bin/env python3
"""pyAgxArm / Piper X check with NO hardware: python-can's in-process 'virtual' bus stands in for the CAN cable.

1. hw.PiperX opens on the virtual bus with ArmModel.PIPER_X (same calls as on the real arm).
2. move_p / move_gripper_m / set_speed_percent are sent; a sniffer on the same bus must see CAN frames.
3. The pose command payloads (0x152-0x154) are replayed on the feedback IDs (0x2A2-0x2A4) as if the arm reported
   them: get_flange_pose() must decode the same pose (SDK metre/radian <-> CAN units round trip).
4. pose() with no feedback must fail with our timeout message, not hang.
Exit 0 = all PASS.
"""
import sys
import threading
import time

import can
import numpy as np

import hw

CH = "pcs_sdk_check"
res = []


def check(name, ok, detail=""):
    res.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")


sniff = can.Bus(interface="virtual", channel=CH)
got = []
stop = threading.Event()


def _rx():
    while not stop.is_set():
        m = sniff.recv(0.05)
        if m is not None:
            got.append(m)


threading.Thread(target=_rx, daemon=True).start()

arm = hw.PiperX(channel=CH, interface="virtual")
check("PiperX opens on virtual CAN (ArmModel.PIPER_X, AGX gripper effector)", True)

t0 = time.time()
try:
    arm.pose()
    check("pose() without feedback times out", False, "returned a pose with no arm on the bus?")
except RuntimeError as e:
    check("pose() without feedback times out", "no flange pose feedback" in str(e), f"{time.time() - t0:.1f}s: {e}")

target = [0.123456, -0.054321, 0.234567, 0.1, 0.5, -0.3]
got.clear()
arm.r.set_speed_percent(20)
arm.move(target, 0.035)
time.sleep(0.3)
ids = sorted({m.arbitration_id for m in got})
check("move_p + gripper + speed produce CAN frames", len(got) >= 3, f"{len(got)} frames, ids {[hex(i) for i in ids]}")

# replay what we sent as if it came from the arm (snapshot first: the sniffer also hears the replay)
stop.set()
sent = [m for m in got if m.arbitration_id in (0x152, 0x153, 0x154)]
feeder = can.Bus(interface="virtual", channel=CH)
for _ in range(20):
    for m in sent:
        # command 0x152-0x154 -> feedback 0x2A2-0x2A4 (pyAgxArm msgs/piper/default/feedback/arm_feedback_end_pose.py)
        feeder.send(can.Message(arbitration_id=m.arbitration_id + 0x150, data=m.data, is_extended_id=m.is_extended_id))
    time.sleep(0.01)
fp = arm.r.get_flange_pose()
if fp is None:
    check("flange pose round trip (command frames read back as feedback)", False,
          "SDK decoded no pose from the replayed feedback frames")
else:
    err = np.abs(np.array(fp.msg) - np.array(target))
    check("flange pose round trip (command frames read back as feedback)", bool(err.max() < 1e-3),
          f"sent {target} read {np.round(fp.msg, 6).tolist()} max err {err.max():.2e}")
stop.set()
for b in (sniff, feeder):
    b.shutdown()
print(f"\n{sum(res)}/{len(res)} SDK checks passed  (pyAgxArm {getattr(__import__('pyAgxArm'), '__version__', '?')}, python-can {can.__version__})")
sys.exit(0 if all(res) else 1)
