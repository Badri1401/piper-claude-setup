#!/usr/bin/env python3
"""Step 2 (READ-ONLY, never enables or moves): per arm, record the CAN adapter's USB port, the firmware, the current
flange pose and gripper width into the calibration file.

  python piper_rig/arm_probe.py                     # both arms, CAN names from the calibration file
"""
import subprocess

import calib_core as cc

cal = cc.load_calib()
for name in cc.ARMS:
    a = cal["arms"][name]
    can = a["can"]
    try:
        bus = subprocess.run(["ethtool", "-i", can], capture_output=True, text=True, timeout=5).stdout
        a["usb_port"] = next((l.split(":", 1)[1].strip() for l in bus.splitlines() if l.startswith("bus-info")), "unknown")
    except FileNotFoundError:
        a["usb_port"] = "unknown (ethtool not installed: sudo apt install ethtool)"
    arm = cc.open_arm(can)
    pose = arm.pose()
    fw = arm.r.get_firmware(timeout=1.0)                    # pyAgxArm piper driver.py:678 (dict or None)
    a["firmware"] = fw if fw is not None else "no reply to get_firmware()"
    w = arm.gripper_width()
    print(f"{name} ({can}): usb {a['usb_port']}  firmware {a['firmware']}\n   flange pose {[round(float(v), 4) for v in pose]}"
          f"  gripper {w}")
cc.save_calib(cal, what="arm_probe")
