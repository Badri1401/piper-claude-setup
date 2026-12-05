"""Cameras and Piper X arms. Real hardware only through classes here; fakes for tests.

Piper X calls follow pyAgxArm (github.com/agilexrobotics/pyAgxArm, demos/piper_x/test1.py and docs/piper/piper_api.md):
ArmModel.PIPER_X, connect(), get_flange_pose() -> [x,y,z,roll,pitch,yaw] (m, rad), enable(), set_speed_percent(),
move_p(pose), init_effector(OPTIONS.EFFECTOR.AGX_GRIPPER).move_gripper_m(width_m, force_N), get_gripper_status().
This module never calls disable(): on Piper that drops the arm.
"""
import os
import threading
import time

import cv2
import numpy as np


# ----------------------------------------------------------------------------------------------- cameras
class VideoFiles:
    """Replays recorded MP4s, one per camera key; frame index advances with the control step (15 fps assumed)."""

    def __init__(self, paths: dict):
        self.frames = {}
        for k, p in paths.items():
            cap, fr = cv2.VideoCapture(p), []
            while True:
                ok, f = cap.read()
                if not ok:
                    break
                fr.append(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
            cap.release()
            if not fr:
                raise RuntimeError(f"no frames in {p}")
            self.frames[k] = np.stack(fr)
        self.n = min(len(v) for v in self.frames.values())
        self.i = 0

    def tick(self):
        self.i += 1

    def exhausted(self, ahead=0):
        return self.i + ahead >= self.n

    def read(self, key):
        return self.frames[key][min(self.i, self.n - 1)]

    def close(self):
        pass


def eye_of(img, st):
    """Side-by-side stereo frame -> the eye named in the stream dict; anything else passes through unchanged."""
    if not st or st.get("layout") != "side_by_side" or img.shape[1] != st["width"]:
        return img
    half = img.shape[1] // 2
    return img[:, :half] if st.get("eye", "left") == "left" else img[:, half:]


class LiveCams:
    """One grabber thread per device keeps the newest frame, so read() never waits on the camera."""

    def __init__(self, devs: dict, width=640, height=480, streams=None):
        """streams: optional {key: calibration stream dict} (width, height, request, layout, eye): asks the device for
        `request` (else width x height) and keeps only the named eye of a side-by-side frame (TODO V6)."""
        self.caps, self.latest, self.full, self._stop = {}, {}, {}, threading.Event()
        self._stream = {}
        shared = {}
        for k, d in devs.items():
            if d in shared:            # same device for two keys (e.g. one external camera): reuse it
                self.caps[k] = shared[d]
                continue
            src = int(d) if str(d).isdigit() else d
            for _try in range(3):      # a device just released by another process can refuse the first open
                cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if isinstance(src, int) or str(src).startswith("/dev/") \
                    else cv2.VideoCapture(src)
                if cap.isOpened():
                    break
                cap.release()
                time.sleep(1.0)
            st = (streams or {}).get(k)
            w, h = (st.get("request") or (st["width"], st["height"])) if st else (width, height)
            if st:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                self._stream[d] = st
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                raise RuntimeError(f"camera {k}: cannot open {d}")
            self.caps[k] = shared[d] = cap
        self._devs = devs
        self._threads = []
        for d, cap in shared.items():
            th = threading.Thread(target=self._grab, args=(d, cap), daemon=True)
            th.start()
            self._threads.append(th)
        t0 = time.time()
        while any(self._devs[k] not in self.latest for k in devs):
            if time.time() - t0 > 5:
                missing = [k for k in devs if self._devs[k] not in self.latest]
                raise RuntimeError(f"no frames from cameras {missing} within 5 s")
            time.sleep(0.05)

    def _grab(self, d, cap):
        while not self._stop.is_set():
            ok, f = cap.read()
            if ok:
                ts = time.time()
                if self._stream.get(d, {}).get("layout") == "side_by_side":
                    self.full[d] = (ts, f)      # the whole two-eye frame (BGR), for stereo depth
                self.latest[d] = (ts, cv2.cvtColor(eye_of(f, self._stream.get(d)), cv2.COLOR_BGR2RGB))

    def tick(self):
        pass

    def exhausted(self, ahead=0):
        return False

    def read(self, key):
        ts, img = self.latest[self._devs[key]]
        if time.time() - ts > 1.0:
            raise RuntimeError(f"camera {key} stale for {time.time() - ts:.1f}s")
        return img

    def read_full(self, key):
        """Newest full side-by-side frame (BGR) of a stereo camera, or None (not side-by-side / stale)."""
        got = self.full.get(self._devs[key])
        return None if got is None or time.time() - got[0] > 1.0 else got[1]

    def close(self):
        self._stop.set()
        for th in self._threads:
            th.join(timeout=1)
        for cap in {id(c): c for c in self.caps.values()}.values():
            cap.release()


class Synthetic:
    """Moving coloured square: lets the whole loop run with no cameras."""

    def __init__(self, keys, h=180, w=320):
        self.keys, self.h, self.w, self.i = keys, h, w, 0

    def tick(self):
        self.i += 1

    def exhausted(self, ahead=0):
        return False

    def read(self, key):
        img = np.full((self.h, self.w, 3), 40 + 60 * self.keys.index(key), np.uint8)
        x = (self.i * 4) % (self.w - 30)
        img[70:100, x:x + 30] = (230, 120, 30)
        return img

    def close(self):
        pass


# ----------------------------------------------------------------------------------------------- arms
class FakeArm:
    """Stands in for a Piper X: remembers commanded targets, reports them back as the current pose."""

    def __init__(self, pose0=(0.25, 0.0, 0.25, 0.0, np.pi / 2, 0.0), width0=0.07):
        self._pose, self._w, self.sent = np.array(pose0, float), width0, 0

    def pose(self):
        return self._pose.copy()

    def gripper_width(self):
        return self._w

    def enable(self, speed_percent):
        pass

    def move(self, pose, width, force=1.0):
        self._pose, self._w = np.array(pose, float), float(width)
        self.sent += 1

    # used by bimanual.py (claude_piper)
    fake_object_m = None    # tests: width of an object between the jaws (closing stops there)
    fault = 0               # tests: arm_status code reported after the next move_pose
    _joints = np.zeros(6)

    def joints(self):
        return self._joints.copy()

    def motor_faults(self):
        return {}

    def move_joints(self, joints):
        self._joints = np.array(joints, float)
        self.sent += 1

    def move_pose(self, pose):
        self._pose = np.array(pose, float)
        self.sent += 1

    def set_gripper(self, width, force=1.0):
        w = float(width)
        if self.fake_object_m is not None and w < self.fake_object_m:
            w = self.fake_object_m
        self._w = w

    def status(self):
        return self.fault

    def close(self):
        pass


class PiperX:
    def __init__(self, channel="can0", interface="socketcan"):
        from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
        if interface == "socketcan" and not os.path.exists(f"/sys/class/net/{channel}"):
            raise RuntimeError(f"CAN interface {channel} not found: bring it up first (ip link set {channel} up ...)")
        cfg = create_agx_arm_config(robot=ArmModel.PIPER_X, firmeware_version=PiperFW.DEFAULT,
                                    interface=interface, channel=channel)
        self.r = AgxArmFactory.create_arm(cfg)
        self.r.connect()
        self.g = self.r.init_effector(self.r.OPTIONS.EFFECTOR.AGX_GRIPPER)
        self.channel = channel

    def _wait(self, fn, what, timeout=3.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = fn()
            if m is not None:
                return m.msg
            time.sleep(0.01)
        raise RuntimeError(f"{self.channel}: no {what} feedback within {timeout:.0f}s (arm powered? CAN bitrate 1M?)")

    def pose(self):
        # The pose arrives in three CAN frames and the SDK reports 0.0 for any not seen yet: wait for all three.
        def complete():
            parts = ("end_pose_xy", "end_pose_zrx", "end_pose_ryrz")
            if any(getattr(self.r._parser, p, None) is None for p in parts):
                return None
            return self.r.get_flange_pose()
        return np.array(self._wait(complete, "flange pose"), float)

    def gripper_width(self):
        try:
            m = self._wait(self.g.get_gripper_status, "gripper", timeout=1.0)
            return float(m.value) if getattr(m, "mode", "width") == "width" else None
        except RuntimeError:
            return None

    def enable(self, speed_percent):
        t0 = time.time()
        while not self.r.enable():
            if time.time() - t0 > 5:
                raise RuntimeError(f"{self.channel}: enable() failed for 5 s")
            time.sleep(0.01)
        self.r.set_speed_percent(int(speed_percent))

    def move(self, pose, width, force=1.0):
        self.r.move_p([float(v) for v in pose])
        if width is not None:
            self.g.move_gripper_m(float(width), float(force))

    def joints(self):
        """Six joint angles, rad. Like pose(): wait for all three CAN frames, never return 0.0 for an unseen one."""
        def complete():
            if any(getattr(self.r._parser, p, None) is None for p in ("joint_12", "joint_34", "joint_56")):
                return None
            return self.r.get_joint_angles()
        return np.array(self._wait(complete, "joint angle"), float)

    def motor_faults(self):
        """{joint: [flag names]} from the drivers' own status. arm_status can read 0 while a driver has faulted."""
        names = ("voltage_too_low", "motor_overheating", "driver_overcurrent", "driver_overheating",
                 "collision_status", "driver_error_status", "stall_status")
        out = {}
        for j in range(1, 7):
            s = self._wait(lambda: self.r.get_driver_states(j), f"motor {j} driver").foc_status
            bad = [n for n in names if getattr(s, n)]
            if bad:
                out[j] = bad
        return out

    def move_joints(self, joints):
        self.r.move_j([float(v) for v in joints])     # the SDK clamps targets to its joint limits

    # used by bimanual.py (claude_piper)
    def move_pose(self, pose):
        self.r.move_p([float(v) for v in pose])

    def set_gripper(self, width, force=1.0):
        self.g.move_gripper_m(float(width), float(force))

    def status(self):
        """arm_status (pyAgxArm get_arm_status): 0 normal, 1 e-stop, 2 no solution, 3 singularity, 4 joint limit,
        5 joint comms, 6 brake, 7 collision, ...; None when there is no feedback."""
        m = self.r.get_arm_status()
        if m is None:
            return None
        v = m.msg.arm_status
        return int(getattr(v, "value", v))

    def close(self):
        pass  # leave the arm enabled and holding: never disable() here
