"""Leader-follower core: the RIGHT Piper X is the leader, the LEFT Piper X follows it.

How it works (pyAgxArm, AgileX's own leader/follower protocol):
- The leader is put in AgileX "leader" mode (CAN 0x470 byte0 = 0xFA, `set_leader_mode()`): zero-force drag with gravity
  compensation, and the arm itself transmits its joint angles as joint-control frames 0x155-0x157 and its gripper as
  0x159. Its status frame 0x2A1 then reports ctrl_mode 6 ("linkage teaching input mode").
- The two arms are on separate CAN adapters, so the leader's frames never reach the follower by themselves. This code
  reads them on the leader's bus and sends the follower `move_j` (MOVE J) and gripper commands on the follower's bus.
- The follower stays a normal CAN-controlled arm (ctrl_mode 1). Nothing here ever calls disable() (a Piper drops when
  disabled) and nothing opens a camera, so the cameras stay free for other programs.

Joint order and units: J1..J6 in rad, gripper width in m.
"""
import os
import time

import numpy as np

# Piper X joint limits (deg) from pyAgxArm's PIPER_X config: move_j silently clamps to these, so we clamp first.
try:
    from pyAgxArm import ArmModel, PiperFW, create_agx_arm_config
    _cfg = create_agx_arm_config(robot=ArmModel.PIPER_X, firmeware_version=PiperFW.DEFAULT,
                                 interface="virtual", channel="lf_limits")
    LIMITS_RAD = np.array(list(_cfg["joint_limits"].values()), float)          # shape (6, 2)
except ImportError:                       # pure-math use without the SDK (tests import the SDK anyway)
    LIMITS_RAD = np.deg2rad([[-150, 150], [0, 180], [-170, 0], [-89, 89], [-89, 89], [-170, 170]])

# Left/right mirror (reflection through the plane between two arms that face the same way): the yaw-type joints
# J1, J4, J6 change sign, the pitch-type joints J2, J3, J5 do not. Off by default: plain copy keeps the two arms
# moving in parallel; mirrored motion brings them TOWARD each other when the leader reaches inward.
MIRROR_SIGN = np.array([-1.0, 1.0, 1.0, -1.0, 1.0, -1.0])

MOTOR_FLAGS = ("voltage_too_low", "motor_overheating", "driver_overcurrent", "driver_overheating",
               "collision_status", "driver_error_status", "stall_status")
CTRL_MODE = {0: "standby", 1: "CAN control", 2: "teaching", 3: "ethernet", 4: "wifi", 5: "remote",
             6: "LEADER (linkage teaching input)", 7: "offline trajectory"}
ARM_STATUS = {0: "normal", 1: "e-stop", 2: "no solution", 3: "singularity", 4: "joint limit", 5: "joint comms",
              6: "brake not released", 7: "collision", 8: "overspeed in drag", 9: "joint status", 10: "other"}


def deg(q):
    return np.round(np.rad2deg(np.asarray(q, float)), 1).tolist()


# ----------------------------------------------------------------------------------------------- pure math
def map_joints(q_leader, mirror=False):
    """Leader joints -> follower goal (before clamping)."""
    q = np.asarray(q_leader, float)
    return q * MIRROR_SIGN if mirror else q.copy()


def clamp(q):
    return np.clip(np.asarray(q, float), LIMITS_RAD[:, 0], LIMITS_RAD[:, 1])


def rate_limit(prev, goal, max_step):
    """Move from prev toward goal by at most max_step (rad) per joint."""
    prev = np.asarray(prev, float)
    return prev + np.clip(np.asarray(goal, float) - prev, -max_step, max_step)


# ----------------------------------------------------------------------------------------------- CAN arms
def _open(channel, interface):
    from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
    if interface == "socketcan" and not os.path.exists(f"/sys/class/net/{channel}"):
        raise RuntimeError(f"CAN interface {channel} not found: bring it up first (see leader_follower/README.md)")
    cfg = create_agx_arm_config(robot=ArmModel.PIPER_X, firmeware_version=PiperFW.DEFAULT,
                                interface=interface, channel=channel)
    r = AgxArmFactory.create_arm(cfg)
    r.connect()
    g = r.init_effector(r.OPTIONS.EFFECTOR.AGX_GRIPPER)
    return r, g


class _Arm:
    """Shared read-only helpers. Reads the SDK's cached frames; never sends anything."""

    def __init__(self, channel, interface="socketcan"):
        self.channel = channel
        self.r, self.g = _open(channel, interface)
        self._seen = {}            # attr -> (frame timestamp, monotonic time it first changed)

    def _frame(self, obj, attr):
        return getattr(obj, attr, None)

    def age(self, obj, attr):
        """Seconds since frame `attr` last CHANGED, on this PC's monotonic clock (no reliance on the CAN timestamp
        clock base). None if never received."""
        m = self._frame(obj, attr)
        if m is None:
            return None
        now = time.monotonic()
        last = self._seen.get(attr)
        if last is None or m.timestamp != last[0]:
            self._seen[attr] = (m.timestamp, now)
            return 0.0
        return now - last[1]

    def _status_msg(self, max_age=0.5):
        a = self.age(self.r._parser, "arm_status")
        return None if a is None or a > max_age else self.r._parser.arm_status.msg

    def ctrl_mode(self, max_age=0.5):
        """ctrl_mode from 0x2A1; None if no 0x2A1 within max_age (a silent arm never shows its last cached mode)."""
        m = self._status_msg(max_age)
        return None if m is None else int(getattr(m.ctrl_mode, "value", m.ctrl_mode))

    def status(self, max_age=0.5):
        """arm_status, 0 = normal; None = no 0x2A1 within max_age."""
        m = self._status_msg(max_age)
        return None if m is None else int(getattr(m.arm_status, "value", m.arm_status))

    def talking(self, max_age=0.5):
        """True if the arm sent its status frame 0x2A1 or leader frames 0x155 within max_age."""
        p = self.r._parser
        return any(a is not None and a <= max_age for a in (self.age(p, "arm_status"), self.age(p, "leader_joint_12")))

    def feedback_joints(self, max_age=0.5):
        """Measured joints from 0x2A5-0x2A7, or None if any of the three is missing or older than max_age."""
        p = self.r._parser
        attrs = ("joint_12", "joint_34", "joint_56")
        ages = [self.age(p, a) for a in attrs]
        if any(a is None or a > max_age for a in ages):
            return None
        a, b, c = (p.joint_12.msg, p.joint_34.msg, p.joint_56.msg)
        return np.array([a.joint_1, a.joint_2, b.joint_3, b.joint_4, c.joint_5, c.joint_6], float)

    def motor_faults(self):
        """{joint: [flags]} from the drivers (0x261-0x266). arm_status can read 0 while a driver has faulted.
        A joint with no driver frame yet is reported as ['no_driver_feedback']."""
        out = {}
        for j in range(1, 7):
            m = self.r.get_driver_states(j)
            if m is None:
                out[j] = ["no_driver_feedback"]
                continue
            bad = [n for n in MOTOR_FLAGS if getattr(m.msg.foc_status, n, False)]
            if bad:
                out[j] = bad
        return out

    def gripper_feedback(self, max_age=0.5):
        """Measured gripper width (m) from 0x2A8, or None."""
        p = self.g._parser
        if self.age(p, "gripper") is None or self.age(p, "gripper") > max_age:
            return None
        m = p.gripper.msg
        return float(m.value) if getattr(m, "mode", "width") == "width" else None

    def close(self):
        try:
            self.r.disconnect()
        except Exception:  # noqa: BLE001  (closing the CAN socket only; the arm keeps its state)
            pass


class Leader(_Arm):
    """The right arm in leader mode. Read-only, except set_leader_mode / set_follower_mode / home in leader_mode.py."""

    LEADER_ATTRS = ("leader_joint_12", "leader_joint_34", "leader_joint_56")

    def joints(self, max_age=0.1):
        """Leader joint angles (rad) from the arm's own 0x155-0x157 frames, or None if any of the three frames is
        missing or older than max_age. Never fills an unseen joint with 0.0 (the SDK getter does)."""
        p = self.r._parser
        ages = [self.age(p, a) for a in self.LEADER_ATTRS]
        if any(a is None or a > max_age for a in ages):
            return None
        a, b, c = (p.leader_joint_12.msg, p.leader_joint_34.msg, p.leader_joint_56.msg)
        return np.array([a.joint_1, a.joint_2, b.joint_3, b.joint_4, c.joint_5, c.joint_6], float)

    def gripper(self, max_age=0.3):
        """(width m, source) of the leader gripper: its own 0x159 frame first, else the 0x2A8 measurement; None if
        neither is fresh."""
        p = self.g._parser
        a = self.age(p, "gripper_ctrl_feedback")
        if a is not None and a <= max_age:
            m = p.gripper_ctrl_feedback.msg
            if m.status_code not in (5,):              # 5 = angle mode command; anything else carries a width
                return float(m.value), "0x159"
        w = self.gripper_feedback(max_age)
        return None if w is None else (w, "0x2A8")

    def leader_hz(self):
        m = self._frame(self.r._parser, "leader_joint_12")
        return 0.0 if m is None else float(self.r._ctx.fps.get_fps(m.msg_type))


class Follower(_Arm):
    """The left arm. Commands go out only through enable(), move_joints() and set_gripper()."""

    def enable(self, speed_percent):
        t0 = time.time()
        while not self.r.enable():
            if time.time() - t0 > 5:
                raise RuntimeError(f"{self.channel}: enable() failed for 5 s")
            time.sleep(0.01)
        self.r.set_speed_percent(int(speed_percent))

    def move_joints(self, q):
        self.r.move_j([float(v) for v in clamp(q)])

    def set_gripper(self, width, force):
        self.g.move_gripper_m(float(width), float(force))
