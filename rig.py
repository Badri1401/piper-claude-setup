"""World frame, gripper geometry and safety limits of the two Piper X arms (values in rig.json).

World frame: metres, origin on the table top midway between the two arm bases, +x forward (away from the bases, into
the workspace), +y left (seen from behind the arms), +z up; the table top is z = table_z.
Each arm reports its flange pose in its own base frame (pyAgxArm get_flange_pose: [x, y, z, roll, pitch, yaw], m and rad,
R = Rz(yaw) Ry(pitch) Rx(roll)); rig.json gives each base's position and yaw in the world frame (YOU MEASURE).

Tool pose (what Claude sends and reads): the PINCH point (centre between the fingertips) in world metres, plus yaw_deg
(heading, 0 = +x, 90 = +y) and pitch_deg (90 = pointing straight down, 0 = horizontal), as in the FR3 briefing. Tool
frame R_tool = Rz(yaw) Ry(pitch) Rx(twist): its x axis is the approach direction (where the fingers point), its z axis the
jaw closing line (pitch 90: jaws close along the yaw heading). pinch = flange + tcp_m * approach. Which flange axes are
the approach direction and the jaw line is set in rig.json (approach_axis, jaw_axis): CHECK on the arm (TODO.md C5).

Self-check: python rig.py
"""
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULTS = {
    "table_z": 0.0,
    "tcp_m": 0.13,                    # flange -> pinch point along the approach axis (MEASURE)
    "approach_axis": "z",             # flange axis the fingers point along (CHECK)
    "jaw_axis": "y",                  # flange axis the jaws close along (CHECK)
    "reach_m": 0.55,                  # max distance base origin -> flange
    "keep_apart_m": 0.15,             # min distance between the two grippers (flange-pinch segments)
    "pinch_min_above_table_m": 0.005,
    "flange_min_above_table_m": 0.05,
    "min_pitch_deg": -5.0,            # never point the fingers upward
    "segment_m": 0.05,                # a move is cut into steps of at most this length ...
    "segment_deg": 10.0,              # ... and this rotation; every step is checked
    "max_move_by_m": 0.10,
    "max_rotate_deg": 30.0,
    "gripper_open_m": 0.07,
    "grip_force_n": 1.0,              # pyAgxArm move_gripper_m default
    "gripper_wait_s": 1.5,
    "holding_min_m": 0.004,           # closed jaws wider than this = something is held
    "arrive_mm": 5.0,
    "arrive_deg": 3.0,
    "arrive_timeout_s": 6.0,
    "unreach_grace_s": 0.5,           # an unreachable-target status counts only after this long (stale status guard)
    "speed_percent": 20,
    "transit_z_above_table_m": 0.15,  # while holding, sideways moves cross at this pinch height (capped at the box top)
    "transit_sideways_m": 0.10,       # ... when they go more than this far sideways (FR3 TRANSIT_Z / constrain)
}


def rpy_to_R(r, p, y):
    """R = Rz(y) Ry(p) Rx(r) (copied from dream_sample/retarget.py)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    """Inverse of rpy_to_R, pitch in [-pi/2, pi/2] (copied from dream_sample/retarget.py)."""
    p = np.arcsin(np.clip(-R[2, 0], -1.0, 1.0))
    if abs(np.cos(p)) < 1e-6:  # gimbal lock: put everything in yaw
        return np.array([0.0, p, np.arctan2(-R[0, 1], R[1, 1])])
    return np.array([np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])])


def rotvec(R):
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))
    if ang < 1e-9:
        return np.zeros(3)
    if ang > np.pi - 1e-6:   # 180 deg: the axis is the eigenvector of eigenvalue 1
        w, V = np.linalg.eigh((R + R.T) / 2)
        return V[:, int(np.argmax(w))] * ang
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(ang)) * ang


def from_rotvec(v):
    ang = np.linalg.norm(v)
    if ang < 1e-12:
        return np.eye(3)
    k = v / ang
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def angle_deg(Ra, Rb):
    return float(np.rad2deg(np.linalg.norm(rotvec(Ra.T @ Rb))))


def _axis(s):
    s = s.strip().lower()
    v = np.zeros(3)
    v["xyz".index(s[-1])] = -1.0 if s.startswith("-") else 1.0
    return v


def tool_R(yaw_deg, pitch_deg, twist_deg=0.0):
    return rpy_to_R(math.radians(twist_deg), math.radians(pitch_deg), math.radians(yaw_deg))


def tool_angles(R):
    """R_tool -> (yaw_deg, pitch_deg, twist_deg)."""
    r, p, y = np.rad2deg(R_to_rpy(R))
    return float(y), float(p), float(r)


class Rig:
    def __init__(self, cfg):
        self.c = {**DEFAULTS, **cfg}
        c = self.c
        self.arms = {}
        for name in ("left", "right"):
            a = c["arms"][name]
            yaw = math.radians(a.get("base_yaw_deg", 0.0))
            Rb = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]])
            self.arms[name] = {"p": np.array(a["base_xyz"], float), "R": Rb, "box": np.array(a["box"], float),
                               "can": a.get("can"), "other": "right" if name == "left" else "left"}
        ua, uj = _axis(c["approach_axis"]), _axis(c["jaw_axis"])
        if abs(ua @ uj) > 1e-9:
            raise ValueError("approach_axis and jaw_axis must be different flange axes")
        self.U = np.stack([ua, uj, np.cross(ua, uj)], 1)       # flange-frame vectors of tool x, tool z, tool x cross z
        self.tcp = float(c["tcp_m"])

    @classmethod
    def load(cls, path):
        return cls(json.loads(Path(path).read_text()))

    # ------------------------------------------------------------------ frames
    def flange_R_from_tool(self, Rt):
        """Tool frame -> flange frame (world): R_f maps U's columns to tool x (approach) and tool z (jaw line)."""
        a, j = Rt[:, 0], Rt[:, 2]
        W = np.stack([a, j, np.cross(a, j)], 1)
        return W @ self.U.T

    def tool_R_from_flange(self, Rf):
        a, j = Rf @ self.U[:, 0], Rf @ self.U[:, 1]
        return np.stack([a, np.cross(j, a), j], 1)

    def to_base(self, arm, pinch, Rt):
        """World pinch point + tool rotation -> pyAgxArm flange pose [x, y, z, roll, pitch, yaw] in the arm's base frame."""
        A = self.arms[arm]
        Rf = self.flange_R_from_tool(Rt)
        pf = np.asarray(pinch, float) - self.tcp * Rt[:, 0]
        pb = A["R"].T @ (pf - A["p"])
        return np.concatenate([pb, R_to_rpy(A["R"].T @ Rf)])

    def from_base(self, arm, pose):
        """pyAgxArm flange pose (base frame) -> (pinch world, R_tool, flange world)."""
        A = self.arms[arm]
        pf = A["R"] @ np.asarray(pose[:3], float) + A["p"]
        Rt = self.tool_R_from_flange(A["R"] @ rpy_to_R(*pose[3:6]))
        return pf + self.tcp * Rt[:, 0], Rt, pf

    def describe(self, arm, pose):
        pinch, Rt, pf = self.from_base(arm, pose)
        y, p, t = tool_angles(Rt)
        return {"pinch": [round(float(v), 4) for v in pinch], "yaw_deg": round(y, 1), "pitch_deg": round(p, 1),
                "twist_deg": round(t, 1), "flange": [round(float(v), 4) for v in pf]}

    def transit_z(self, arm):
        """Pinch height for sideways moves while holding: table + transit_z_above_table_m, never above the arm's box."""
        return float(min(self.arms[arm]["box"][2][1], self.c["table_z"] + self.c["transit_z_above_table_m"]))

    # ------------------------------------------------------------------ safety
    def _segment(self, pinch, Rt):
        return np.asarray(pinch, float) - self.tcp * Rt[:, 0], np.asarray(pinch, float)

    @staticmethod
    def seg_dist(a0, a1, b0, b1, n=9):
        s = np.linspace(0, 1, n)[:, None]
        A, B = a0 + s * (a1 - a0), b0 + s * (b1 - b0)
        return float(np.min(np.linalg.norm(A[:, None] - B[None], axis=2)))

    def violations(self, arm, pinch, Rt, other_pinch=None, other_Rt=None):
        """Every safety limit a tool pose of `arm` breaks (empty list = allowed). other_*: the other arm, standing still."""
        c, A = self.c, self.arms[arm]
        pinch = np.asarray(pinch, float)
        pf, _ = self._segment(pinch, Rt)
        out, tz = [], c["table_z"]
        lo, hi = A["box"][:, 0], A["box"][:, 1]
        if np.any(pinch < lo - 1e-9) or np.any(pinch > hi + 1e-9):
            out.append(f"pinch {np.round(pinch, 3).tolist()} is outside the {arm} arm's box "
                       f"x {lo[0]:.2f}..{hi[0]:.2f}, y {lo[1]:.2f}..{hi[1]:.2f}, z {lo[2]:.2f}..{hi[2]:.2f}")
        if pinch[2] < tz + c["pinch_min_above_table_m"] - 1e-9:
            out.append(f"pinch z {pinch[2]:.3f} is lower than {c['pinch_min_above_table_m'] * 100:.1f} cm above the table")
        if pf[2] < tz + c["flange_min_above_table_m"] - 1e-9:
            out.append(f"the wrist would be {(pf[2] - tz) * 100:.1f} cm above the table (min "
                       f"{c['flange_min_above_table_m'] * 100:.0f} cm): point the gripper more downward or go higher")
        d = float(np.linalg.norm(pf - A["p"]))
        if d > c["reach_m"]:
            out.append(f"out of reach: wrist {d:.2f} m from the {arm} base (max {c['reach_m']:.2f} m)")
        pitch = tool_angles(Rt)[1]
        if pitch < c["min_pitch_deg"]:
            out.append(f"pitch {pitch:.0f} deg points upward (min {c['min_pitch_deg']:.0f})")
        if other_pinch is not None:
            q0, q1 = self._segment(other_pinch, other_Rt)
            gap = self.seg_dist(pf, pinch, q0, q1)
            if gap < c["keep_apart_m"]:
                out.append(f"the grippers would be {gap * 100:.1f} cm apart (min {c['keep_apart_m'] * 100:.0f} cm)")
        return out

    def path(self, p0, R0, p1, R1):
        """Waypoints (pinch, R_tool) from the current pose (excluded) to the goal (included)."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        v = rotvec(R0.T @ R1)
        n = max(1, math.ceil(np.linalg.norm(p1 - p0) / self.c["segment_m"] - 1e-9),
                math.ceil(np.rad2deg(np.linalg.norm(v)) / self.c["segment_deg"] - 1e-9))
        return [(p0 + (p1 - p0) * k / n, R0 @ from_rotvec(v * k / n)) for k in range(1, n + 1)]


def _selftest():
    rig = Rig.load(HERE / "rig.example.json")
    rng = np.random.default_rng(0)
    for arm in ("left", "right"):
        for _ in range(200):
            y, p, t = rng.uniform(-179, 179), rng.uniform(-80, 89), rng.uniform(-60, 60)
            pinch = rng.uniform([0.1, -0.3, 0.05], [0.5, 0.3, 0.3])
            Rt = tool_R(y, p, t)
            pose = rig.to_base(arm, pinch, Rt)
            assert -np.pi / 2 - 1e-9 <= pose[4] <= np.pi / 2 + 1e-9
            q, Rq, _ = rig.from_base(arm, pose)
            assert np.allclose(q, pinch, atol=1e-9) and angle_deg(Rq, Rt) < 1e-6
    # pitch 90 (down): approach is -z, jaw line along the yaw heading; with approach = flange z the flange z points down
    Rt = tool_R(30, 90)
    assert np.allclose(Rt[:, 0], [0, 0, -1], atol=1e-9) and np.allclose(Rt[:, 2], [np.cos(np.pi / 6), np.sin(np.pi / 6), 0], atol=1e-9)
    Rf = rig.flange_R_from_tool(Rt)
    assert np.allclose(Rf[:, 2], [0, 0, -1], atol=1e-9)
    # pinch is tcp_m below the flange when pointing down
    pose = rig.to_base("left", [0.3, 0.3, 0.05], Rt)
    _, _, pf = rig.from_base("left", pose)
    assert abs(pf[2] - (0.05 + rig.tcp)) < 1e-9
    # tool_angles round trip, away from gimbal lock
    assert np.allclose(tool_angles(tool_R(40, 30, 5)), (40, 30, 5), atol=1e-9)
    # path: 12 cm move -> 3 steps of <= 5 cm, ends at the goal
    wp = rig.path([0.3, 0.3, 0.2], tool_R(0, 90), [0.42, 0.3, 0.2], tool_R(0, 90))
    assert len(wp) == 3 and np.allclose(wp[-1][0], [0.42, 0.3, 0.2])
    print("rig selftest OK")


if __name__ == "__main__":
    _selftest()
