"""Claude's commands on the two Piper X arms: the briefing, the tool declarations and their execution.

Port of the FR3 "google" flow (kosha_real/baseline/briefing.py: goto, move_by, rotate_by, open/close_gripper, home,
done) with an `arm` argument. Not ported: look_at/deproject/mark_points/plan_constrain/adjust_eef, because they need
depth, hand-eye calibration and cuRobo, which this rig does not have.

Every motion is cut into short steps (rig.path); every step of the moving arm is checked against the safety limits
with the other arm standing still (rig.violations) BEFORE anything moves; a refused command moves nothing. On the
real arm each step is sent with move_p and the code waits until the flange pose arrives, the arm reports a fault,
or the time runs out. Never calls disable() (it drops the arm).
"""
import inspect
import time

import numpy as np

import rig as rg

ARM = {"type": "string", "enum": ["left", "right"], "description": "which arm"}
_N = {"type": "number"}


def _f(name, desc, props=None, required=()):
    return {"type": "function", "name": name, "description": desc,
            "parameters": {"type": "object", "properties": props or {}, "required": list(required)}}


TOOLS = [
    _f("goto", "Move one arm's pinch point to x, y, z (world, metres) with the given heading and tilt (defaults: keep the "
               "current ones). The path is a straight line, checked against the safety limits before anything moves.",
       {"arm": ARM, "x": _N, "y": _N, "z": _N,
        "yaw_deg": dict(_N, description="heading in degrees, 0 = +x, 90 = +y"),
        "pitch_deg": dict(_N, description="90 = pointing straight down, 0 = horizontal")}, ("arm", "x", "y", "z")),
    _f("move_by", "Move one arm's pinch point by dx, dy, dz metres (world axes), keeping the orientation.",
       {"arm": ARM, "dx": _N, "dy": _N, "dz": _N}, ("arm",)),
    _f("rotate_by", "Turn one arm's gripper about its pinch point: change heading by dyaw_deg and tilt by dpitch_deg.",
       {"arm": ARM, "dyaw_deg": _N, "dpitch_deg": _N}, ("arm",)),
    _f("open_gripper", "Open one arm's jaws (to width_cm, default fully open).",
       {"arm": ARM, "width_cm": dict(_N, description="optional opening in cm")}, ("arm",)),
    _f("close_gripper", "Close one arm's jaws; obs.json then says whether something is held.", {"arm": ARM}, ("arm",)),
    _f("home", "Move one arm back to the pose it had at the start of the attempt.", {"arm": ARM}, ("arm",)),
    _f("done", "Declare the task finished. Only call this when it is."),
]
MOTION = {"goto", "move_by", "rotate_by", "open_gripper", "close_gripper", "home"}

RULES = """You control two Piper X robot arms (left and right), each with a parallel gripper, on a real table, one command at a time.

FRAME AND UNITS
- Positions are metres in one world frame shared by both arms: origin on the table top midway between the two arm
  bases, +x forward (away from the bases, into the workspace), +y to the left (seen from behind the arms), +z up.
  The table top is z = {table_z:+.3f} m. The left arm's base is at {left_base}, the right arm's base at {right_base}.
- A position you send is the PINCH POINT of that arm's gripper: the centre between the two fingertips.
- yaw_deg: heading in degrees, 0 = +x, 90 = +y. pitch_deg: how far the gripper points down, 90 = straight down,
  0 = horizontal. With pitch 90 the jaws close along the yaw heading. With pitch 0 they close vertically.

SAFETY LIMITS (checked before anything moves; a command that breaks one is refused and nothing moves)
- Left arm's pinch point stays in x {lbx}, y {lby}, z {lbz}; right arm's in x {rbx}, y {rby}, z {rbz}.
- The two grippers stay at least {keep_cm:.0f} cm apart. Only one arm moves at a time; the other stands still.
- The pinch point stays at least {pinch_min_cm:.1f} cm above the table and the wrist at least {flange_min_cm:.0f} cm above it.
- move_by at most {move_by_cm:.0f} cm, rotate_by at most {rot_deg:.0f} degrees per command. Each wrist stays within {reach_m:.2f} m of its base.

WHAT YOU SEE AFTER EVERY COMMAND
- Three pictures, in this order: the external camera ({external_note}), the left wrist camera and the right wrist
  camera (each on its gripper, looking along the fingers).
- The cameras are NOT calibrated: there is no depth and no grid. Estimate where objects are from the pictures, using
  the grippers as rulers: obs.json gives each pinch point exactly. Approach in steps: move above the object, look at
  that arm's wrist picture, correct with move_by, then descend.
- obs.json: status of your last command and, for each arm, the pinch point (x, y, z), yaw_deg, pitch_deg, gripper
  opening in cm and whether something is held; and the distance between the grippers.
- The world is frozen while you think. Each command runs to completion before you see the result.{dry}

PACE (choose on your first turn and say which)
- coarse: few commands when the scene is clear; hover-and-check: go above the target first, check the wrist view,
  then act; fine: small move_by steps when contact is delicate.
You have at most {max_moves} commands per attempt. Three invalid commands in a row end the attempt.

STATUS VALUES
- ok: the command finished.
- refused: it would break a safety limit (the reason is given); nothing moved. Choose another target.
- skipped: the operator declined this command; nothing moved.
- grasp_failed: the jaws closed on nothing. Look again and retry with a corrected position or heading.
- not_reached: the arm did not reach the target in time; obs.json says where it stopped.
- error: the command was malformed; nothing moved.
- A collision, an emergency stop or an arm fault ends the attempt; the operator decides.

OUTPUT FORMAT
Every turn: one short sentence saying what you observe and what you will do, then exactly ONE function call.
Call done() only when the task is finished. Calling done() early ends the attempt as a failure."""

DRY = ("\n- DRY RUN: the arms do NOT really move, so the pictures will not change; obs.json shows where the arms would be. "
       "Act as if they moved.")
FAULTS = {1: "estop", 7: "collision"}
UNREACH = {2: "no solution", 3: "singularity", 4: "joint limit"}


BATCH = """

BATCHES (this run)
- Each turn you may send 1 to {batch} commands. They run in order with no new pictures in between; the batch stops at
  the first command whose status is not ok (the rest report not_run). Pictures and obs.json come after the batch.
- Batch only steps that do not need a look in between (e.g. move above the target, descend, close the gripper, lift).
  Send one command when the next step depends on what the wrist camera will show.
- Each command counts toward the {max_moves}-command limit."""


def first_turn_text(rig, task, max_moves, dry=False, batch=1):
    c, A = rig.c, rig.arms

    def rng(a, i):
        return f"{A[a]['box'][i][0]:.2f}..{A[a]['box'][i][1]:.2f}"

    rules = RULES.format(
        table_z=c["table_z"], left_base=np.round(A["left"]["p"], 3).tolist(), right_base=np.round(A["right"]["p"], 3).tolist(),
        lbx=rng("left", 0), lby=rng("left", 1), lbz=rng("left", 2), rbx=rng("right", 0), rby=rng("right", 1), rbz=rng("right", 2),
        keep_cm=c["keep_apart_m"] * 100, pinch_min_cm=c["pinch_min_above_table_m"] * 100,
        flange_min_cm=c["flange_min_above_table_m"] * 100, move_by_cm=c["max_move_by_m"] * 100, rot_deg=c["max_rotate_deg"],
        reach_m=c["reach_m"], external_note=c.get("external_cam_note", "fixed camera"), dry=DRY if dry else "",
        max_moves=max_moves)
    if batch > 1:
        rules = (rules.replace("on a real table, one command at a time.", "on a real table.")
                 .replace("then exactly ONE function call.", f"then 1 to {batch} commands (see BATCHES).")
                 + BATCH.format(batch=batch, max_moves=max_moves))
    return f"{rules}\n\nTASK: {task}\n\nHere is the scene before your first command."


class Bimanual:
    """arms: {"left": arm, "right": arm} with pose(), gripper_width(), move_pose(pose), set_gripper(w, force), status()
    (hw.PiperX or hw.FakeArm). confirm(text) -> "go" | "skip" | "stop" is asked before every motion (None = never)."""

    def __init__(self, rig, arms, confirm=None, sleep=time.sleep, poll_s=0.05):
        self.rig, self.arms, self.confirm, self.sleep, self.poll_s = rig, arms, confirm, sleep, poll_s
        self.start = {a: self.tool(a) for a in ("left", "right")}
        self.holding = {"left": None, "right": None}
        self.stopped = None          # set when the episode must end (fault, operator stop)

    # ------------------------------------------------------------------ state
    def tool(self, arm):
        pinch, Rt, _ = self.rig.from_base(arm, self.arms[arm].pose())
        return pinch, Rt

    def obs(self, status):
        out = {"status": status}
        pts = {}
        for a in ("left", "right"):
            d = self.rig.describe(a, self.arms[a].pose())
            w = self.arms[a].gripper_width()
            out[a] = {"pinch": d["pinch"], "yaw_deg": d["yaw_deg"], "pitch_deg": d["pitch_deg"],
                      "gripper_cm": None if w is None else round(w * 100, 1), "holding": self.holding[a]}
            if abs(d["twist_deg"]) > 2:
                out[a]["twist_deg"] = d["twist_deg"]
            pts[a] = self.tool(a)
        (pl, Rl), (pr, Rr) = pts["left"], pts["right"]
        out["grippers_apart_cm"] = round(100 * self.rig.seg_dist(*self.rig._segment(pl, Rl), *self.rig._segment(pr, Rr)), 1)
        return out

    # ------------------------------------------------------------------ commands
    def execute(self, name, args):
        fn = getattr(self, "cmd_" + str(name), None)
        if fn is None:
            return {"status": "error", "error": f"unknown command {name}"}
        try:
            inspect.signature(fn).bind(**args)
        except TypeError as e:
            return {"status": "error", "error": f"bad arguments for {name}: {e}"}
        if args.get("arm") not in ("left", "right"):
            return {"status": "error", "error": "arm must be 'left' or 'right'"}
        bad = [k for k, v in args.items() if k != "arm" and v is not None
               and not (isinstance(v, (int, float)) and not isinstance(v, bool) and np.isfinite(v))]
        if bad:
            return {"status": "error", "error": f"{name}: {bad} must be finite numbers"}
        return fn(**args)

    @staticmethod
    def _arm(arm):
        return arm

    def _ask(self, text):
        if self.confirm is None:
            return None
        ans = self.confirm(text)
        if ans == "stop":
            self.stopped = "operator_stop"
            return {"status": "skipped", "error": "the operator stopped the attempt"}
        if ans == "skip":
            return {"status": "skipped", "error": "the operator declined this command"}
        return None

    def _move(self, arm, p1, R1, what):
        p0, R0 = self.tool(arm)
        op, oR = self.tool(self.rig.arms[arm]["other"])
        wps = self.rig.path(p0, R0, p1, R1)
        for i, (p, R) in enumerate(wps):
            bad = self.rig.violations(arm, p, R, op, oR)
            if bad:
                where = "the target" if i == len(wps) - 1 else f"step {i + 1} of {len(wps)} on the way"
                return {"status": "refused", "error": f"{where}: " + "; ".join(bad)}
        y, pt, _ = rg.tool_angles(R1)
        dist = float(np.linalg.norm(np.asarray(p1) - p0))
        no = self._ask(f"{arm} {what}: pinch {np.round(p0, 3).tolist()} -> {np.round(p1, 3).tolist()} "
                       f"({dist * 100:.1f} cm, {len(wps)} steps), yaw {y:.0f} pitch {pt:.0f}")
        if no:
            return no
        c, A = self.rig.c, self.arms[arm]
        for i, (p, R) in enumerate(wps):
            target = self.rig.to_base(arm, p, R)
            A.move_pose(target)
            t0 = time.time()
            while True:
                st = A.status()
                if st in FAULTS or (st not in (None, 0) and st not in UNREACH):
                    self.stopped = f"arm_fault_{FAULTS.get(st, st)}"
                    return {"status": FAULTS.get(st, "fault"), "error": f"{arm} arm reported arm_status {st}; the attempt ends"}
                cur = A.pose()
                if (np.linalg.norm(cur[:3] - target[:3]) * 1000 <= c["arrive_mm"]
                        and rg.angle_deg(rg.rpy_to_R(*cur[3:]), rg.rpy_to_R(*target[3:])) <= c["arrive_deg"]):
                    break
                # no solution / singularity / joint limit counts only after a grace time: right after move_p the
                # status can still be the one left over from the previous command (unverified on the arm, TODO V3)
                if st in UNREACH and time.time() - t0 >= c["unreach_grace_s"]:
                    return {"status": "not_reached", "error": f"{arm} arm: {UNREACH[st]} at step {i + 1} of {len(wps)}"}
                if time.time() - t0 > c["arrive_timeout_s"]:
                    return {"status": "not_reached", "error": f"{arm} arm did not arrive at step {i + 1} of {len(wps)} "
                                                              f"within {c['arrive_timeout_s']:.0f} s"}
                self.sleep(self.poll_s)
        return {"status": "ok"}

    def cmd_goto(self, arm, x, y, z, yaw_deg=None, pitch_deg=None):
        arm = self._arm(arm)
        _, R0 = self.tool(arm)
        y0, p0, t0 = rg.tool_angles(R0)
        keep = yaw_deg is None and pitch_deg is None
        R1 = R0 if keep else rg.tool_R(y0 if yaw_deg is None else float(yaw_deg), p0 if pitch_deg is None else float(pitch_deg),
                                       t0 if keep else 0.0)
        return self._move(arm, np.array([x, y, z], float), R1, "goto")

    def cmd_move_by(self, arm, dx=0.0, dy=0.0, dz=0.0):
        arm = self._arm(arm)
        d = np.array([dx, dy, dz], float)
        lim = self.rig.c["max_move_by_m"]
        if np.linalg.norm(d) > lim + 1e-9:
            return {"status": "refused", "error": f"move_by is {np.linalg.norm(d) * 100:.1f} cm; at most {lim * 100:.0f} cm "
                                                  f"(use goto for longer moves)"}
        p0, R0 = self.tool(arm)
        return self._move(arm, p0 + d, R0, "move_by")

    def cmd_rotate_by(self, arm, dyaw_deg=0.0, dpitch_deg=0.0):
        arm = self._arm(arm)
        lim = self.rig.c["max_rotate_deg"]
        if max(abs(dyaw_deg), abs(dpitch_deg)) > lim + 1e-9:
            return {"status": "refused", "error": f"rotate_by at most {lim:.0f} degrees per axis"}
        p0, R0 = self.tool(arm)
        y, p, t = rg.tool_angles(R0)
        return self._move(arm, p0, rg.tool_R(y + dyaw_deg, min(90.0, p + dpitch_deg), t), "rotate_by")

    def _grip(self, arm, width, what):
        no = self._ask(f"{arm} {what}: jaws to {width * 100:.1f} cm")
        if no:
            return None, no
        self.arms[arm].set_gripper(width, self.rig.c["grip_force_n"])
        self.sleep(self.rig.c["gripper_wait_s"])
        return self.arms[arm].gripper_width(), None

    def cmd_open_gripper(self, arm, width_cm=None):
        arm = self._arm(arm)
        mx = self.rig.c["gripper_open_m"]
        w = mx if width_cm is None else float(width_cm) / 100
        if not 0 <= w <= mx + 1e-9:
            return {"status": "error", "error": f"width_cm must be 0..{mx * 100:.0f}"}
        _, no = self._grip(arm, w, "open_gripper")
        if no:
            return no
        self.holding[arm] = False
        return {"status": "ok"}

    def cmd_close_gripper(self, arm):
        arm = self._arm(arm)
        w, no = self._grip(arm, 0.0, "close_gripper")
        if no:
            return no
        if w is None:
            self.holding[arm] = None
            return {"status": "ok", "note": "gripper width unknown (no feedback)"}
        self.holding[arm] = bool(w > self.rig.c["holding_min_m"])
        return {"status": "ok" if self.holding[arm] else "grasp_failed"}

    def cmd_home(self, arm):
        arm = self._arm(arm)
        p, R = self.start[arm]
        return self._move(arm, p, R, "home")
