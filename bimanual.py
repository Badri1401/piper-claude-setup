"""Claude's commands on the two Piper X arms: the briefing, the tool declarations and their execution.

Port of the FR3 "google" flow (kosha_real/baseline/briefing.py + harness.py: goto, move_by, rotate_by, look_at,
deproject, grasp, place, open/close_gripper, home, done) with an `arm` argument. deproject uses the wrist cameras'
stereo depth (depth_stereo.WristDepth: a snapshot taken with the pictures). Not ported: mark_points/constrain/
move_along/plan_constrain/exec_plan/adjust_eef/place_until_contact/move_until_contact (named 3D points, cuRobo,
contact sensing).

Every motion is cut into short steps (rig.path); every step of the moving arm is checked against the safety limits
with the other arm standing still (rig.violations) BEFORE anything moves; a refused command moves nothing. Multi-step
commands (grasp, place, look_at, and goto/home with the transit rise while holding) plan ALL their legs first and
check every waypoint of every leg before the first one moves (and before the gripper opens). On the real arm each
step is sent with move_p and the code waits until the flange pose arrives, the arm reports a fault, or the time runs
out. A target within arrive_mm / arrive_deg of the current pose is "already there": ok, nothing sent, nothing asked.

Operator confirm: ONE question per command, macros included (grasp = open + 3 legs + close is one question), asked
after the safety check and before anything moves, so "skip" always means nothing moved. The single exception: a grasp
whose pre-grasp leg the arm reports unreachable is re-planned with yaw + 180 and that new plan is asked again.
Never calls disable() (it drops the arm).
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
    _f("look_at", "Hover one arm's wrist camera 25 cm above a point (lower if the arm's box top is closer), looking "
                  "straight down (yaw 0), to inspect it.",
       {"arm": ARM, "x": _N, "y": _N, "z": _N}, ("arm", "x", "y", "z")),
    _f("deproject", "Return the world point (x, y, z in metres) of the surface seen at pixel (u, v) of that arm's LAST "
                    "wrist picture (u = column from the left edge, v = row from the top, in the picture as you received "
                    "it). Moves nothing. Status no_depth (with the reason) when that pixel has no reliable depth.",
       {"arm": ARM, "u": dict(_N, description="pixel column in the wrist picture"),
        "v": dict(_N, description="pixel row in the wrist picture")}, ("arm", "u", "v")),
    _f("grasp", "Open, approach the pinch point from 10 cm back along the gripper direction, close, check the grip, "
                "lift 10 cm. Status grasp_failed if the jaws close on nothing. yaw_deg default: the current heading; "
                "pitch_deg default 90 (top-down).",
       {"arm": ARM, "x": _N, "y": _N, "z": _N,
        "yaw_deg": dict(_N, description="heading in degrees, 0 = +x, 90 = +y; the jaws close along it at pitch 90"),
        "pitch_deg": dict(_N, description="90 = pointing straight down (default), 0 = horizontal")}, ("arm", "x", "y", "z")),
    _f("place", "Move the held object 10 cm above the point (crossing at the transit height), lower to it, open, rise "
                "10 cm. Orientation defaults: keep the current one.",
       {"arm": ARM, "x": _N, "y": _N, "z": _N, "yaw_deg": _N, "pitch_deg": _N}, ("arm", "x", "y", "z")),
    _f("open_gripper", "Open one arm's jaws (to width_cm, default fully open).",
       {"arm": ARM, "width_cm": dict(_N, description="optional opening in cm")}, ("arm",)),
    _f("close_gripper", "Close one arm's jaws; obs.json then says whether something is held.", {"arm": ARM}, ("arm",)),
    _f("home", "Move one arm back to the pose it had at the start of the attempt.", {"arm": ARM}, ("arm",)),
    _f("done", "Declare the task finished. Only call this when it is."),
]
MOTION = {"goto", "move_by", "rotate_by", "look_at", "grasp", "place", "open_gripper", "close_gripper", "home"}
APPROACH_M = 0.10        # grasp: pre-grasp point this far back along the approach direction (FR3 cmd_grasp)
LIFT_M = 0.10            # grasp lifts / place rises this far; place starts this far above the target (FR3)
LOOK_AT_M = 0.25         # look_at hover height above the point (FR3 sim cmd_look_at)
FLIP_MIN_PITCH = 80.0    # grasp retries with yaw + 180 only this close to top-down (FR3 _move)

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

COMMANDS THAT DO SEVERAL STEPS (the whole sequence is checked before anything moves)
- grasp: open, go 10 cm back along the gripper direction, approach, close, check the grip, lift 10 cm. A top-down
  grasp (pitch over 80) that is refused or unreachable is retried once with yaw + 180 (the jaws are symmetric); the
  result then says so. An arm that holds something must place it (or open_gripper) before it can grasp.
- place: move the held object 10 cm above the point, lower to it, open, rise 10 cm.
- look_at: hover the wrist camera 25 cm above a point, looking straight down, to inspect it.
- While an arm holds something, goto, home, look_at and place that move more than {sideways_cm:.0f} cm sideways first rise
  straight up to pinch z = {transit_z}, cross at that height, then descend.
- A target within {arrive_mm:.0f} mm and {arrive_deg:.0f} degrees of where the arm already is: status ok, nothing moves.

WHAT YOU SEE AFTER EVERY COMMAND
- Three pictures, in this order: the external camera ({external_note}), the left wrist camera and the right wrist
  camera (each on its gripper, looking along the fingers).
{seeing}
- obs.json: status of your last command and, for each arm, the pinch point (x, y, z), yaw_deg, pitch_deg, gripper
  opening in cm and whether something is held; and the distance between the grippers.
- The world is frozen while you think. Each command runs to completion before you see the result.{dry}

PACE (choose on your first turn and say which)
- coarse: few commands when the scene is clear (grasp, place, done); hover-and-check: look_at or goto above the
  target first, check the wrist view, then act; fine: small move_by steps when contact is delicate.
You have at most {max_moves} commands per attempt. Three invalid commands in a row end the attempt.

STATUS VALUES
- ok: the command finished.
- refused: it would break a safety limit (the reason is given); nothing moved. Choose another target.
- skipped: the operator declined this command; nothing moved.
- grasp_failed: the jaws closed on nothing (grasp still lifts 10 cm). Look again (look_at) and retry with a corrected
  position or heading.
- not_reached: the arm did not reach the target in time; obs.json says where it stopped.
- error: the command was malformed; nothing moved.
- no_depth: deproject found no reliable depth at that pixel (the reason is given). Pick another pixel or look closer.
- A collision, an emergency stop or an arm fault ends the attempt; the operator decides.

OUTPUT FORMAT
Every turn: one short sentence saying what you observe and what you will do, then exactly ONE function call.
Call done() only when the task is finished. Calling done() early ends the attempt as a failure."""

NO_DEPTH = """- The cameras give no depth and no grid. Estimate where objects are from the pictures, using the grippers as
  rulers: obs.json gives each pinch point exactly. Approach in steps: move above the object, look at that arm's wrist
  picture, correct with move_by, then descend."""

DEPTH = """- The WRIST cameras measure depth: deproject(arm, u, v) gives the world point (x, y, z) of the surface at pixel
  (u, v) of that arm's last wrist picture. The yellow rulers on the top and left edges of each wrist picture are in
  these pixels. The external camera has no depth (overview only).
- Before grasp or place, deproject a pixel in the middle of the target's top surface (not on its edge, not on clear
  or shiny plastic, which may give no_depth) and use that x, y. The answer is the visible surface: for a top-down grasp
  put the pinch point about 2 cm below the top of a small part (a bottle cap or neck), lower for a big object. Check
  the answer against obs.json (the pinch points are exact) and against the picture before you move.
- deproject moves nothing. You may send several deprojects in one turn (they count as commands); their answers come
  in the next message. To see the target better first: look_at a point above it, then deproject in the new picture."""

DRY = ("\n- DRY RUN: the arms do NOT really move, so the pictures will not change; obs.json shows where the arms would be. "
       "Act as if they moved.")
FAULTS = {1: "estop", 7: "collision"}
UNREACH = {2: "no solution", 3: "singularity", 4: "joint limit"}


BATCH = """

BATCHES (this run)
- Each turn you may send 1 to {batch} commands. They run in order with no new pictures in between; the batch stops at
  the first command whose status is not ok or no_depth (the rest report not_run). Pictures and obs.json come after the batch.
- Batch only steps that do not need a look in between (e.g. move above the target, descend, close the gripper, lift).
  Send one command when the next step depends on what the wrist camera will show.
- Each command counts toward the {max_moves}-command limit."""


def first_turn_text(rig, task, max_moves, dry=False, batch=1, depth=False):
    c, A = rig.c, rig.arms

    def rng(a, i):
        return f"{A[a]['box'][i][0]:.2f}..{A[a]['box'][i][1]:.2f}"

    tl, tr = rig.transit_z("left"), rig.transit_z("right")
    tz = f"{tl:.2f} m" if abs(tl - tr) < 5e-3 else f"{tl:.2f} m (left arm), {tr:.2f} m (right arm)"

    rules = RULES.format(
        table_z=c["table_z"], left_base=np.round(A["left"]["p"], 3).tolist(), right_base=np.round(A["right"]["p"], 3).tolist(),
        lbx=rng("left", 0), lby=rng("left", 1), lbz=rng("left", 2), rbx=rng("right", 0), rby=rng("right", 1), rbz=rng("right", 2),
        keep_cm=c["keep_apart_m"] * 100, pinch_min_cm=c["pinch_min_above_table_m"] * 100,
        flange_min_cm=c["flange_min_above_table_m"] * 100, move_by_cm=c["max_move_by_m"] * 100, rot_deg=c["max_rotate_deg"],
        reach_m=c["reach_m"], sideways_cm=c["transit_sideways_m"] * 100, transit_z=tz,
        arrive_mm=c["arrive_mm"], arrive_deg=c["arrive_deg"], external_note=c.get("external_cam_note", "fixed camera"), dry=DRY if dry else "",
        seeing=DEPTH if depth else NO_DEPTH,
        max_moves=max_moves)
    if batch > 1:
        rules = (rules.replace("on a real table, one command at a time.", "on a real table.")
                 .replace("then exactly ONE function call.", f"then 1 to {batch} commands (see BATCHES).")
                 + BATCH.format(batch=batch, max_moves=max_moves))
    return f"{rules}\n\nTASK: {task}\n\nHere is the scene before your first command."


class Bimanual:
    """arms: {"left": arm, "right": arm} with pose(), gripper_width(), move_pose(pose), set_gripper(w, force), status()
    (hw.PiperX or hw.FakeArm). confirm(text) -> "go" | "skip" | "stop" is asked before every motion (None = never)."""

    def __init__(self, rig, arms, confirm=None, sleep=time.sleep, poll_s=0.05, depth=None):
        self.rig, self.arms, self.confirm, self.sleep, self.poll_s = rig, arms, confirm, sleep, poll_s
        self.depth = depth           # depth_stereo.WristDepth or None (deproject then answers no_depth)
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

    # ------------------------------------------------------------------ planning and sending
    def _there(self, p0, R0, p1, R1):
        """FR3 "already there": within the arrival tolerance of the goal (position and orientation)."""
        c = self.rig.c
        return (np.linalg.norm(np.asarray(p1, float) - np.asarray(p0, float)) * 1000 <= c["arrive_mm"]
                and rg.angle_deg(R0, R1) <= c["arrive_deg"])

    def _plan(self, arm, legs):
        """legs: [(name, pinch, R_tool)] reached one after the other from the current pose. Every waypoint of every leg
        is checked (the other arm standing still) before anything moves. A leg already within the arrival tolerance of
        its start has no waypoints. Returns ([(name, waypoints)], None) or (None, refusal)."""
        p, R = self.tool(arm)
        op, oR = self.tool(self.rig.arms[arm]["other"])
        plan = []
        for name, p1, R1 in legs:
            p1 = np.asarray(p1, float)
            wps = [] if self._there(p, R, p1, R1) else self.rig.path(p, R, p1, R1)
            for i, (q, Rq) in enumerate(wps):
                bad = self.rig.violations(arm, q, Rq, op, oR)
                if bad:
                    where = f"the {name}" if i == len(wps) - 1 else f"step {i + 1} of {len(wps)} on the way to the {name}"
                    return None, {"status": "refused", "error": f"{where}: " + "; ".join(bad)}
            plan.append((name, wps))
            p, R = p1, R1
        return plan, None

    def _send(self, arm, name, wps):
        """Send one planned leg step by step; wait for each step to arrive. Sets self._unreach when the arm reported
        no solution / singularity / joint limit (grasp then retries with yaw + 180)."""
        c, A = self.rig.c, self.arms[arm]
        self._unreach = False
        at = "" if name == "target" else f" (to the {name})"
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
                    self._unreach = True
                    return {"status": "not_reached", "error": f"{arm} arm: {UNREACH[st]} at step {i + 1} of {len(wps)}{at}"}
                if time.time() - t0 > c["arrive_timeout_s"]:
                    return {"status": "not_reached", "error": f"{arm} arm did not arrive at step {i + 1} of {len(wps)}{at} "
                                                              f"within {c['arrive_timeout_s']:.0f} s"}
                self.sleep(self.poll_s)
        return {"status": "ok"}

    def _ask_plan(self, arm, what, plan, extra=""):
        p0, _ = self.tool(arm)
        wps = [w for _, leg in plan for w in leg]
        pts = [p0] + [p for p, _ in wps]
        dist = float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))
        y, pt, _ = rg.tool_angles(wps[-1][1]) if wps else rg.tool_angles(self.tool(arm)[1])
        via = [n for n, leg in plan[:-1] if leg]
        end = np.round(wps[-1][0], 3).tolist() if wps else np.round(p0, 3).tolist()
        return self._ask(f"{arm} {what}: pinch {np.round(p0, 3).tolist()} -> {end} ({dist * 100:.1f} cm, {len(wps)} steps"
                         f"{', via ' + ', '.join(via) if via else ''}), yaw {y:.0f} pitch {pt:.0f}{extra}")

    def _go(self, arm, legs, what):
        """Plan + check all legs, one operator question, then send them in order."""
        plan, no = self._plan(arm, legs)
        if no:
            return no
        if not any(leg for _, leg in plan):
            c = self.rig.c
            return {"status": "ok", "note": f"already there (within {c['arrive_mm']:.0f} mm and {c['arrive_deg']:.0f} deg): "
                                            f"nothing sent"}
        no = self._ask_plan(arm, what, plan)
        if no:
            return no
        for name, wps in plan:
            o = self._send(arm, name, wps)
            if o["status"] != "ok":
                return o
        out = {"status": "ok"}
        if len(legs) > 1 and plan[0][0].startswith("transit"):
            out["note"] = f"holding: crossed at the transit height z {self.rig.transit_z(arm):.2f} m"
        return out

    def _move(self, arm, p1, R1, what):
        return self._go(arm, [("target", p1, R1)], what)

    def _legs_to(self, arm, p1, R1):
        """FR3 _rise_for_transit: while holding something, a move of more than transit_sideways_m sideways first rises
        straight up to the transit height (keeping the orientation), crosses at that height, then descends."""
        p0, R0 = self.tool(arm)
        p1 = np.asarray(p1, float)
        if self.holding[arm] is not True or np.linalg.norm(p1[:2] - p0[:2]) <= self.rig.c["transit_sideways_m"] + 1e-9:
            return [("target", p1, R1)]
        tz = self.rig.transit_z(arm)
        legs = []
        if p0[2] < tz - 1e-9:
            legs.append(("transit height above the start", np.array([p0[0], p0[1], tz]), R0))
        if p1[2] < tz - 1e-9:
            legs.append(("transit point above the target", np.array([p1[0], p1[1], tz]), R1))
        legs.append(("target", p1, R1))
        return legs

    def _R_from(self, arm, yaw_deg, pitch_deg):
        _, R0 = self.tool(arm)
        if yaw_deg is None and pitch_deg is None:
            return R0
        y0, p0, _ = rg.tool_angles(R0)
        return rg.tool_R(y0 if yaw_deg is None else float(yaw_deg), p0 if pitch_deg is None else float(pitch_deg), 0.0)

    # ------------------------------------------------------------------ commands
    def cmd_goto(self, arm, x, y, z, yaw_deg=None, pitch_deg=None):
        arm = self._arm(arm)
        R1 = self._R_from(arm, yaw_deg, pitch_deg)
        return self._go(arm, self._legs_to(arm, [x, y, z], R1), "goto")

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

    def cmd_look_at(self, arm, x, y, z):
        """FR3 cmd_look_at: hover 25 cm above the point looking straight down (yaw 0); capped at the arm's box top."""
        arm = self._arm(arm)
        top = float(self.rig.arms[arm]["box"][2][1])
        hz = min(float(z) + LOOK_AT_M, top)
        if hz < float(z) + LIFT_M - 1e-9:
            return {"status": "refused", "error": f"z {z:.3f} is too high to look at from above: the {arm} arm's box ends "
                                                  f"at z {top:.2f}"}
        return self._go(arm, self._legs_to(arm, [x, y, hz], rg.tool_R(0.0, 90.0)), "look_at")

    def _grip(self, arm, width, what, ask=True):
        no = self._ask(f"{arm} {what}: jaws to {width * 100:.1f} cm") if ask else None
        if no:
            return None, no
        self.arms[arm].set_gripper(width, self.rig.c["grip_force_n"])
        self.sleep(self.rig.c["gripper_wait_s"])
        return self.arms[arm].gripper_width(), None

    def _closed(self, arm, w):
        """Holding check after closing (jaw gap): returns the status."""
        if w is None:
            self.holding[arm] = None
            return "ok"
        self.holding[arm] = bool(w > self.rig.c["holding_min_m"])
        return "ok" if self.holding[arm] else "grasp_failed"

    def cmd_deproject(self, arm, u, v):
        """FR3 cmd_deproject on the wrist stereo depth; reads the snapshot taken with the last pictures, moves nothing."""
        if self.depth is None:
            return {"status": "no_depth", "error": "depth is not set up on this run: estimate from the pictures"}
        return self.depth.deproject(arm, u, v)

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
        st = self._closed(arm, w)
        return {"status": st, "note": "gripper width unknown (no feedback)"} if w is None else {"status": st}

    def _grasp_legs(self, p, yaw, pitch):
        R1 = rg.tool_R(yaw, pitch)
        d = R1[:, 0]                                   # approach direction (where the fingers point)
        return [("pre-grasp point", p - APPROACH_M * d, R1), ("grasp point", p, R1),
                ("lift point", p + np.array([0.0, 0.0, LIFT_M]), R1)]

    @staticmethod
    def _flip(yaw):
        return (yaw + 180.0 + 180.0) % 360.0 - 180.0   # yaw + 180, back in [-180, 180)

    def cmd_grasp(self, arm, x, y, z, yaw_deg=None, pitch_deg=90.0):
        """FR3 cmd_grasp: open, pre-grasp 10 cm back along the approach, approach, close, check the jaws, lift 10 cm.
        A top-down grasp that is refused (or that the arm reports unreachable on the way to the pre-grasp point) is
        retried once with yaw + 180. The gripper opens only after the whole sequence passed the safety check."""
        arm = self._arm(arm)
        if self.holding[arm] is True:
            return {"status": "error", "error": f"the {arm} arm already holds something: place it (or open_gripper) first"}
        pitch = float(pitch_deg)
        if pitch > 90.0 + 1e-9:
            return {"status": "error", "error": "pitch_deg must be at most 90"}
        yaw = rg.tool_angles(self.tool(arm)[1])[0] if yaw_deg is None else float(yaw_deg)
        yaw_asked = yaw
        p = np.array([x, y, z], float)
        can_flip = pitch > FLIP_MIN_PITCH
        plan, first = self._plan(arm, self._grasp_legs(p, yaw, pitch))
        note = None
        if first and can_flip:
            plan, _ = self._plan(arm, self._grasp_legs(p, self._flip(yaw), pitch))
            if plan is not None:
                yaw, can_flip = self._flip(yaw), False
                note = f"yaw {yaw_asked:.0f} was refused ({first['error']}); grasped with yaw {yaw:.0f} (+180, the jaws are symmetric)"
            else:
                first["error"] += " (yaw + 180 refused too)"
        if plan is None:
            return first
        mx = self.rig.c["gripper_open_m"]
        no = self._ask_plan(arm, "grasp", plan, extra=f", open to {mx * 100:.1f} cm first, close at the grasp point, lift")
        if no:
            return no
        self._grip(arm, mx, "grasp open", ask=False)
        self.holding[arm] = False
        o = self._send(arm, *plan[0])
        if o["status"] == "not_reached" and self._unreach and can_flip:
            # FR3 _move: the same top-down grasp turned 180 deg may fit the wrist's joint limits
            plan2, no2 = self._plan(arm, self._grasp_legs(p, self._flip(yaw), pitch))
            if plan2 is None:
                o["error"] += f"; yaw + 180 refused: {no2['error']}"
                return o
            no = self._ask_plan(arm, "grasp (retry with yaw + 180)", plan2, extra=", close, lift")
            if no:
                return no
            plan, yaw = plan2, self._flip(yaw)
            note = f"{o['error']}; retried with yaw {yaw:.0f} (+180, the jaws are symmetric)"
            o = self._send(arm, *plan[0])
        if o["status"] != "ok":
            return o
        o = self._send(arm, *plan[1])
        if o["status"] != "ok":
            return o
        w, _ = self._grip(arm, 0.0, "grasp close", ask=False)
        st = self._closed(arm, w)
        o = self._send(arm, *plan[2])                 # FR3 lifts after a failed grasp too
        if o["status"] != "ok":
            return o
        out = {"status": st}
        if w is None:
            out["note"] = "gripper width unknown (no feedback)"
        if note:
            out["note"] = (out.get("note", "") + "; " if "note" in out else "") + note
        return out

    def cmd_place(self, arm, x, y, z, yaw_deg=None, pitch_deg=None):
        """FR3 cmd_place: rise to the transit height if holding, go 10 cm above the point (at least the transit height
        if holding), lower to it, open, rise 10 cm. All legs, and the rise after opening, are checked first."""
        arm = self._arm(arm)
        p0, R0 = self.tool(arm)
        R1 = self._R_from(arm, yaw_deg, pitch_deg)
        p = np.array([x, y, z], float)
        hold = self.holding[arm] is True
        tz = self.rig.transit_z(arm)
        legs = []
        if hold and p0[2] < tz - 1e-9:
            legs.append(("transit height above the start", np.array([p0[0], p0[1], tz]), R0))
        above = max(p[2] + LIFT_M, tz) if hold else p[2] + LIFT_M
        legs += [("point above the target", np.array([p[0], p[1], above]), R1), ("target", p, R1),
                 ("rise point", p + np.array([0.0, 0.0, LIFT_M]), R1)]
        plan, no = self._plan(arm, legs)
        if no:
            return no
        mx = self.rig.c["gripper_open_m"]
        no = self._ask_plan(arm, "place", plan[:-1], extra=f", open to {mx * 100:.1f} cm, rise {LIFT_M * 100:.0f} cm")
        if no:
            return no
        for name, wps in plan[:-1]:
            o = self._send(arm, name, wps)
            if o["status"] != "ok":
                return o
        self._grip(arm, mx, "place open", ask=False)
        self.holding[arm] = False
        o = self._send(arm, *plan[-1])
        if o["status"] != "ok":
            return o
        return {"status": "ok"} if hold else {"status": "ok", "note": "obs.json did not say this arm held something"}

    def cmd_home(self, arm):
        arm = self._arm(arm)
        p, R = self.start[arm]
        return self._go(arm, self._legs_to(arm, p, R), "home")
