#!/usr/bin/env python3
"""Leader-follower teleoperation: move the RIGHT Piper X by hand, the LEFT Piper X copies it. THE LEFT ARM MOVES.

  .venv/bin/python leader_follower/teleop.py --leader can_right --follower can_left
  .venv/bin/python leader_follower/teleop.py --fake          # no hardware: simulated leader and follower

Before: the right arm must be in leader mode (`leader_follower/leader_mode.py set --can can_right`, once).
Order: checks (nothing moves) -> Enter: enable the follower -> Enter: SYNC (follower creeps to the leader's pose at
--sync-vel deg/s while you hold the leader still) -> TRACK (follower follows at up to --track-vel deg/s).
Stops sending (the follower holds its last target, motors stay enabled) on: Ctrl+C, leader frames lost for
--lost-abort-s, a leader jump > --jump-deg in one tick, follower arm_status != 0, a motor driver fault, or a follower
tracking error > --max-err-deg for --max-err-s. Never disables a motor. Opens no camera.
NO table or collision checks: clear both arms' space and keep the e-stop in hand.
"""
import argparse
import csv
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lf  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


class Stop(Exception):
    """Teleop stops sending; the follower holds its last target."""


def ask(text):
    if input(f"\n{text}\n  Enter = go, q = quit: ").strip().lower().startswith("q"):
        raise Stop("quit at the prompt")


def check_follower(f):
    s = f.status()
    if s is None:
        raise Stop(f"follower {f.channel}: no status feedback (0x2A1)")
    if s != 0:
        raise Stop(f"follower {f.channel} arm_status {s} ({lf.ARM_STATUS.get(s, '?')})")
    bad = f.motor_faults()
    if bad:
        raise Stop(f"follower {f.channel} motor fault {bad}: find the cause before re-enabling")


def wait_leader(leader, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        q = leader.joints()
        if q is not None:
            return q
        time.sleep(0.02)
    mode = leader.ctrl_mode()
    raise Stop(f"leader {leader.channel}: no leader joint frames (0x155-0x157) in {timeout:.0f} s; ctrl_mode "
               f"{mode} ({lf.CTRL_MODE.get(mode, 'no 0x2A1 feedback')}). Put it in leader mode: "
               f"leader_follower/leader_mode.py set --can {leader.channel} (power-cycle it if that does not show)")


def wait_follower_joints(f, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        q = f.feedback_joints()
        if q is not None:
            return q
        time.sleep(0.02)
    raise Stop(f"follower {f.channel}: no joint feedback (0x2A5-0x2A7) in {timeout:.0f} s (powered? CAN 1 Mbit/s?)")


def run(leader, follower, a, log_path=None, out=sys.stderr, max_s=None):
    """The control loop. Returns the reason it stopped. Raises nothing for normal stops (they are returned)."""
    dt = 1.0 / a.hz
    q_f = wait_follower_joints(follower)
    cmd = lf.clamp(q_f)                            # start from where the follower IS: no jump on the first tick
    prev_goal, synced = None, False
    lost_since, err_since = None, None
    last_w, last_w_t, grip_src = None, 0.0, "none"
    n_sent, t0, next_t, last_print, last_check = 0, time.monotonic(), time.monotonic(), 0.0, 0.0
    hz_n, hz_t0, hz = 0, time.monotonic(), 0.0
    w_cmd = w_lead = None
    logf = writer = None
    if log_path:
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        logf = open(log_path, "w", newline="")
        writer = csv.writer(logf)
        writer.writerow(["t_s", "state"] + [f"lead_j{i}" for i in range(1, 7)] + [f"cmd_j{i}" for i in range(1, 7)]
                        + [f"fol_j{i}" for i in range(1, 7)] + ["lead_grip_m", "cmd_grip_m"])
    reason = "?"
    try:
        while True:
            now = time.monotonic()
            if max_s is not None and now - t0 > max_s:
                reason = "time limit"
                break
            q_l = leader.joints(max_age=a.lost_hold_s)
            if q_l is None:                          # leader frames late: hold (send nothing), then give up
                lost_since = lost_since or now
                if now - lost_since > a.lost_abort_s:
                    raise Stop(f"leader frames lost for {a.lost_abort_s:.1f} s")
                state = "HOLD (leader lost)"
            else:
                lost_since = None
                goal = lf.clamp(lf.map_joints(q_l, a.mirror))
                if prev_goal is not None and np.rad2deg(np.abs(goal - prev_goal).max()) > a.jump_deg:
                    raise Stop(f"leader jumped {np.rad2deg(np.abs(goal - prev_goal).max()):.1f} deg in one tick "
                               f"(> {a.jump_deg}): {lf.deg(prev_goal)} -> {lf.deg(goal)}")
                prev_goal = goal
                vel = a.track_vel if synced else a.sync_vel
                cmd = lf.rate_limit(cmd, goal, np.deg2rad(vel) * dt)
                if not synced and np.rad2deg(np.abs(goal - cmd).max()) < a.sync_tol:
                    synced = True
                    out.write(f"\r\033[K  SYNCED at {lf.deg(cmd)}: tracking at up to {a.track_vel:.0f} deg/s\n")
                follower.move_joints(cmd)
                n_sent += 1
                hz_n += 1
                state = "TRACK" if synced else "SYNC"
                if synced and not a.no_gripper:     # gripper only after sync, so it never snaps during the creep
                    g = leader.gripper()
                    if g is not None:
                        w_lead, grip_src = g
                        w_cmd = float(np.clip(w_lead * a.grip_scale, 0.0, a.grip_max))
                        if last_w is None or abs(w_cmd - last_w) > 0.0005 or now - last_w_t > 0.2:
                            follower.set_gripper(w_cmd, a.grip_force)
                            last_w, last_w_t = w_cmd, now
            q_f = follower.feedback_joints()
            if now - last_check > 0.1:                # status + driver faults at 10 Hz
                last_check = now
                check_follower(follower)
                if q_f is None:
                    raise Stop(f"follower {follower.channel} joint feedback lost")
                err = np.rad2deg(np.abs(q_f - cmd).max())
                if synced and err > a.max_err_deg:
                    err_since = err_since or now
                    if now - err_since > a.max_err_s:
                        raise Stop(f"follower {err:.1f} deg off its target for {a.max_err_s:.1f} s "
                                   f"(blocked or too slow): follower {lf.deg(q_f)}, target {lf.deg(cmd)}")
                else:
                    err_since = None
            if writer:
                writer.writerow([f"{now - t0:.4f}", state]
                                + ([f"{v:.5f}" for v in q_l] if q_l is not None else [""] * 6)
                                + [f"{v:.5f}" for v in cmd]
                                + ([f"{v:.5f}" for v in q_f] if q_f is not None else [""] * 6)
                                + [f"{w_lead:.5f}" if w_lead is not None else "", f"{w_cmd:.5f}" if w_cmd is not None else ""])
            if now - hz_t0 >= 1.0:
                hz, hz_n, hz_t0 = hz_n / (now - hz_t0), 0, now
            if now - last_print > 0.2:
                last_print = now
                err_s = f"{np.rad2deg(np.abs(q_f - cmd).max()):5.1f}" if q_f is not None else "  ?  "
                gap = f"{np.rad2deg(np.abs(prev_goal - cmd).max()):5.1f}" if prev_goal is not None else "  ?  "
                grip = f"{w_cmd * 1000:5.1f} mm ({grip_src})" if w_cmd is not None else "-"
                el = time.strftime("%H:%M:%S", time.gmtime(now - t0))
                ls = leader.status() if hasattr(leader, "status") else 0
                lwarn = f" | LEADER arm_status {ls} ({lf.ARM_STATUS.get(ls, '?')})" if ls not in (0, None) else ""
                out.write(f"\r\033[K  {state:<18} {el} | {hz:5.1f} Hz | leader-to-target {gap} deg | "
                          f"follower err {err_s} deg | gripper {grip} | sent {n_sent}{lwarn}")
                out.flush()
            next_t += dt
            time.sleep(max(0.0, next_t - time.monotonic()))
            if next_t < time.monotonic() - 0.5:       # fell far behind (e.g. a slow print): do not burst-catch-up
                next_t = time.monotonic()
    except Stop as e:
        reason = f"STOP: {e}"
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    finally:
        if logf:
            logf.close()
        out.write("\n")
    return reason


# ----------------------------------------------------------------------------------------------- fake hardware
class FakeLeader:
    """A leader that a test (or --fake) moves by setting .q / .w; stale when .alive is False."""

    channel = "fake_leader"

    def __init__(self, q=None):
        self.q = np.deg2rad([0, 20, -30, 0, 10, 0]) if q is None else np.asarray(q, float)
        self.w, self.alive = 0.03, True

    def joints(self, max_age=0.1):
        return self.q.copy() if self.alive else None

    def gripper(self, max_age=0.3):
        return (self.w, "fake") if self.alive else None

    def ctrl_mode(self):
        return 6

    def close(self):
        pass


class FakeFollower:
    """First-order follower: moves toward the last command at up to vmax deg/s."""

    channel = "fake_follower"

    def __init__(self, q=None, vmax=120.0):
        self.q = np.zeros(6) if q is None else np.asarray(q, float)
        self.cmd, self.vmax, self.t = self.q.copy(), vmax, time.monotonic()
        self.fault, self.faults, self.sent, self.grip, self.enabled = 0, {}, 0, None, False

    def _advance(self):
        now = time.monotonic()
        self.q = lf.rate_limit(self.q, self.cmd, np.deg2rad(self.vmax) * (now - self.t))
        self.t = now

    def feedback_joints(self, max_age=0.5):
        self._advance()
        return self.q.copy()

    def status(self):
        return self.fault

    def motor_faults(self):
        return self.faults

    def enable(self, speed):
        self.enabled = True

    def move_joints(self, q):
        self._advance()
        self.cmd = lf.clamp(q)
        self.sent += 1

    def set_gripper(self, w, force):
        self.grip = w

    def close(self):
        pass


# ----------------------------------------------------------------------------------------------- main
def parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--leader", default="can_right", help="CAN interface of the RIGHT arm (leader)")
    ap.add_argument("--follower", default="can_left", help="CAN interface of the LEFT arm (follower)")
    ap.add_argument("--fake", action="store_true", help="simulated arms, no CAN")
    ap.add_argument("--mirror", action="store_true",
                    help="mirror J1, J4, J6 instead of copying (arms then move TOWARD each other: check clearance)")
    ap.add_argument("--speed", type=int, default=30, help="follower speed percent for MOVE J (1-100, default 30)")
    ap.add_argument("--hz", type=float, default=100.0, help="control rate (default 100)")
    ap.add_argument("--sync-vel", type=float, default=10.0, help="deg/s while creeping to the leader (default 10)")
    ap.add_argument("--sync-tol", type=float, default=2.0, help="deg: synced when within this (default 2)")
    ap.add_argument("--track-vel", type=float, default=90.0, help="deg/s cap on the target while tracking (default 90)")
    ap.add_argument("--jump-deg", type=float, default=15.0, help="stop if the leader jumps more in one tick (15)")
    ap.add_argument("--lost-hold-s", type=float, default=0.1, help="leader frame older than this: hold (0.1)")
    ap.add_argument("--lost-abort-s", type=float, default=1.0, help="leader lost this long: stop (1.0)")
    ap.add_argument("--max-err-deg", type=float, default=30.0, help="follower error that counts as blocked (30)")
    ap.add_argument("--max-err-s", type=float, default=1.5, help="...for this long: stop (1.5)")
    ap.add_argument("--no-gripper", action="store_true", help="do not move the follower gripper")
    ap.add_argument("--grip-scale", type=float, default=1.0, help="follower width = leader width x this (1.0)")
    ap.add_argument("--grip-max", type=float, default=0.07, help="follower gripper width cap, m (0.07)")
    ap.add_argument("--grip-force", type=float, default=1.0, help="follower gripper force, N (1.0)")
    ap.add_argument("--no-log", action="store_true", help="do not write leader_follower/runs/<time>/teleop.csv")
    ap.add_argument("--yes", action="store_true", help=argparse.SUPPRESS)   # tests: skip Enter prompts (fake only)
    ap.add_argument("--max-s", type=float, default=None, help=argparse.SUPPRESS)
    return ap


def validate(ap, a):
    if not 1 <= a.speed <= 100:
        ap.error("--speed must be 1..100")
    if not 10 <= a.hz <= 500:
        ap.error("--hz must be 10..500")
    if not 0 < a.sync_vel <= 30:
        ap.error("--sync-vel must be in (0, 30] deg/s")
    if not 0 < a.track_vel <= 180:
        ap.error("--track-vel must be in (0, 180] deg/s")
    if not 0 <= a.grip_max <= 0.1 or a.grip_scale <= 0 or a.grip_force < 0:
        ap.error("gripper: 0 <= --grip-max <= 0.1 m, --grip-scale > 0, --grip-force >= 0")
    if a.yes and not a.fake:
        ap.error("--yes only with --fake")
    if not a.fake and a.leader == a.follower:
        ap.error("--leader and --follower must be different interfaces")


def main(argv=None):
    ap = parser()
    a = ap.parse_args(argv)
    validate(ap, a)
    leader = follower = None
    try:
        if a.fake:
            leader, follower = FakeLeader(), FakeFollower(q=np.deg2rad([0, 5, -5, 0, 0, 0]))
        else:
            leader, follower = lf.Leader(a.leader), lf.Follower(a.follower)
        print(f"leader (right) {leader.channel}  ->  follower (left) {follower.channel}  | "
              f"{'MIRROR J1,J4,J6' if a.mirror else 'copy joints'} | speed {a.speed}% | {a.hz:.0f} Hz")
        q_l = wait_leader(leader)
        q_f = wait_follower_joints(follower)
        mode = leader.ctrl_mode()
        print(f"  leader   ctrl_mode {mode} ({lf.CTRL_MODE.get(mode, 'no 0x2A1 feedback')}), joints {lf.deg(q_l)}")
        print(f"  follower ctrl_mode {follower.ctrl_mode() if hasattr(follower, 'ctrl_mode') else '-'}, "
              f"arm_status {follower.status()}, joints {lf.deg(q_f)}")
        goal = lf.clamp(lf.map_joints(q_l, a.mirror))
        far = np.rad2deg(np.abs(goal - q_f).max())
        print(f"  follower target {lf.deg(goal)}: farthest joint {far:.1f} deg away -> SYNC takes about "
              f"{far / a.sync_vel:.0f} s at {a.sync_vel:.0f} deg/s")
        check_follower(follower)
        if mode == 1:
            print("  WARNING: the leader reports CAN control mode, not leader mode; its frames may be our own echo.")
        if not a.yes:
            ask(f"ENABLE the follower {follower.channel} at {a.speed}% (hold the e-stop; it may twitch)")
        follower.enable(a.speed)
        time.sleep(1.0)
        check_follower(follower)
        if not a.yes:
            ask("START: hold the leader STILL until 'SYNCED' prints, then move it slowly. Ctrl+C stops sending.")
        log = None if a.no_log else os.path.join(HERE, "runs", time.strftime("%Y%m%d_%H%M%S"), "teleop.csv")
        reason = run(leader, follower, a, log_path=log, max_s=a.max_s)
        print(f"{reason}. Follower holds its last target, motors stay enabled.")
        if log:
            print(f"log: {log}")
        return 0 if reason in ("Ctrl+C", "time limit") else 1
    except Stop as e:
        print(f"\nSTOP: {e}. Nothing more sent; motors that were enabled stay enabled and hold.")
        return 1
    except KeyboardInterrupt:
        print("\nCtrl+C: nothing more sent; motors that were enabled stay enabled and hold.")
        return 1
    finally:
        for arm in (leader, follower):
            if arm is not None:
                arm.close()


if __name__ == "__main__":
    sys.exit(main())
