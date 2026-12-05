#!/usr/bin/env python3
"""Tests for leader_follower/ without hardware: pure math, the real SDK on python-can virtual buses, and the control
loop against simulated arms. Run: .venv/bin/python leader_follower/test_lf.py  (prints N/N test groups passed)."""
import csv
import glob
import io
import os
import struct
import sys
import tempfile
import threading
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lf  # noqa: E402
import teleop  # noqa: E402

D = np.deg2rad


def args(**kw):
    a = teleop.parser().parse_args(["--fake", "--yes", "--no-log"])
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def frame(i, data):
    import can
    return can.Message(arbitration_id=i, data=data, is_extended_id=False)


def joint_frames(base, q_deg):
    m = [round(v * 1000) for v in q_deg]
    return [frame(base, struct.pack(">ii", m[0], m[1])), frame(base + 1, struct.pack(">ii", m[2], m[3])),
            frame(base + 2, struct.pack(">ii", m[4], m[5]))]


class Feeder:
    """Sends frames on a virtual bus at a fixed rate from a thread, like a powered arm does."""

    def __init__(self, channel, make, hz=200):
        import can
        self.bus, self.make, self.hz = can.Bus(interface="virtual", channel=channel), make, hz
        self.on, self.stop = True, threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while not self.stop.is_set():
            if self.on:
                for f in self.make():
                    self.bus.send(f)
            time.sleep(1.0 / self.hz)

    def close(self):
        self.stop.set()
        self.th.join(1)
        self.bus.shutdown()


# ----------------------------------------------------------------------------------------------- tests
def t_math():
    q = D([10, 20, -30, 40, 50, 60])
    assert np.allclose(lf.map_joints(q), q)
    assert np.allclose(np.rad2deg(lf.map_joints(q, mirror=True)), [-10, 20, -30, -40, 50, -60])
    c = np.rad2deg(lf.clamp(D([-200, -5, 10, 95, -95, 175])))
    assert np.allclose(c, [-150, 0, 0, 89, -89, 170]), c
    lim = np.rad2deg(lf.LIMITS_RAD)
    assert np.allclose(lim, [[-150, 150], [0, 180], [-170, 0], [-89, 89], [-89, 89], [-170, 170]]), lim
    # mirroring a clamped pose stays inside the limits (J1/J4/J6 limits are symmetric)
    assert np.allclose(lf.clamp(lf.map_joints(lf.clamp(D([140, 90, -90, 80, 80, 160])), True)),
                       lf.map_joints(lf.clamp(D([140, 90, -90, 80, 80, 160])), True))
    r = lf.rate_limit(np.zeros(6), D([10, -10, 0.5, 0, 0, 0]), D(1.0))
    assert np.allclose(np.rad2deg(r), [1, -1, 0.5, 0, 0, 0]), r


def t_leader_frames():
    """Leader.joints: never a partial pose, goes None when the frames stop; gripper from 0x159; ctrl_mode from 0x2A1."""
    import can
    tx = can.Bus(interface="virtual", channel="lf_t_leader")
    ld = lf.Leader("lf_t_leader", "virtual")

    def burst(fs, n=5):
        for _ in range(n):
            for f in fs:
                tx.send(f)
            time.sleep(0.005)
    try:
        burst(joint_frames(0x155, [10, 20, -30, 40, 50, 60])[:2])          # 0x155, 0x156 only
        assert ld.joints() is None, ld.joints()
        burst(joint_frames(0x155, [10, 20, -30, 40, 50, 60]))
        assert np.allclose(np.rad2deg(ld.joints()), [10, 20, -30, 40, 50, 60]), ld.joints()
        time.sleep(0.15)
        assert ld.joints(max_age=0.1) is None                              # stale -> None
        assert ld.joints(max_age=1.0) is not None
        burst([frame(0x159, struct.pack(">ihBB", 42000, 1000, 1, 0)), frame(0x2A1, bytes([6, 0, 1, 0, 0, 0, 0, 0]))])
        w, src = ld.gripper()
        assert abs(w - 0.042) < 1e-9 and src == "0x159", (w, src)
        assert ld.ctrl_mode() == 6 and ld.status() == 0
        time.sleep(0.4)
        burst([frame(0x2A8, struct.pack(">ihBB", 25000, 500, 0, 0))])      # 0x159 stale: fall back to 0x2A8
        w, src = ld.gripper()
        assert abs(w - 0.025) < 1e-9 and src == "0x2A8", (w, src)
    finally:
        ld.close()
        tx.shutdown()


def t_follower_sends():
    """Follower.move_joints puts CLAMPED MOVE J targets on the bus (0x155-0x157), gripper on 0x159; no 0x471."""
    import can
    rx = can.Bus(interface="virtual", channel="lf_t_fol")
    fo = lf.Follower("lf_t_fol", "virtual")
    try:
        fo.move_joints(D([10, -5, -30, 100, 0, 0]))                        # J2 -5 -> 0, J4 100 -> 89
        fo.set_gripper(0.03, 1.0)
        got, t0 = {}, time.time()
        while time.time() - t0 < 0.5:
            m = rx.recv(0.05)
            if m is not None:
                got[m.arbitration_id] = bytes(m.data)
        assert {0x151, 0x155, 0x156, 0x157, 0x159} <= set(got), sorted(hex(i) for i in got)
        assert 0x471 not in got, "an enable/disable frame was sent"
        j = struct.unpack(">ii", got[0x155]) + struct.unpack(">ii", got[0x156]) + struct.unpack(">ii", got[0x157])
        assert list(j) == [10000, 0, -30000, 89000, 0, 0], j
        assert struct.unpack(">ihBB", got[0x159])[:3] == (30000, 1000, 1), got[0x159]
    finally:
        fo.close()
        rx.shutdown()


def t_sync_then_track():
    """SYNC creeps at sync_vel, then TRACK follows a moving leader; gripper only after sync; csv log is complete."""
    ld = teleop.FakeLeader(q=D([30, 40, -40, 10, 20, 30]))
    fo = teleop.FakeFollower(q=np.zeros(6), vmax=200)
    with tempfile.TemporaryDirectory() as d:
        log = os.path.join(d, "x", "teleop.csv")
        a = args(sync_vel=30.0)                 # 40 deg at 30 deg/s: ~1.4 s of SYNC
        mover = threading.Timer(2.2, lambda: setattr(ld, "q", ld.q + D([5, 0, 0, 0, 0, -5])))
        mover.start()
        reason = teleop.run(ld, fo, a, log_path=log, out=io.StringIO(), max_s=3.2)
        rows = list(csv.DictReader(open(log)))
    assert reason == "time limit", reason
    assert np.allclose(fo.q, D([35, 40, -40, 10, 20, 25]), atol=D(1.0)), np.rad2deg(fo.q)
    assert fo.grip is not None and abs(fo.grip - 0.03) < 1e-9, fo.grip
    states = [r["state"] for r in rows]
    assert states[0] == "SYNC" and states[-1] == "TRACK" and "SYNC" not in states[states.index("TRACK"):], set(states)
    sync = [r for r in rows if r["state"] == "SYNC"]
    t = np.array([float(r["t_s"]) for r in sync])
    c = np.array([[float(r[f"cmd_j{i}"]) for i in range(1, 7)] for r in sync])
    vel = np.rad2deg(np.abs(c[-1] - c[0]).max()) / (t[-1] - t[0])
    assert 1.0 < t[-1] - t[0] < 2.2 and vel <= 30.0 * 1.05, (t[-1] - t[0], vel)
    steps = np.rad2deg(np.abs(np.diff(c, axis=0)).max(axis=1))
    assert steps.max() <= 30.0 / 100 + 0.002, steps.max()     # <= sync_vel * dt per tick (csv keeps 1e-5 rad)
    assert all(r["cmd_grip_m"] == "" for r in sync)                     # gripper waits for sync


def t_stops():
    """Every stop condition stops sending and says why."""
    out = io.StringIO()
    # leader lost
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6))
    threading.Timer(0.3, lambda: setattr(ld, "alive", False)).start()
    r = teleop.run(ld, fo, args(lost_abort_s=0.3), out=out, max_s=3)
    assert "leader frames lost" in r, r
    n = fo.sent
    time.sleep(0.1)
    assert fo.sent == n
    # leader jump
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6))
    threading.Timer(0.3, lambda: setattr(ld, "q", D([20, 0, 0, 0, 0, 0]))).start()
    r = teleop.run(ld, fo, args(), out=out, max_s=3)
    assert "leader jumped 20.0 deg" in r, r
    assert np.rad2deg(np.abs(fo.cmd).max()) < 1.0, fo.cmd                 # the jump was never commanded
    # follower arm_status
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6))
    threading.Timer(0.3, lambda: setattr(fo, "fault", 7)).start()
    r = teleop.run(ld, fo, args(), out=out, max_s=3)
    assert "arm_status 7 (collision)" in r, r
    # motor driver fault while arm_status reads 0 (TODO F3)
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6))
    threading.Timer(0.3, lambda: setattr(fo, "faults", {2: ["stall_status"]})).start()
    r = teleop.run(ld, fo, args(), out=out, max_s=3)
    assert "motor fault {2: ['stall_status']}" in r, r
    # blocked follower: commanded but not moving
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6), vmax=0.0)
    threading.Timer(0.2, lambda: setattr(ld, "q", D([0, 0, 0, 0, 0, 10]))).start()
    def walk():
        for k in range(1, 60):                         # leader moves 0.5 deg per 10 ms: no jump, the target runs away
            ld.q = D([0, 0, 0, 0, 0, 10 + 0.5 * k])
            time.sleep(0.01)
    threading.Timer(0.25, walk).start()
    r = teleop.run(ld, fo, args(max_err_deg=20.0, max_err_s=0.3, jump_deg=15.0), out=out, max_s=4)
    assert "off its target" in r, r


def t_leader_hold_then_resume():
    """A short leader dropout holds (no commands) and resumes without a stop."""
    ld, fo = teleop.FakeLeader(q=np.zeros(6)), teleop.FakeFollower(q=np.zeros(6))
    counts = {}
    threading.Timer(0.3, lambda: (setattr(ld, "alive", False), counts.__setitem__("a", fo.sent))).start()
    threading.Timer(0.6, lambda: (counts.__setitem__("b", fo.sent), setattr(ld, "alive", True))).start()
    r = teleop.run(ld, fo, args(lost_abort_s=1.0), out=io.StringIO(), max_s=1.0)
    assert r == "time limit", r
    assert counts["b"] - counts["a"] <= 1, counts                         # nothing sent while the leader was gone
    assert fo.sent > counts["b"] + 20, (fo.sent, counts)


def t_end_to_end_virtual():
    """Real Leader + Follower classes on virtual CAN: a simulated right arm transmits leader frames, a simulated left
    arm executes MOVE J frames and reports feedback. The follower ends at the leader's pose; nothing is sent to the
    leader bus."""
    import can
    lead_q = [15.0, 30.0, -45.0, 5.0, 20.0, -10.0]
    ld_feed = Feeder("lf_e2e_L", lambda: joint_frames(0x155, lead_q) + [frame(0x2A1, bytes([6, 0, 1, 0, 0, 0, 0, 0]))])
    state = {"q": np.zeros(6), "target": np.zeros(6)}

    def follower_frames():
        q = state["q"] = lf.rate_limit(state["q"], state["target"], 1.0 / 200 * 60.0)   # 60 deg/s
        return (joint_frames(0x2A5, list(q)) + [frame(0x2A1, bytes([1, 0, 1, 0, 0, 0, 0, 0]))]
                + [frame(0x260 + j, bytes([0, 200, 0, 25, 25, 0x40, 0, 0])) for j in range(1, 7)])
    fo_feed = Feeder("lf_e2e_F", follower_frames)
    spy_l = can.Bus(interface="virtual", channel="lf_e2e_L")

    def sim():                                         # the follower's controller: read MOVE J targets
        bus, parts = can.Bus(interface="virtual", channel="lf_e2e_F"), {}
        while not stop.is_set():
            m = bus.recv(0.05)
            if m is not None and m.arbitration_id in (0x155, 0x156, 0x157):
                parts[m.arbitration_id] = [v / 1000 for v in struct.unpack(">ii", bytes(m.data))]
                if len(parts) == 3:
                    state["target"] = np.array(parts[0x155] + parts[0x156] + parts[0x157])
        bus.shutdown()
    stop = threading.Event()
    th = threading.Thread(target=sim, daemon=True)
    th.start()
    ld = lf.Leader("lf_e2e_L", "virtual")
    fo = lf.Follower("lf_e2e_F", "virtual")
    try:
        time.sleep(0.2)
        assert teleop.wait_leader(ld) is not None
        r = teleop.run(ld, fo, args(sync_vel=30.0), out=io.StringIO(), max_s=3.0)
        assert r == "time limit", r
        assert np.allclose(state["q"], lead_q, atol=1.0), (state["q"], lead_q)
        own, t_end = set(), time.time() + 0.5
        while time.time() < t_end:              # bounded drain: the simulated leader never stops sending
            m = spy_l.recv(0.01)
            if m is None:
                break
            own.add(m.arbitration_id)
        assert own <= {0x155, 0x156, 0x157, 0x2A1}, sorted(hex(i) for i in own)   # only the feeder's frames
    finally:
        stop.set()
        th.join(1)
        ld.close()
        fo.close()
        ld_feed.close()
        fo_feed.close()
        spy_l.shutdown()


def t_leader_mode_virtual():
    """leader_mode.py status/set/restore on virtual CAN: set sends 0x470 0xFA, restore 0xFC, status sends nothing."""
    import can
    import leader_mode
    spy = can.Bus(interface="virtual", channel="lf_lm")
    mode = {"leader": False}

    def frames():
        if mode["leader"]:
            return joint_frames(0x155, [0, 10, -10, 0, 0, 0]) + [frame(0x2A1, bytes([6, 0, 1, 0, 0, 0, 0, 0]))]
        return [frame(0x2A1, bytes([1, 0, 1, 0, 0, 0, 0, 0]))] + joint_frames(0x2A5, [0, 10, -10, 0, 0, 0])
    feed = Feeder("lf_lm", frames)

    def sent():                                         # drain what is queued (bounded: the feeder never pauses)
        out, t_end = [], time.time() + 0.3
        while time.time() < t_end:
            m = spy.recv(0.01)
            if m is None:
                break
            if m.arbitration_id not in (0x155, 0x156, 0x157, 0x2A1, 0x2A5, 0x2A6, 0x2A7):
                out.append((m.arbitration_id, bytes(m.data)))
        return out

    def arm_watch():                                    # the simulated arm obeys 0x470
        bus = can.Bus(interface="virtual", channel="lf_lm")
        while not stop.is_set():
            m = bus.recv(0.05)
            if m is not None and m.arbitration_id == 0x470:
                mode["leader"] = m.data[0] == 0xFA
        bus.shutdown()
    stop = threading.Event()
    th = threading.Thread(target=arm_watch, daemon=True)
    th.start()
    so = sys.stdout
    try:
        sys.stdout = io.StringIO()
        sent()
        assert leader_mode.main(["status", "--can", "lf_lm", "--interface", "virtual"]) == 0
        assert sent() == [], "status sent frames"
        assert leader_mode.main(["set", "--can", "lf_lm", "--interface", "virtual", "--yes"]) == 0
        s = sent()
        assert s and all(i == 0x470 and d[0] == 0xFA for i, d in s), s
        assert leader_mode.main(["restore", "--can", "lf_lm", "--interface", "virtual", "--yes"]) == 0
        s = sent()
        assert s and all(i == 0x470 and d[0] == 0xFC for i, d in s), s
        assert not mode["leader"]
    finally:
        sys.stdout = so
        stop.set()
        th.join(1)
        feed.close()
        spy.shutdown()


def t_silent_arm():
    """An arm that sends nothing (as the real right arm did after 0xFA) is reported SILENT: no cached ctrl_mode, and
    `restore` / `set` never print OK for it."""
    import can
    import leader_mode
    tx = can.Bus(interface="virtual", channel="lf_silent")
    for _ in range(5):                                      # one burst of status (ctrl_mode 2), then silence
        tx.send(frame(0x2A1, bytes([2, 0, 1, 0, 0, 0, 0, 0])))
    so, buf = sys.stdout, io.StringIO()
    try:
        sys.stdout = buf
        rc_restore = leader_mode.main(["restore", "--can", "lf_silent", "--interface", "virtual", "--yes"])
        rc_set = leader_mode.main(["set", "--can", "lf_silent", "--interface", "virtual", "--yes"])
    finally:
        sys.stdout = so
        tx.shutdown()
    out = buf.getvalue()
    assert rc_restore == 1 and rc_set == 1, (rc_restore, rc_set, out)
    assert "SILENT" in out and "OK" not in out and "teaching" not in out, out


def t_main_fake():
    """teleop.py --fake end to end through main(), plus argument checks."""
    so, se = sys.stdout, sys.stderr
    try:
        sys.stdout = sys.stderr = io.StringIO()
        assert teleop.main(["--fake", "--yes", "--no-log", "--max-s", "1.5"]) == 0
        for bad in (["--speed", "0"], ["--speed", "101"], ["--track-vel", "500"], ["--sync-vel", "60"],
                    ["--grip-max", "0.5"], ["--yes"], ["--leader", "can1", "--follower", "can1"]):
            try:
                teleop.main(bad)
                raise AssertionError(f"accepted {bad}")
            except SystemExit as e:
                assert e.code == 2, (bad, e.code)
    finally:
        sys.stdout, sys.stderr = so, se


def t_source_rules():
    """No disable() call and no camera access anywhere in this folder (the cameras are in use elsewhere)."""
    for p in glob.glob(os.path.join(HERE, "*.py")):
        if os.path.basename(p) == "test_lf.py":
            continue
        src = open(p).read()
        for bad in (".disable(", "disable_gripper", "cv2", "VideoCapture", "/dev/video", "electronic_emergency_stop"):
            assert bad not in src, f"{os.path.basename(p)} contains {bad}"


TESTS = [t_math, t_leader_frames, t_follower_sends, t_sync_then_track, t_stops, t_leader_hold_then_resume,
         t_end_to_end_virtual, t_leader_mode_virtual, t_silent_arm, t_main_fake, t_source_rules]

if __name__ == "__main__":
    ok, t0 = 0, time.time()
    for i, t in enumerate(TESTS, 1):
        sys.stderr.write(f"\r\033[K[{i}/{len(TESTS)}] {t.__name__} ... ")
        sys.stderr.flush()
        try:
            ts = time.time()
            t()
            ok += 1
            print(f"PASS  {t.__name__} ({time.time() - ts:.1f} s)")
        except Exception:  # noqa: BLE001
            print(f"FAIL  {t.__name__}\n{traceback.format_exc()}")
    print(f"\n{ok}/{len(TESTS)} test groups passed in {time.time() - t0:.1f} s")
    sys.exit(0 if ok == len(TESTS) else 1)
