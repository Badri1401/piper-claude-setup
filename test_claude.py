#!/usr/bin/env python3
"""Offline tests, no robot, no cameras, no API key, no network (< 1 min):

  .venv/bin/python test_claude.py

1. copied modules' own self-checks (rig, hedge, anthropic_client)
2. frames: a goto lands where obs.json then says, for both arms
3. safety: every limit refuses BEFORE anything moves (box, table, wrist height, reach, upward pitch, keep-apart at the
   target and on the way, move_by/rotate_by size); arm faults end the attempt; not_reached on timeout
4. grippers (held / grasp_failed), home, bad arguments, operator skip / stop
5. the loop (run_claude.run) with a scripted Claude: done, three invalid in a row, $ cap, API retry, API failure,
   hedge (the copy wins, the loser is billed), operator stop
6. the real `anthropic` SDK with a mocked HTTP transport, through run_claude.run: request shape (beta endpoint,
   beta header, tools, images, tool_result, output_config, cache_control, fallbacks) and response parsing
7. FR3 macros (grasp, place, look_at): order of the commanded poses, holding by jaw gap, yaw + 180 retry, transit
   height while holding, "already there" no-op, refusals with zero motion, one operator question per macro
8. deproject on synthetic wrist stereo: pixel -> world point through base, flange pose and hand-eye; snapshot in the loop
"""
import json
import runpy
import struct
import sys
import tempfile
import time
import traceback
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import anthropic_client  # noqa: E402
import claude_cli_client  # noqa: E402
import depth_stereo  # noqa: E402
import bimanual as bm_  # noqa: E402
import hw  # noqa: E402
import rig as rg  # noqa: E402
import run_claude as rc  # noqa: E402

RIG = rg.Rig.load(HERE / "rig.example.json")


def make(confirm=None, **over):
    rig = rg.Rig({**RIG.c, **over}) if over else RIG
    arms = rc.fake_arms(rig)
    return rg, arms, bm_.Bimanual(rig, arms, confirm=confirm, sleep=lambda s: None, poll_s=0.0)


def sent(arms):
    return {k: a.sent for k, a in arms.items()}


# ---------------------------------------------------------------------------------------------- 1-4
def t_selfchecks():
    rg._selftest()
    runpy.run_path(str(HERE / "hedge.py"), run_name="__main__")
    anthropic_client.demo()
    claude_cli_client.demo()
    depth_stereo.demo()
    runpy.run_path(str(HERE / 'piper_rig' / 'stereo_calib.py'))['selftest']()


def t_frames():
    _, arms, b = make()
    for arm, p in (("left", [0.30, 0.20, 0.10]), ("right", [0.35, -0.15, 0.08])):
        o = b.execute("goto", {"arm": arm, "x": p[0], "y": p[1], "z": p[2], "yaw_deg": 30, "pitch_deg": 70})
        assert o["status"] == "ok", o
        ob = b.obs("ok")[arm]
        assert np.allclose(ob["pinch"], p, atol=1e-3) and abs(ob["yaw_deg"] - 30) < 0.2 and abs(ob["pitch_deg"] - 70) < 0.2, ob
    o = b.execute("move_by", {"arm": "left", "dz": 0.05})
    assert o["status"] == "ok" and abs(b.obs("ok")["left"]["pinch"][2] - 0.15) < 1e-3
    # a 20 cm goto is sent as 4 steps of 5 cm
    n0 = arms["right"].sent
    assert b.execute("goto", {"arm": "right", "x": 0.15, "y": -0.15, "z": 0.08})["status"] == "ok"
    assert arms["right"].sent - n0 == 4, arms["right"].sent - n0


def t_safety():
    _, arms, b = make()
    cases = [
        ("goto", {"arm": "left", "x": 0.30, "y": 0.70, "z": 0.2}, "outside the left arm's box"),
        ("goto", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.002}, "above the table"),
        ("goto", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03, "pitch_deg": 0}, "wrist would be"),
        ("goto", {"arm": "left", "x": 0.50, "y": 0.60, "z": 0.35}, "out of reach"),
        ("goto", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.2, "pitch_deg": -30}, "points upward"),
        ("move_by", {"arm": "left", "dx": 0.11}, "at most 10 cm"),
        ("rotate_by", {"arm": "left", "dyaw_deg": 45}, "at most 30"),
    ]
    for name, args, why in cases:
        s0 = sent(arms)
        o = b.execute(name, args)
        assert o["status"] == "refused" and why in o["error"], (name, args, o)
        assert sent(arms) == s0, f"{name} moved an arm although refused"
    # keep-apart: at the target ...
    assert b.execute("goto", {"arm": "right", "x": 0.25, "y": 0.0, "z": 0.2})["status"] == "ok"
    s0 = sent(arms)
    o = b.execute("goto", {"arm": "left", "x": 0.25, "y": 0.10, "z": 0.2})
    assert o["status"] == "refused" and "apart" in o["error"] and "the target" in o["error"], o
    assert sent(arms) == s0
    # ... and on the way (both ends are fine, the middle passes 11 cm from the other gripper)
    _, arms, b = make()
    assert b.execute("goto", {"arm": "left", "x": 0.15, "y": 0.03, "z": 0.2})["status"] == "ok"
    assert b.execute("goto", {"arm": "right", "x": 0.30, "y": -0.08, "z": 0.2})["status"] == "ok"
    s0 = sent(arms)
    o = b.execute("goto", {"arm": "left", "x": 0.45, "y": 0.03, "z": 0.2})
    assert o["status"] == "refused" and "on the way" in o["error"] and "apart" in o["error"], o
    assert sent(arms) == s0


def t_faults():
    _, arms, b = make()
    arms["left"].fault = 7
    o = b.execute("move_by", {"arm": "left", "dx": 0.02})
    assert o["status"] == "collision" and b.stopped == "arm_fault_collision", (o, b.stopped)

    class Stuck(hw.FakeArm):
        def move_pose(self, pose):
            self.sent += 1
    _, arms, b = make(unreach_grace_s=0.0)
    arms["right"] = Stuck(pose0=tuple(arms["right"].pose()))
    arms["right"].fault = 2
    o = b.execute("move_by", {"arm": "right", "dx": 0.02})
    assert o["status"] == "not_reached" and "no solution" in o["error"] and b.stopped is None, o
    # a stale "no solution" left from the previous command must not cut a move that does arrive
    _, arms, b = make()
    arms["right"].fault = 2
    assert b.execute("move_by", {"arm": "right", "dx": 0.02})["status"] == "ok"
    _, arms, b = make(arrive_timeout_s=0.05)
    arms["left"] = Stuck(pose0=tuple(arms["left"].pose()))
    o = b.execute("move_by", {"arm": "left", "dz": 0.02})
    assert o["status"] == "not_reached" and "did not arrive" in o["error"], o


def t_gripper_home_args():
    _, arms, b = make()
    assert b.execute("close_gripper", {"arm": "left"})["status"] == "grasp_failed" and b.holding["left"] is False
    assert b.execute("open_gripper", {"arm": "left", "width_cm": 5})["status"] == "ok"
    assert abs(arms["left"].gripper_width() - 0.05) < 1e-9
    arms["left"].fake_object_m = 0.03
    assert b.execute("close_gripper", {"arm": "left"})["status"] == "ok" and b.holding["left"] is True
    assert b.obs("ok")["left"]["holding"] is True and b.obs("ok")["left"]["gripper_cm"] == 3.0
    start = b.obs("x")["left"]["pinch"]
    b.execute("move_by", {"arm": "left", "dx": 0.05, "dz": -0.05})
    assert b.execute("home", {"arm": "left"})["status"] == "ok" and np.allclose(b.obs("x")["left"]["pinch"], start, atol=1e-4)
    for name, args, why in [("fly", {"arm": "left"}, "unknown command"), ("goto", {"arm": "left", "x": 0.3}, "bad arguments"),
                            ("move_by", {"arm": "middle", "dx": 0.01}, "arm must be"),
                            ("move_by", {"arm": "left", "dx": "0.01"}, "finite numbers"),
                            ("goto", {"arm": "left", "x": 0.3, "y": 0.2, "z": 0.2, "speed": 3}, "bad arguments"),
                            ("open_gripper", {"arm": "left", "width_cm": 12}, "width_cm")]:
        o = b.execute(name, args)
        assert o["status"] == "error" and why in o["error"], (name, o)


def t_confirm():
    answers = iter(["skip", "go", "stop"])
    asked = []
    _, arms, b = make(confirm=lambda text: asked.append(text) or next(answers))
    s0 = sent(arms)
    assert b.execute("move_by", {"arm": "left", "dx": 0.02})["status"] == "skipped" and sent(arms) == s0
    assert b.execute("move_by", {"arm": "left", "dx": 0.02})["status"] == "ok"
    assert b.execute("close_gripper", {"arm": "right"})["status"] == "skipped" and b.stopped == "operator_stop"
    assert "left move_by" in asked[0] and "2.0 cm" in asked[0], asked
    # a refused command is never put to the operator
    n = len(asked)
    b.execute("move_by", {"arm": "left", "dx": 0.5})
    assert len(asked) == n


# ---------------------------------------------------------------------------------------------- 5. loop
class Script:
    """Scripted Claude: each item is a list of (name, args) calls, "text" (no call), Exception, or a callable."""

    def __init__(self, items, cost=0.01, delay=0.0):
        self.items, self.cost, self.delay, self.inputs, self.n = list(items), cost, delay, [], 0

    def create(self, tools, input, previous_interaction_id=None, generation_config=None):
        self.n += 1
        self.inputs.append(input)
        it = self.items.pop(0) if self.items else [("done", {})]
        if callable(it) and not isinstance(it, list):
            it = it(self)
        if isinstance(it, Exception):
            raise it
        if self.delay:
            time.sleep(self.delay)
        steps = [NS(type="model_output", content=[NS(text="I see the scene.")])]
        if it != "text":
            steps += [NS(type="function_call", id=f"c{self.n}_{i}", name=n, arguments=a) for i, (n, a) in enumerate(it)]
        return NS(id=f"ix{self.n}", steps=steps, usage=NS(total_input_tokens=1000, total_cached_tokens=0,
                                                         total_output_tokens=50, cost_usd=self.cost))


def loop(items, cfg_over=None, confirm=None, client=None, **kw):
    _, arms, b = make(confirm=confirm)
    cams = hw.Synthetic(rc.KEYS, 120, 160)
    cfg = rc.Config(**{"task": "test task", "backoff_s": 0.0, "hedge_s": 0.0, **(cfg_over or {})})
    out = Path(tempfile.mkdtemp(prefix="pcs_test_"))
    client = client or Script(items, **kw)
    att = rc.run(b, cams, client, cfg, out, log=lambda m: None, sleep=lambda s: None)
    return att, out, client, arms


def t_loop_done():
    items = [[("open_gripper", {"arm": "left"})], [("goto", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.05, "pitch_deg": 90})],
             [("close_gripper", {"arm": "left"})], [("home", {"arm": "left"})], [("done", {})]]
    att, out, cl, _ = loop(items)
    assert att["end"] == "done" and att["moves"] == 5 and att["invalid"] == 0, att
    assert [c["status"] for c in att["commands"]] == ["ok", "ok", "grasp_failed", "ok", "ok"], att["commands"]
    assert len((out / "moves.jsonl").read_text().splitlines()) == 5
    assert len(list((out / "moves").glob("*.jpg"))) == 3 * 5            # 00 + after moves 1-4, three cameras each
    first = cl.inputs[0]
    assert "TASK: test task" in first[0]["text"] and "Left arm's pinch point stays in x 0.10..0.50" in first[0]["text"]
    assert [i["type"] for i in first[1:]] == ["text", "image"] * 3 + ["text"] and first[-1]["text"].startswith("obs.json")
    second = cl.inputs[1]
    assert second[0]["type"] == "function_result" and json.loads(second[0]["result"])["status"] == "ok"
    assert second[1]["type"] == "user_input" and sum(p["type"] == "image" for p in second[1]["content"]) == 3
    att2 = json.loads((out / "attempts.jsonl").read_text())
    assert att2["usage"]["calls"] == 5 and abs(att2["usage"]["cost_usd"] - 0.05) < 1e-9


def t_loop_caps():
    att, *_ = loop(["text", [("goto", {"arm": "left"})], [("a", {}), ("b", {})]])
    assert att["end"] == "invalid_x3" and att["moves"] == 3, att
    att, *_ = loop([[("move_by", {"arm": "left", "dx": 0.0})]] * 10, cfg_over={"max_api_usd": 2.5}, cost=1.0)
    assert att["end"] == "budget" and att["usage"]["calls"] == 3, att
    att, *_ = loop([[("move_by", {"arm": "left", "dx": 0.0})]] * 10, cfg_over={"max_moves": 4})
    assert att["end"] == "step_cap" and att["moves"] == 4, att


def t_loop_api():
    att, _, cl, _ = loop([RuntimeError("529 overloaded"), RuntimeError("timeout"), [("done", {})]])
    assert att["end"] == "done" and cl.n == 3, att
    att, *_ = loop([RuntimeError("401")] * 6, cfg_over={"retries": 2})
    assert att["end"] == "api_error" and att["moves"] == 0, att

    def slow_first(cl):     # the first copy sleeps, the hedge copy answers at once
        if cl.n == 1:
            time.sleep(0.5)
        return [("done", {})]
    att, _, cl, _ = loop([slow_first, slow_first], cfg_over={"hedge_s": 0.1})
    assert att["end"] == "done" and cl.n == 2 and att["usage"]["calls"] == 2, att   # the loser was billed


def t_loop_operator_stop():
    att, _, _, arms = loop([[("move_by", {"arm": "left", "dx": 0.02})], [("done", {})]], confirm=lambda t: "stop")
    assert att["end"] == "operator_stop" and att["moves"] == 1 and arms["left"].sent == 0, att


# ---------------------------------------------------------------------------------------------- 6. real SDK, mocked HTTP
def t_sdk_mock():
    import anthropic
    try:
        import httpx2 as httpx      # anthropic >= 2 uses httpx2
    except ImportError:
        import httpx
    reqs = []
    replies = [
        {"content": [{"type": "text", "text": "Moving left."},
                     {"type": "tool_use", "id": "toolu_01", "name": "move_by", "input": {"arm": "left", "dz": -0.03}}],
         "stop_reason": "tool_use"},
        {"content": [{"type": "text", "text": "Finished."}, {"type": "tool_use", "id": "toolu_02", "name": "done", "input": {}}],
         "stop_reason": "tool_use"},
    ]

    def handler(request):
        reqs.append((request.url.path, request.url.query.decode(), dict(request.headers), json.loads(request.content)))
        r = replies[len(reqs) - 1]
        body = {"id": f"msg_{len(reqs)}", "type": "message", "role": "assistant", "model": "claude-opus-5-5",
                "stop_sequence": None, "usage": {"input_tokens": 2000, "output_tokens": 100, "cache_read_input_tokens": 500,
                                                  "cache_creation_input_tokens": 0}, **r}
        return httpx.Response(200, json=body)

    sdk = anthropic.Anthropic(api_key="sk-test-not-real", http_client=httpx.Client(transport=httpx.MockTransport(handler)),
                              max_retries=0)
    client = anthropic_client.Client("claude-opus-5-5", sdk=sdk)
    att, _, _, _ = loop(None, client=client)
    assert att["end"] == "done" and [c["name"] for c in att["commands"]] == ["move_by", "done"], att
    assert att["commands"][0]["status"] == "ok"
    path, query, headers, body = reqs[0]
    assert path == "/v1/messages", (path, query)          # anthropic 2.16 sends betas only in the header (no ?beta=true)
    assert "server-side-fallback-2026-07-01" in headers.get("anthropic-beta", ""), headers.get("anthropic-beta")
    assert body["model"] == "claude-opus-5-5" and body["output_config"] == {"effort": "high"}
    assert body["cache_control"] == {"type": "ephemeral"} and body["fallbacks"] == "default"
    assert body["tool_choice"] == {"type": "auto", "disable_parallel_tool_use": True}
    assert [t["name"] for t in body["tools"]] == [t["name"] for t in bm_.TOOLS] and "input_schema" in body["tools"][0]
    c0 = body["messages"][0]["content"]
    assert [b["type"] for b in c0].count("image") == 3 and c0[2]["source"]["media_type"] == "image/jpeg"
    _, _, _, body2 = reqs[1]
    assert [m["role"] for m in body2["messages"]] == ["user", "assistant", "user"]
    tr = body2["messages"][2]["content"][0]
    assert tr["type"] == "tool_result" and tr["tool_use_id"] == "toolu_01" and json.loads(tr["content"])["status"] == "ok"
    assert abs(att["usage"]["cost_usd"] - 2 * (2000 * 4 + 500 * 0.2 + 100 * 20) / 1e6) < 1e-9, att["usage"]


def t_plan_client():
    """claude_cli_client through run_claude.run with a scripted `claude -p`: one command per turn, --resume of the
    previous session, results as text, three pictures per turn; plus hw.eye_of (V6 side-by-side crop)."""
    seen, script = [], [{"say": "down", "commands": [{"name": "move_by", "arguments": {"arm": "left", "dz": -0.03}}]},
                        {"say": "ok", "commands": [{"name": "done", "arguments": {}}]}]

    def fake(cmd, stdin):
        seen.append((cmd, json.loads(stdin)["message"]["content"]))
        r = {"type": "result", "subtype": "success", "is_error": False, "session_id": f"sess{len(seen)}",
             "total_cost_usd": 0.02 * len(seen), "structured_output": script[len(seen) - 1],   # cumulative
             "usage": {"input_tokens": 5}}
        return NS(returncode=0, stdout=json.dumps(r) + "\n", stderr="")
    att, *_ = loop(None, client=claude_cli_client.Client("claude-opus-5-5", run=fake))
    assert att["end"] == "done" and [c["name"] for c in att["commands"]] == ["move_by", "done"], att
    assert att["commands"][0]["status"] == "ok" and abs(att["usage"]["cost_usd"] - 0.04) < 1e-9, att["usage"]
    c0, c1 = seen[0][1], seen[1][1]
    assert [b["type"] for b in c0].count("image") == 3 and "--resume" not in seen[0][0]
    assert seen[1][0][seen[1][0].index("--resume") + 1] == "sess1" and "--fork-session" in seen[1][0]
    assert c1[0]["text"].startswith("Result of your command move_by:") and [b["type"] for b in c1].count("image") == 3
    img = np.zeros((4, 8, 3), np.uint8); img[:, 4:] = 9
    st = {"width": 8, "height": 4, "layout": "side_by_side", "eye": "left"}
    assert hw.eye_of(img, st).shape == (4, 4, 3) and hw.eye_of(img, st).max() == 0
    assert hw.eye_of(img, {**st, "eye": "right"}).min() == 9
    assert hw.eye_of(img, {**st, "width": 16}).shape == (4, 8, 3) and hw.eye_of(img, None).shape == (4, 8, 3)


def t_batch():
    """cfg.batch=4: several commands per turn run in order; the batch stops at the first one that is not ok (the rest
    report not_run, Claude gets new pictures); more than batch commands is an error; batch=1 keeps 'exactly one'."""
    big = {"arm": "left", "dz": 0.5}                                    # > max_move_by: refused, nothing moves
    att, out, cl, arms = loop([[("move_by", {"arm": "left", "dz": 0.02}), ("move_by", {"arm": "left", "dz": 0.02}),
                                ("move_by", big), ("move_by", {"arm": "left", "dz": 0.02})],
                               [("done", {})]], cfg_over={"batch": 4})
    st = [c["status"] for c in att["commands"]]
    assert st == ["ok", "ok", "refused", "ok"] and att["end"] == "done" and arms["left"].sent == 2, (st, att["end"])
    res = [json.loads(i["result"]) for i in cl.inputs[1] if i["type"] == "function_result"]
    assert [r["status"] for r in res] == ["ok", "ok", "refused", "not_run"], res
    assert "BATCHES" in cl.inputs[0][0]["text"] and "1 to 4 commands" in cl.inputs[0][0]["text"]
    att, *_ = loop([[("move_by", {"arm": "left", "dz": 0.01})] * 5, [("done", {})]], cfg_over={"batch": 4})
    assert att["commands"][0]["status"] == "error" and att["end"] == "done", att["commands"]
    att, _, cl, _ = loop([[("move_by", {"arm": "left", "dz": 0.01})] * 2, [("done", {})]])
    assert att["commands"][0]["status"] == "error" and "BATCHES" not in cl.inputs[0][0]["text"]
    att, *_ = loop([[("move_by", {"arm": "left", "dz": 0.01}), ("done", {}), ("move_by", {"arm": "left", "dz": 0.01})]],
                   cfg_over={"batch": 4})
    assert att["end"] == "done" and [c["name"] for c in att["commands"]] == ["move_by", "done"], att["commands"]


def t_partial_pose():
    import can
    tx = can.Bus(interface="virtual", channel="pcs_partial")
    arm = hw.PiperX(channel="pcs_partial", interface="virtual")

    def feed(ids):
        for _ in range(10):
            for i in ids:
                tx.send(can.Message(arbitration_id=i, data=struct.pack(">ii", 50000, 40000), is_extended_id=False))
            time.sleep(0.01)
    try:
        feed([0x2A2])                   # x, y only: must not come back as a pose with zeros in it
        try:
            raise AssertionError(f"partial pose returned: {arm.pose()}")
        except RuntimeError as e:
            assert "no flange pose feedback" in str(e), e
        feed([0x2A3, 0x2A4])
        p = arm.pose()
        assert np.allclose(p[:3], [0.05, 0.04, 0.05]) and np.all(p[3:] != 0), p
        feed([0x2A5])                   # joints 1, 2 only
        try:
            raise AssertionError(f"partial joints returned: {arm.joints()}")
        except RuntimeError as e:
            assert "no joint angle feedback" in str(e), e
        feed([0x2A6, 0x2A7])
        assert np.allclose(np.rad2deg(arm.joints()), [50, 40] * 3), arm.joints()
        for _ in range(10):             # driver feedback 0x261-0x266, byte 5 = flags; motor 2: overcurrent + stall
            for j in range(1, 7):
                d = bytes([0, 200, 0, 25, 25, 0x84 if j == 2 else 0x40, 0, 0])
                tx.send(can.Message(arbitration_id=0x260 + j, data=d, is_extended_id=False))
            time.sleep(0.01)
        assert arm.motor_faults() == {2: ["driver_overcurrent", "stall_status"]}, arm.motor_faults()
    finally:
        arm.r.disconnect()
        tx.shutdown()


def t_h264_record():
    """record_h264: NAL parsing, and --verify decodes a byte stream and compares it with the csv row count."""
    import os
    import shutil
    import subprocess
    import tempfile
    import record_h264 as rh
    assert rh.nal_types(b"\x00\x00\x00\x01\x67ab\x00\x00\x01\x68c\x00\x00\x01\x65d") == [7, 8, 5]
    assert rh.nal_types(b"") == [] and rh.nal_types(b"\x00\x00\x01") == []
    cal = tempfile.mkdtemp() + "/calibration.json"      # SC233HGS quirk: ask 3840x1080 to get 3840x1200
    json.dump({"cameras": {
        "external": {"device": "/dev/a", "stream": {"width": 3840, "height": 1200, "request": [3840, 1080]}},
        "left_wrist": {"device": "/dev/b", "stream": {"width": 3840, "height": 1200, "request": [3840, 1200]}},
        "right_wrist": {"device": "/dev/c", "stream": {"width": 3840, "height": 1200}}}}, open(cal, "w"))
    old, rh.CALIB = rh.CALIB, cal
    try:
        assert rh.default_devices((3840, 1200)) == {"external": ("/dev/a", (3840, 1080)),
                                                    "left_wrist": ("/dev/b", (3840, 1200)),
                                                    "right_wrist": ("/dev/c", (3840, 1200))}
        assert rh.default_devices((3200, 1200))["external"] == ("/dev/a", (3200, 1200))   # other size: no remap
    finally:
        rh.CALIB = old
    if not shutil.which("gst-launch-1.0"):
        return
    d = tempfile.mkdtemp()
    path = os.path.join(d, "cam.h264")
    r = subprocess.run(["gst-launch-1.0", "-q", "videotestsrc", "num-buffers=30", "!",
                        "video/x-raw,width=320,height=240,framerate=30/1", "!", "x264enc", "key-int-max=10", "!",
                        "video/x-h264,stream-format=byte-stream,alignment=au", "!", "filesink", f"location={path}"],
                       capture_output=True, timeout=60)
    if r.returncode != 0:              # no x264enc on this machine: the parser check above still ran
        return
    data = open(path, "rb").read()
    assert {7, 8, 5} <= set(rh.nal_types(data)), rh.nal_types(data)[:10]
    open(os.path.join(d, "cam.csv"), "w").write("frame,wall_time_s,v4l2_ts_ms,bytes,nal_types\n" + "x\n" * 30)
    assert rh.verify(d) == 0
    open(os.path.join(d, "cam.csv"), "w").write("frame,wall_time_s,v4l2_ts_ms,bytes,nal_types\n" + "x\n" * 60)
    assert rh.verify(d) == 1           # half the written frames missing -> FAIL
    shutil.rmtree(d)


# ---------------------------------------------------------------------------------------------- 7. FR3 macros (grasp, place, look_at)
def record(rig, arms):
    """Log every commanded pose (as the world pinch point) and every gripper command, in order."""
    log = []
    for name, a in arms.items():
        mp, sg = a.move_pose, a.set_gripper

        def move_pose(pose, name=name, mp=mp):
            log.append((name, "move", rig.from_base(name, pose)[0]))
            mp(pose)

        def set_gripper(w, force=1.0, name=name, sg=sg):
            log.append((name, "grip", float(w)))
            sg(w, force)
        a.move_pose, a.set_gripper = move_pose, set_gripper
    return log


def t_grasp():
    """grasp: open first, pre-grasp 10 cm back along the approach, approach, close, holding by jaw gap, lift 10 cm;
    grasp_failed still lifts; yaw + 180 retry when the first approach is refused (pitch 85) or reported unreachable."""
    _, arms, b = make()
    log = record(b.rig, arms)
    arms["left"].fake_object_m = 0.03
    o = b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03})
    assert o["status"] == "ok" and b.holding["left"] is True, o
    ob = b.obs("ok")["left"]
    assert np.allclose(ob["pinch"], [0.30, 0.20, 0.13], atol=1e-3) and ob["gripper_cm"] == 3.0, ob
    ev = [e for e in log if e[0] == "left"]
    grips = [i for i, e in enumerate(ev) if e[1] == "grip"]
    assert [ev[i][2] for i in grips] == [0.07, 0.0] and grips[0] == 0, ev          # opens before any motion
    before_close = [e[2] for e in ev[:grips[1]] if e[1] == "move"]
    assert np.allclose(before_close[-1], [0.30, 0.20, 0.03], atol=1e-6)            # closed at the grasp point
    pre = [p for p in before_close if np.allclose(p, [0.30, 0.20, 0.13], atol=1e-6)]
    assert pre, "never at the pre-grasp point 10 cm above"
    i_pre = max(i for i, p in enumerate(before_close) if np.allclose(p, [0.30, 0.20, 0.13], atol=1e-6))
    assert all(np.allclose(p[:2], [0.30, 0.20], atol=1e-6) for p in before_close[i_pre:]), "approach not straight down"
    after = [e[2] for e in ev[grips[1]:] if e[1] == "move"]
    assert after and np.allclose(after[-1], [0.30, 0.20, 0.13], atol=1e-6)          # lifted 10 cm
    assert arms["right"].sent == 0
    assert b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03})["status"] == "error"   # holding already
    # grasp_failed: jaws close on nothing, the arm still lifts
    _, arms, b = make()
    o = b.execute("grasp", {"arm": "right", "x": 0.30, "y": -0.20, "z": 0.04, "yaw_deg": 30})
    assert o["status"] == "grasp_failed" and b.holding["right"] is False, o
    ob = b.obs("x")["right"]
    assert np.allclose(ob["pinch"], [0.30, -0.20, 0.14], atol=1e-3) and abs(ob["yaw_deg"] - 30) < 0.5, ob
    # refused at yaw 90 (pitch 85: the pre-grasp point leaves the box at y -0.054), yaw -90 fits
    _, arms, b = make()
    legs = b._grasp_legs(np.array([0.25, -0.045, 0.05]), 90.0, 85.0)
    assert b._plan("left", legs)[1]["status"] == "refused"
    o = b.execute("grasp", {"arm": "left", "x": 0.25, "y": -0.045, "z": 0.05, "yaw_deg": 90, "pitch_deg": 85})
    assert o["status"] == "grasp_failed" and "+180" in o["note"] and "was refused" in o["note"], o
    ob = b.obs("x")["left"]
    assert abs(ob["yaw_deg"] + 90) < 0.5 and abs(ob["pitch_deg"] - 85) < 0.5, ob
    # at pitch 90 the arm reports "no solution" for yaw 90 (a wrist joint limit): re-planned with yaw -90 from where it stopped
    rig = b.rig

    class Wrist(hw.FakeArm):
        def move_pose(self, pose):
            self.sent += 1
            y = rg.tool_angles(rig.from_base("left", pose)[1])[0]
            if abs(y - 90) < 1:
                self.fault = 2
                return
            self.fault = 0
            self._pose = np.array(pose, float)
    _, arms, b = make(unreach_grace_s=0.0)
    arms["left"] = Wrist(pose0=tuple(arms["left"].pose()), width0=0.07)
    arms["left"].fake_object_m = 0.02
    o = b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03, "yaw_deg": 90})
    assert o["status"] == "ok" and "no solution" in o["note"] and "retried with yaw -90" in o["note"], o
    ob = b.obs("x")["left"]
    assert abs(abs(ob["yaw_deg"]) - 90) < 0.5 and ob["yaw_deg"] < 0 and np.allclose(ob["pinch"], [0.30, 0.20, 0.13], atol=1e-3), ob
    assert b.holding["left"] is True


def t_place_transit():
    """place: rise to the transit height, go above, lower, open, rise (order from the commanded poses); goto while
    holding crosses at the transit height; without holding it goes straight."""
    _, arms, b = make()
    tz = b.rig.transit_z("left")
    assert abs(tz - 0.15) < 1e-9
    arms["left"].fake_object_m = 0.03
    assert b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03})["status"] == "ok"
    log = record(b.rig, arms)
    start, goal = np.array([0.30, 0.20]), np.array([0.30, 0.45])
    o = b.execute("goto", {"arm": "left", "x": 0.30, "y": 0.45, "z": 0.05})
    assert o["status"] == "ok" and "transit" in o["note"], o
    pts = [e[2] for e in log if e[1] == "move"]
    for p in pts:
        assert (np.allclose(p[:2], start, atol=1e-6) or np.allclose(p[:2], goal, atol=1e-6)
                or abs(p[2] - tz) < 1e-6), f"sideways below the transit height: {p}"
    assert abs(max(p[2] for p in pts) - tz) < 1e-6 and np.allclose(pts[-1], [0.30, 0.45, 0.05], atol=1e-6)
    assert np.allclose(pts[0][:2], start, atol=1e-6) and pts[0][2] > 0.13       # first straight up
    # place from z 0.05: rise, above (at the transit height), lower, open, rise
    log.clear()
    o = b.execute("place", {"arm": "left", "x": 0.35, "y": 0.20, "z": 0.02})
    assert o["status"] == "ok" and b.holding["left"] is False, o
    labels, opened = [], False
    for _, kind, v in log:
        if kind == "grip":
            labels.append("open"); opened = True; assert v == 0.07
        elif opened:
            labels.append("rise_after")
        elif np.allclose(v[:2], [0.30, 0.45], atol=1e-6):
            labels.append("rise")
        elif abs(v[2] - tz) < 1e-6:
            labels.append("above")
        else:
            labels.append("lower"); assert np.allclose(v[:2], [0.35, 0.20], atol=1e-6), v
    phases = [x for i, x in enumerate(labels) if i == 0 or labels[i - 1] != x]
    assert phases == ["rise", "above", "lower", "open", "rise_after"], phases
    lowered = [e[2] for e in log[:labels.index("open")] if e[1] == "move"]
    assert np.allclose(lowered[-1], [0.35, 0.20, 0.02], atol=1e-6)
    assert np.allclose(b.obs("x")["left"]["pinch"], [0.35, 0.20, 0.12], atol=1e-3)
    # not holding: goto goes straight (the first step already moves sideways)
    log.clear()
    assert b.execute("goto", {"arm": "left", "x": 0.30, "y": 0.45, "z": 0.05})["status"] == "ok"
    first = [e[2] for e in log if e[1] == "move"][0]
    assert not np.allclose(first[:2], [0.35, 0.20], atol=1e-3), first
    # look_at: 25 cm above, straight down, yaw 0
    assert b.execute("look_at", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.0})["status"] == "ok"
    ob = b.obs("x")["left"]
    assert np.allclose(ob["pinch"], [0.30, 0.20, 0.25], atol=1e-3) and abs(ob["pitch_deg"] - 90) < 0.5, ob
    # in a batch: a failed grasp stops the batch, place reports not_run
    _, out, cl, _ = loop([[("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03}),
                           ("place", {"arm": "left", "x": 0.35, "y": 0.10, "z": 0.03})], [("done", {})]],
                         cfg_over={"batch": 4})
    res = [json.loads(i["result"]) for i in cl.inputs[1] if i["type"] == "function_result"]
    assert [r["status"] for r in res] == ["grasp_failed", "not_run"], res
    assert "COMMANDS THAT DO SEVERAL STEPS" in cl.inputs[0][0]["text"] and "z = 0.15 m" in cl.inputs[0][0]["text"]


def t_macro_refusals():
    """Every new command is refused, with no motion and no gripper change, when any leg breaks a limit; already there =
    ok with nothing sent and nothing asked; one operator question per macro, skip = nothing moved."""
    asked = []
    _, arms, b = make(confirm=lambda t: asked.append(t) or "go")
    arms["left"].set_gripper(0.05)
    cases = [
        ("grasp", {"arm": "left", "x": 0.30, "y": 0.70, "z": 0.05}, "outside the left arm's box"),
        ("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": -0.01}, "above the table"),
        ("grasp", {"arm": "left", "x": 0.35, "y": 0.30, "z": 0.32, "pitch_deg": 0}, "the lift point"),
        ("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03, "pitch_deg": 0}, "wrist would be"),
        ("place", {"arm": "left", "x": 0.30, "y": 0.70, "z": 0.05}, "outside the left arm's box"),
        ("place", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.0}, "above the table"),
        ("place", {"arm": "right", "x": 0.30, "y": 0.20, "z": 0.05}, "outside the right arm's box"),
        ("look_at", {"arm": "left", "x": 0.30, "y": 0.70, "z": 0.0}, "outside the left arm's box"),
        ("look_at", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.35}, "too high"),
        ("goto", {"arm": "left", "x": 0.30, "y": 0.70, "z": 0.2}, "outside the left arm's box"),
    ]
    for name, args, why in cases:
        s0, w0, h0 = sent(arms), arms["left"].gripper_width(), dict(b.holding)
        o = b.execute(name, args)
        assert o["status"] == "refused" and why in o["error"], (name, args, o)
        assert sent(arms) == s0 and arms["left"].gripper_width() == w0 and b.holding == h0, f"{name} acted although refused"
    assert asked == [], asked
    # already there: ok, nothing sent, nothing asked
    p = b.obs("x")["left"]["pinch"]
    for name, args in [("goto", {"arm": "left", "x": p[0], "y": p[1], "z": p[2]}),
                       ("goto", {"arm": "left", "x": p[0] + 0.003, "y": p[1], "z": p[2]}),
                       ("move_by", {"arm": "left", "dz": 0.004}), ("rotate_by", {"arm": "left", "dyaw_deg": 2}),
                       ("home", {"arm": "left"})]:
        s0 = sent(arms)
        o = b.execute(name, args)
        assert o["status"] == "ok" and "already there" in o["note"] and sent(arms) == s0, (name, o)
    assert asked == []
    # one question per macro
    arms["left"].fake_object_m = 0.03
    assert b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03})["status"] == "ok" and len(asked) == 1
    assert "left grasp" in asked[0] and "lift" in asked[0], asked
    assert b.execute("place", {"arm": "left", "x": 0.30, "y": 0.40, "z": 0.03})["status"] == "ok" and len(asked) == 2
    assert "via transit height above the start" in asked[1], asked
    # skip: nothing moves, the gripper does not open
    _, arms, b = make(confirm=lambda t: "skip")
    arms["left"].set_gripper(0.02)
    o = b.execute("grasp", {"arm": "left", "x": 0.30, "y": 0.20, "z": 0.03})
    assert o["status"] == "skipped" and sent(arms) == {"left": 0, "right": 0} and arms["left"].gripper_width() == 0.02
    assert {"grasp", "place", "look_at"} <= bm_.MOTION and {t["name"] for t in bm_.TOOLS} >= {"grasp", "place", "look_at"}


def _depth_rig():
    """WristDepth on the synthetic stereo scene: left wrist only, camera turned and offset on the flange, base turned."""
    import cv2
    cfg, full, Z1, Z2, K = depth_stereo.synthetic_scene()
    T_fc = np.eye(4)
    T_fc[:3, :3] = depth_stereo._rpy_to_R(0.1, -0.2, 0.3)
    T_fc[:3, 3] = [0.02, -0.07, 0.05]
    cal = {"arms": {"left": {"base_xyz_m": RIG.arms["left"]["p"].tolist(),
                             "base_yaw_deg": float(np.degrees(np.arctan2(RIG.arms["left"]["R"][1, 0], RIG.arms["left"]["R"][0, 0])))},
                    "right": {"base_xyz_m": RIG.arms["right"]["p"].tolist(), "base_yaw_deg": 0.0}},
           "cameras": {"left_wrist": {**cfg, "extrinsics": {"T_flange_camera": T_fc.tolist()}},
                       "right_wrist": {"stream": cfg["stream"], "intrinsics": cfg["intrinsics"]}}}   # no stereo
    return cal, cv2.cvtColor(full, cv2.COLOR_GRAY2BGR), Z1, K


def t_deproject():
    """deproject (FR3 cmd_deproject on wrist stereo): a pixel of the picture Claude saw (640 wide) -> the world point
    through base, snapshot flange pose and hand-eye; moves nothing and asks nothing; errors are worded; rig.json with
    another base is refused; the loop takes the snapshot with the pictures and draws the pixel rulers."""
    cal, full, Z1, K = _depth_rig()
    d = depth_stereo.WristDepth(cal, rig=RIG, scale=1.0)
    asked = []
    _, arms, b = make(confirm=lambda t: asked.append(t) or "go")
    b.depth = d
    assert b.execute("deproject", {"arm": "left", "u": 300, "v": 200})["status"] == "no_depth"      # no picture yet
    pose = arms["left"].pose()
    d.take("left", full, pose, (640, 400))
    u, v = 467, 200                                    # 640x400 picture -> eye (700.25, 299.75): on the plane
    o = b.execute("deproject", {"arm": "left", "u": u, "v": v})
    ex, ey = (u + 0.5) * 1.5 - 0.5, (v + 0.5) * 1.5 - 0.5
    pc = np.array([(ex - K[0, 2]) * Z1 / K[0, 0], (ey - K[1, 2]) * Z1 / K[1, 1], Z1])
    want = depth_stereo.to_world(pc, d.T_world_camera("left", pose))
    got = np.array([o["x"], o["y"], o["z"]])
    assert o["status"] == "ok" and np.linalg.norm(got - want) < 0.01 * Z1 + 1e-3, (o, want)
    # the same world point through rig.py's own base transform (the frame grasp uses)
    A = RIG.arms["left"]
    pf_world = A["R"] @ pose[:3] + A["p"]
    Twf = d.T_world_camera("left", pose) @ np.linalg.inv(np.asarray(cal["cameras"]["left_wrist"]["extrinsics"]["T_flange_camera"]))
    assert np.allclose(Twf[:3, 3], pf_world, atol=1e-9) and np.allclose(Twf[:3, :3], A["R"] @ rg.rpy_to_R(*pose[3:6]), atol=1e-9)
    assert asked == [] and sent(arms) == {"left": 0, "right": 0}
    assert "deproject" not in bm_.MOTION and "deproject" in {t["name"] for t in bm_.TOOLS}
    assert b.execute("deproject", {"arm": "left", "u": 640, "v": 10})["status"] == "error"
    assert b.execute("deproject", {"arm": "right", "u": 10, "v": 10})["status"] == "no_depth"     # no stereo on right
    d.take("left", full[:, :960], pose, (640, 400))                                            # one eye only
    assert "two-eye" in b.execute("deproject", {"arm": "left", "u": u, "v": v})["error"]
    b.depth = None
    assert b.execute("deproject", {"arm": "left", "u": u, "v": v})["status"] == "no_depth"
    cal2 = json.loads(json.dumps(cal)); cal2["arms"]["left"]["base_xyz_m"][0] += 0.01
    try:
        depth_stereo.WristDepth(cal2, rig=RIG, scale=1.0)
        raise AssertionError("a rig.json base that differs from the calibration must be refused")
    except RuntimeError as e:
        assert "regenerate rig.json" in str(e)
    # briefing
    t_on = bm_.first_turn_text(RIG, "x", 10, depth=True)
    t_off = bm_.first_turn_text(RIG, "x", 10)
    assert "deproject(arm, u, v)" in t_on and "no depth and no grid" not in t_on and "no depth and no grid" in t_off
    # loop: snapshot with the pictures (full frame + pose), rulers on the left wrist picture only, answer returned
    class Cams(hw.Synthetic):
        def read(self, key):
            return np.full((1200, 1920, 3), 90, np.uint8)

        def read_full(self, key):
            return full if key == "left_wrist" else None
    _, arms, b = make()
    b.depth = depth_stereo.WristDepth(cal, rig=RIG, scale=1.0)
    out = Path(tempfile.mkdtemp(prefix="pcs_test_"))
    cl = Script([[("deproject", {"arm": "right", "u": 5, "v": 5}), ("deproject", {"arm": "left", "u": u, "v": v})],
                 [("done", {})]])
    att = rc.run(b, Cams(rc.KEYS), cl, rc.Config(task="t", backoff_s=0.0, hedge_s=0.0, batch=4), out,
                 log=lambda m: None, sleep=lambda s: None)
    res = [json.loads(i["result"]) for i in cl.inputs[1] if i["type"] == "function_result"]
    assert res[1]["status"] == "ok" and np.linalg.norm(np.array([res[1][k] for k in "xyz"]) - want) < 0.01 * Z1 + 1e-3, res
    assert res[0]["status"] == "no_depth" and att["invalid"] == 0 and att["end"] == "done", (res, att)
    assert "deproject(arm, u, v)" in cl.inputs[0][0]["text"]
    import cv2
    pics = {k: cv2.imread(str(out / "moves" / f"00_{k}.jpg")) for k in rc.KEYS}
    assert pics["left_wrist"].shape == (400, 640, 3) and pics["left_wrist"].std() > 3 and pics["right_wrist"].std() < 3
    assert sent(arms) == {"left": 0, "right": 0}


TESTS = [t_selfchecks, t_frames, t_safety, t_faults, t_gripper_home_args, t_confirm, t_loop_done, t_loop_caps,
         t_loop_api, t_loop_operator_stop, t_sdk_mock, t_plan_client, t_batch,
         t_partial_pose, t_h264_record, t_grasp, t_place_transit, t_macro_refusals, t_deproject]

if __name__ == "__main__":
    ok, t0 = 0, time.time()
    for i, t in enumerate(TESTS, 1):
        sys.stderr.write(f"\r\033[K[{i}/{len(TESTS)}] {t.__name__} ... "); sys.stderr.flush()
        try:
            t()
            ok += 1
            print(f"PASS  {t.__name__}")
        except Exception:  # noqa: BLE001
            print(f"FAIL  {t.__name__}\n{traceback.format_exc()}")
    print(f"\n{ok}/{len(TESTS)} test groups passed in {time.time() - t0:.1f} s")
    sys.exit(0 if ok == len(TESTS) else 1)
