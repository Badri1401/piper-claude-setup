#!/usr/bin/env python3
"""Claude (Opus) drives the bimanual Piper X: each turn it gets three pictures + obs.json and answers with ONE command.

Port of kosha_real/baseline/agent_loop.py::run (FR3 repo fr3-hand-eye-calibration, branch roboharness-flow @ 56dcf42)
for one attempt: the same caps (max moves, three invalid commands in a row, the $ cap), the hedged API call with
retry and backoff, and the same logs in runs/<run>/ (calls.jsonl, moves.jsonl, moves/<NN>_<camera>.jpg, attempts.jsonl).
Commands and briefing: bimanual.py. Frames and safety limits: rig.py + rig.json. Claude: claude_cli_client.py (default,
--provider plan: `claude -p` on the Claude plan login, $ = API-equivalent) or anthropic_client.py (--provider api, key).

  # 1. real Claude, fake arms and synthetic pictures (needs the key file, costs a few cents):
  .venv/bin/python run_claude.py --task "touch the two grippers' pinch points 20 cm apart" --robot fake --cams synthetic
  # 2. real cameras and real arm poses, arms do NOT move (dry run):
  .venv/bin/python run_claude.py --task "..." --robot piper --cams live
  # 3. moving the arms (Enter before every motion; e-stop in hand):  add --execute
"""
import argparse
import base64
import io
import json
import statistics
import sys
import time
from concurrent.futures import ThreadPoolExecutor, wait
from dataclasses import dataclass, asdict
from pathlib import Path

import cv2
import numpy as np

import bimanual as bm_
import hedge
import hw
import rig as rg
from progress import Progress

HERE = Path(__file__).resolve().parent
KEYS = ["external", "left_wrist", "right_wrist"]
LABELS = {"external": "external camera", "left_wrist": "left wrist camera", "right_wrist": "right wrist camera"}


@dataclass
class Config:
    task: str
    model: str = "claude-opus-5-5"
    effort: str = "high"
    max_moves: int = 30
    max_api_usd: float = 3.0
    hedge_s: float = 90.0
    img_width: int = 640
    batch: int = 1               # commands Claude may send per turn (run in order, stop at the first not ok)
    dry: bool = False
    retries: int = 6
    backoff_s: float = 3.0


class Usage:
    """As in agent_loop.py (cost_usd comes from anthropic_client)."""

    def __init__(self):
        self.calls = self.inp = self.cached = self.out = 0
        self.cost = 0.0

    def add(self, u):
        i, c, o = (int(getattr(u, k, 0) or 0) for k in ("total_input_tokens", "total_cached_tokens", "total_output_tokens"))
        cost = float(getattr(u, "cost_usd", 0.0) or 0.0)
        self.calls += 1; self.inp += i; self.cached += c; self.out += o; self.cost += cost
        return {"input": i, "cached": c, "output": o, "cost_usd": round(cost, 5)}

    def as_dict(self):
        return {"calls": self.calls, "input_tokens": self.inp, "cached_tokens": self.cached, "output_tokens": self.out,
                "cost_usd": round(self.cost, 4)}


def shrink(rgb, width):
    h, w = rgb.shape[:2]
    return cv2.resize(rgb, (width, round(h * width / w)), interpolation=cv2.INTER_AREA) if w > width else rgb


def ruler(rgb, step=50, label=100):
    """Pixel rulers on the top and left edges (yellow ticks every `step` px, numbers every `label` px), in the
    picture's own pixels: Claude reads deproject's (u, v) off them. Returns a copy; size unchanged."""
    img = np.ascontiguousarray(rgb).copy()
    h, w = img.shape[:2]
    col, dark = (255, 230, 0), (0, 0, 0)
    for x in range(0, w, step):
        n = 10 if x % label == 0 else 5
        cv2.line(img, (x, 0), (x, n), dark, 3); cv2.line(img, (x, 0), (x, n), col, 1)
        if x and x % label == 0:
            for c, th in ((dark, 3), (col, 1)):
                cv2.putText(img, str(x), (x + 2, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, th, cv2.LINE_AA)
    for y in range(0, h, step):
        n = 10 if y % label == 0 else 5
        cv2.line(img, (0, y), (n, y), dark, 3); cv2.line(img, (0, y), (n, y), col, 1)
        if y and y % label == 0:
            for c, th in ((dark, 3), (col, 1)):
                cv2.putText(img, str(y), (12, y + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, th, cv2.LINE_AA)
    return img


def jpeg_b64(rgb, width, q=85):
    rgb = shrink(rgb, width)
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, q])
    raw = buf.tobytes()
    return base64.b64encode(raw).decode(), raw


def run(bm, cams, client, cfg, out, log=print, label=None, sleep=time.sleep):
    """One attempt. bm: bimanual.Bimanual; cams: .read(key) -> RGB, .tick(); client: .create(tools, input,
    previous_interaction_id, generation_config) like anthropic_client.Client; label(): operator's success verdict
    (True/False/None) or None to skip. Returns the attempt record (also appended to out/attempts.jsonl)."""
    out = Path(out)
    (out / "moves").mkdir(parents=True, exist_ok=True)
    usage, pool, losers, recent = Usage(), ThreadPoolExecutor(max_workers=4), [], []
    gen = {"thinking_level": cfg.effort}

    def call(inp, prev):
        t = time.time()
        ix = client.create(tools=bm_.TOOLS, input=inp, previous_interaction_id=prev, generation_config=gen)
        return ix, time.time() - t

    def bill_losers(block_s=0):
        if block_s and losers:
            wait(losers, timeout=block_s)
        for f in [f for f in losers if f.done()]:
            losers.remove(f)
            if f.exception() is None:
                ix, dt = f.result()
                cu = usage.add(ix.usage)
                with open(out / "calls.jsonl", "a") as fh:
                    fh.write(json.dumps({"hedge_loser": True, "answer_s": round(dt, 1), **cu}) + "\n")

    def create(inp, prev):
        wait_s = max(cfg.hedge_s, 2 * statistics.median(recent[-20:])) if cfg.hedge_s and recent else cfg.hedge_s
        for i in range(cfg.retries):
            try:
                (ix, dt), lost, copy_won = hedge.first_answer(
                    pool, lambda: call(inp, prev), wait_s,
                    on_hedge=lambda: log(f"hedge: no answer after {wait_s:.0f} s, sent the same call again"))
                losers.extend(lost); recent.append(dt)
                if copy_won:
                    log(f"hedge: the copy answered first ({dt:.0f} s)")
                return ix
            except Exception as e:  # noqa: BLE001  retry 429/5xx/network with backoff; re-raise after the last try
                log(f"api error try {i + 1}: {type(e).__name__}: {str(e)[:200]}")
                if i == cfg.retries - 1:
                    raise
                sleep(min(60, 2 ** i * cfg.backoff_s))

    depth = getattr(bm, "depth", None)

    def pictures(tag):
        items = []
        for k in KEYS:
            img = shrink(np.asarray(cams.read(k), np.uint8), cfg.img_width)
            arm = k.split("_")[0] if k.endswith("_wrist") else None
            if depth is not None and arm in depth.sd:
                # snapshot for deproject: the full two-eye frame and the flange pose of this picture (arm is still)
                full = cams.read_full(k) if hasattr(cams, "read_full") else None
                depth.take(arm, full, bm.arms[arm].pose(), (img.shape[1], img.shape[0]))
                img = ruler(img)
            b64, raw = jpeg_b64(img, cfg.img_width)
            (out / "moves" / f"{tag}_{k}.jpg").write_bytes(raw)
            items += [{"type": "text", "text": f"Picture: {LABELS[k]}"},
                      {"type": "image", "mime_type": "image/jpeg", "data": b64}]
        return items

    def result(c, o):
        return {"type": "function_result", "call_id": c.id, "name": c.name, "result": json.dumps(o)}

    att = {"task": cfg.task, "model": cfg.model, "effort": cfg.effort, "dry": cfg.dry, "success": None, "end": "step_cap",
           "moves": 0, "turns": 0, "invalid": 0, "usage": None, "answer_s": [], "commands": []}
    obs = bm.obs("start")
    pic = "00"
    inp = [{"type": "text", "text": bm_.first_turn_text(bm.rig, cfg.task, cfg.max_moves, cfg.dry, cfg.batch, depth=depth is not None)}, *pictures(pic),
           {"type": "text", "text": "obs.json: " + json.dumps(obs)}]
    prev, invalid, move, t_att = None, 0, 0, time.time()
    moves_f = open(out / "moves.jsonl", "w")
    bar = Progress(cfg.max_moves, label="claude moves")
    log(f"start: model={cfg.model} effort={cfg.effort} max_moves={cfg.max_moves} max_api_usd={cfg.max_api_usd} "
        f"dry={cfg.dry} out={out}")
    try:
        while move < cfg.max_moves:
            if usage.cost > cfg.max_api_usd:
                att["end"] = "budget"; break
            att["turns"] += 1
            bar.set_note(f"move {move + 1}: Claude thinking | ${usage.cost:.2f}")
            t = time.time()
            try:
                ix = create(inp, prev)
            except Exception as e:  # noqa: BLE001
                att["end"] = "api_error"; log(f"api failure: {type(e).__name__}: {str(e)[:300]}"); break
            dt_ans = time.time() - t
            prev = ix.id
            cu = usage.add(ix.usage); bill_losers()
            calls = [s for s in (ix.steps or []) if s.type == "function_call"]
            said = " ".join(c.text for s in (ix.steps or []) if s.type == "model_output" for c in (s.content or [])
                            if getattr(c, "text", None))
            with open(out / "calls.jsonl", "a") as f:
                f.write(json.dumps({"move": move + 1, "turn": att["turns"], "n_calls": len(calls),
                                    "answer_s": round(dt_ans, 1), **cu}) + "\n")
            att["answer_s"].append(round(dt_ans, 1))
            if not 1 <= len(calls) <= cfg.batch:
                err = "send exactly one function call" if cfg.batch == 1 else f"send 1 to {cfg.batch} commands"
                o = {"status": "error", "error": err}
                results, todo = [result(c, o) for c in calls], [(None, {"name": None, "args": None}, o)]
            else:
                results, todo = [], [(c, {"name": c.name, "args": dict(c.arguments or {})}, None) for c in calls]
            end = None
            for i, (c, cmd, o_) in enumerate(todo):
                if c is not None:
                    if end is not None or move >= cfg.max_moves:     # an earlier command ended the batch
                        results.append(result(c, {"status": "not_run",
                                                  "error": "an earlier command in this batch did not finish ok"}))
                        continue
                    bar.set_note(f"move {move + 1}: {c.name} {json.dumps(cmd['args'])[1:-1][:60]}")
                    bar.paused = bm.confirm is not None and c.name in bm_.MOTION
                    o_ = {"status": "ok"} if c.name == "done" else bm.execute(c.name, cmd["args"])
                    bar.paused = False
                    results.append(result(c, o_))
                o = o_
                invalid = invalid + 1 if o["status"] == "error" else 0
                move += 1
                att["commands"].append({"move": move, "turn": att["turns"], **cmd, "status": o["status"]})
                moves_f.write(json.dumps({"move": move, "turn": att["turns"], "batch": f"{i + 1}/{len(todo)}", "pic": pic,
                                          **cmd, "result": o, "said": said[:500], "answer_s": round(dt_ans, 1),
                                          "usage": cu if i == 0 else None}) + "\n")
                moves_f.flush()
                log(f"\nmove {move}/{cfg.max_moves} {cmd['name']} {json.dumps(cmd['args'])} -> {o['status']}"
                    f"{' (' + o['error'] + ')' if o.get('error') else ''} | {dt_ans:.0f} s ${cu['cost_usd']:.3f}"
                    f"{' | ' + said[:160] if i == 0 else ''}")
                bar.step(1, note=f"move {move}: {cmd['name']} {o['status']} | ${usage.cost:.2f}")
                att["moves"] = move
                if cmd["name"] == "done":
                    end = "done"
                elif bm.stopped:
                    end = bm.stopped
                elif invalid >= 3:
                    end = "invalid_x3"
                elif o["status"] not in ("ok", "no_depth"):         # no_depth moved nothing: the batch goes on
                    end = "batch_break"                          # ends only this batch: Claude looks again
            if end is not None and end != "batch_break":
                att["end"] = end; break
            cams.tick()
            pic = f"{move:02d}"
            obs = bm.obs(o["status"])
            inp = results + [{"type": "user_input", "content": [
                {"type": "text", "text": f"Result of move {move}. obs.json: " + json.dumps(obs)}, *pictures(pic)]}]
    finally:
        bar.close()
        moves_f.close()
        bill_losers(block_s=60)
        pool.shutdown(wait=False)
    att["invalid"] = invalid
    att["usage"] = usage.as_dict()
    att["wall_s"] = round(time.time() - t_att, 1)
    att["final_obs"] = bm.obs("end")
    if label is not None:
        att["success"] = label()
    with open(out / "attempts.jsonl", "a") as f:
        f.write(json.dumps(att) + "\n")
    log(f"end: {att['end']} after {att['moves']} moves, {usage.calls} calls, input {usage.inp:,} (cached {usage.cached:,}), "
        f"output {usage.out:,}, api ${usage.cost:.2f}, {att['wall_s']} s, success={att['success']} | {out}")
    return att


def make_depth(a, rig, log=lambda m: print(m, file=sys.stderr)):
    """Wrist stereo depth for deproject (live cameras only; --no-depth turns it off). None if not available."""
    if a.cams != "live" or not getattr(a, "depth", True):
        return None
    try:
        import depth_stereo
        d = depth_stereo.WristDepth.from_file(rig=rig)
        log(f"depth: deproject on the {' and '.join(d.sd)} wrist camera(s) ({d.engine})")
        return d
    except Exception as e:  # noqa: BLE001
        log(f"depth OFF: {type(e).__name__}: {e}")
        return None


def ask_operator(bar_holder):
    def confirm(text):
        sys.stderr.write("\n")
        a = input(f"{text}\n  Enter = run, s = skip this command, q = stop the attempt: ").strip().lower()
        return "stop" if a.startswith("q") else "skip" if a.startswith("s") else "go"
    return confirm


def label_operator():
    a = input("\nDid the task succeed? [y/n/Enter = not judged]: ").strip().lower()
    return True if a.startswith("y") else False if a.startswith("n") else None


def fake_arms(rig):
    """Two fake arms, grippers pointing down, pinch 20 cm above the table, 25 cm in front of the bases' midline."""
    arms = {}
    for a, y in (("left", 0.25), ("right", -0.25)):
        pose0 = rig.to_base(a, [0.25, y, rig.c["table_z"] + 0.20], rg.tool_R(0, 90))
        arms[a] = hw.FakeArm(pose0=tuple(pose0), width0=rig.c["gripper_open_m"])
    return arms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", required=True, help="what Claude should do, in plain words")
    ap.add_argument("--robot", choices=["fake", "piper"], default="fake")
    ap.add_argument("--execute", action="store_true", help="piper: really move the arms (default: dry run)")
    ap.add_argument("--confirm", choices=["each", "none"], default="each", help="with --execute: Enter before every motion")
    ap.add_argument("--cams", choices=["synthetic", "live"], default="synthetic")
    ap.add_argument("--depth", action=argparse.BooleanOptionalAction, default=True,
                    help="wrist stereo depth for deproject (live cameras; needs stereo + hand-eye in the calibration file)")
    ap.add_argument("--rig", default=str(HERE / "rig.json"))
    ap.add_argument("--model", default="claude-opus-5-5")
    ap.add_argument("--provider", choices=["plan", "api"], default="plan",
                    help="plan: Claude Code CLI on your Claude plan login (no key); api: key file + anthropic SDK")
    ap.add_argument("--effort", default="high", choices=["low", "medium", "high", "xhigh", "max"])
    ap.add_argument("--max-moves", type=int, default=30)
    ap.add_argument("--max-api-usd", type=float, default=3.0)
    ap.add_argument("--hedge-s", type=float, default=90.0, help="resend a call that has not answered after this (0 = never)")
    ap.add_argument("--run", default=time.strftime("%Y%m%d_%H%M%S"))
    a = ap.parse_args()

    rig_path = Path(a.rig)
    if not rig_path.exists():
        if a.robot == "piper":
            sys.exit(f"{rig_path} not found: cp rig.example.json rig.json and fill in your measurements (TODO.md C)")
        rig_path = HERE / "rig.example.json"
    rig = rg.Rig.load(rig_path)
    out = HERE / "runs" / a.run
    out.mkdir(parents=True, exist_ok=True)
    (out / "args.json").write_text(json.dumps({**vars(a), "rig_file": str(rig_path)}, indent=1))
    (out / "rig.json").write_text(json.dumps(rig.c, indent=1))

    if a.provider == "plan":
        import claude_cli_client
        client = claude_cli_client.Client(a.model)   # `claude -p` on the Claude plan login; no key file
    else:
        import anthropic_client
        client = anthropic_client.Client(a.model)    # reads the key file; refuses a model without a price
    cams = hw.Synthetic(KEYS, 360, 480) if a.cams == "synthetic" else \
        hw.LiveCams({k: rig.c["cams"][k] for k in KEYS}, streams=rig.c.get("cam_streams"))
    confirm, label, dry = None, None, True
    if a.robot == "fake":
        arms = fake_arms(rig)
        dry = False                                   # the fake arms do "move"; the pictures are synthetic anyway
    else:
        real = {k: hw.PiperX(channel=rig.arms[k]["can"]) for k in ("left", "right")}
        label = label_operator
        if a.execute:
            for k, arm in real.items():
                arm.enable(rig.c["speed_percent"])
            print(f"ARMS ENABLED at {rig.c['speed_percent']}% speed. E-stop in reach. Ctrl+C stops after the current "
                  f"step (<= {rig.c['segment_m'] * 100:.0f} cm); the arms then hold their pose.", file=sys.stderr)
            arms, dry = real, False
            confirm = ask_operator(None) if a.confirm == "each" else None
        else:   # dry run: real start poses and gripper widths, commands go to fake arms
            arms = {}
            for k, arm in real.items():
                w = arm.gripper_width()           # 0.0 = closed is a real reading, only None means unknown
                arms[k] = hw.FakeArm(pose0=tuple(arm.pose()), width0=rig.c["gripper_open_m"] if w is None else w)
    bm = bm_.Bimanual(rig, arms, confirm=confirm, depth=make_depth(a, rig))
    cfg = Config(task=a.task, model=a.model, effort=a.effort, max_moves=a.max_moves, max_api_usd=a.max_api_usd,
                 hedge_s=a.hedge_s, dry=dry)
    (out / "config.json").write_text(json.dumps(asdict(cfg), indent=1))
    try:
        run(bm, cams, client, cfg, out, log=lambda m: print(m, file=sys.stderr), label=label)
    except KeyboardInterrupt:
        print("\nCtrl+C: stopped. The arms hold their last pose (never disabled).", file=sys.stderr)
    finally:
        cams.close()


if __name__ == "__main__":
    main()
