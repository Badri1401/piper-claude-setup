#!/usr/bin/env python3
"""Small window: type a task, Claude Opus (plan login, `claude -p`) does it on the arms; type the next one.

--auto (default): motions run without asking; STOP ends the task before the next command (the arm finishes the
current <= 5 cm step and holds). --no-auto: every motion waits for RUN / Skip / STOP. Claude may send up to --batch
commands per answer (run in order, the batch stops at the first one that is not ok).
The arms are enabled only when you press "Enable arms" (at rig.json speed_percent) and are never disabled: on Stop
they hold their pose. Each task is a fresh attempt logged in runs/<time>_win<N>/ like run_claude.py.

  .venv/bin/python prompt_window.py                                 # real arms + live cameras (needs rig.json)
  .venv/bin/python prompt_window.py --robot fake --cams synthetic   # window only, nothing moves
"""
import argparse
import json
import queue
import sys
import threading
import time
import tkinter as tk
from pathlib import Path

import bimanual as bm_
import hw
import rig as rg
import run_claude as rc

HERE = Path(__file__).resolve().parent


class Window:
    def __init__(self, a):
        self.a, self.q, self.answer, self.ans_ev = a, queue.Queue(), None, threading.Event()
        self.busy, self.pending_stop, self.n = False, False, 0
        rig_path = Path(a.rig)
        if not rig_path.exists():
            if a.robot == "piper":
                sys.exit(f"{rig_path} not found: generate it (rig_calib.py claude -o rig.json)")
            rig_path = HERE / "rig.example.json"
        self.rig = rg.Rig.load(rig_path)
        self.cams = hw.Synthetic(rc.KEYS, 360, 480) if a.cams == "synthetic" else \
            hw.LiveCams({k: self.rig.c["cams"][k] for k in rc.KEYS}, streams=self.rig.c.get("cam_streams"))
        if a.robot == "fake":
            self.arms, self.enabled = rc.fake_arms(self.rig), True
        else:
            self.arms = {k: hw.PiperX(channel=self.rig.arms[k]["can"]) for k in ("left", "right")}
            self.enabled = False
        self.bm = bm_.Bimanual(self.rig, self.arms, confirm=self.confirm, depth=rc.make_depth(a, self.rig))
        if a.provider == "plan":
            import claude_cli_client
            self.client = claude_cli_client.Client(a.model, batch=a.batch)
        else:
            import anthropic_client
            self.client = anthropic_client.Client(a.model)

        self.root = r = tk.Tk()
        r.title(f"Claude -> Piper ({a.robot}, {'AUTO' if a.auto else 'RUN per move'}, batch {a.batch})")
        r.geometry("720x460")
        self.log_w = tk.Text(r, height=16, wrap="word", font=("DejaVu Sans Mono", 9))
        self.log_w.pack(fill="both", expand=True, padx=4, pady=4)
        self.status = tk.Label(r, text="", anchor="w", font=("DejaVu Sans", 11, "bold"))
        self.status.pack(fill="x", padx=4)
        row = tk.Frame(r); row.pack(fill="x", padx=4, pady=2)
        self.entry = tk.Entry(row, font=("DejaVu Sans", 11))
        self.entry.pack(side="left", fill="x", expand=True)
        self.entry.bind("<Return>", lambda e: self.send())
        self.send_b = tk.Button(row, text="Send task", command=self.send)
        self.send_b.pack(side="left", padx=2)
        row2 = tk.Frame(r); row2.pack(fill="x", padx=4, pady=4)
        self.en_b = tk.Button(row2, text=f"Enable arms ({self.rig.c['speed_percent']}%)", command=self.enable)
        self.en_b.pack(side="left")
        self.run_b = tk.Button(row2, text="RUN move", bg="#9c9", command=lambda: self.reply("go"), state="disabled")
        self.skip_b = tk.Button(row2, text="Skip", command=lambda: self.reply("skip"), state="disabled")
        self.stop_b = tk.Button(row2, text="STOP task", bg="#e99", command=self.stop)
        for b in (self.stop_b, self.skip_b, self.run_b):
            b.pack(side="right", padx=2)
        if self.enabled:
            self.en_b.config(state="disabled", text="fake arms")
        self.set_status("Enable the arms, then type a task." if not self.enabled else "Type a task.")
        r.after(100, self.pump)
        r.protocol("WM_DELETE_WINDOW", self.close)

    # ------------------------------------------------------------------ UI (main thread only)
    def pump(self):
        while True:
            try:
                kind, val = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.log_w.insert("end", val + "\n"); self.log_w.see("end")
            elif kind == "status":
                self.status.config(text=val)
            elif kind == "confirm":
                self.log_w.insert("end", "\nMOTION: " + val + "\n"); self.log_w.see("end")
                self.status.config(text="Motion waiting: RUN / Skip / STOP", fg="#a00")
                self.run_b.config(state="normal"); self.skip_b.config(state="normal")
                self.root.bell()
            elif kind == "done":
                self.busy = False
                self.send_b.config(state="normal"); self.entry.config(state="normal")
                self.status.config(text=val, fg="black")
        self.root.after(100, self.pump)

    def log(self, m):
        self.q.put(("log", m))

    def set_status(self, m):
        self.q.put(("status", m))

    def reply(self, ans):
        self.run_b.config(state="disabled"); self.skip_b.config(state="disabled")
        self.status.config(text={"go": "running move ...", "skip": "skipped", "stop": "stopping"}[ans], fg="black")
        self.answer = ans
        self.ans_ev.set()

    def stop(self):
        if self.run_b["state"] == "normal":
            self.reply("stop")
        elif self.busy:
            self.pending_stop = True
            self.set_status("STOPPING: no further command runs (the current step finishes, then the arm holds)")

    def enable(self):
        try:
            for arm in self.arms.values():
                arm.enable(self.rig.c["speed_percent"])
        except Exception as e:  # noqa: BLE001
            self.log(f"enable failed: {e}")
            return
        self.enabled = True
        self.en_b.config(state="disabled", text=f"ARMS ENABLED {self.rig.c['speed_percent']}%")
        self.log(f"ARMS ENABLED at {self.rig.c['speed_percent']}% speed. E-stop in reach. They are never disabled here.")
        self.set_status("Type a task.")

    def send(self):
        task = self.entry.get().strip()
        if not task or self.busy:
            return
        if not self.enabled:
            self.set_status("Press 'Enable arms' first.")
            return
        self.busy, self.pending_stop = True, False
        self.send_b.config(state="disabled"); self.entry.delete(0, "end"); self.entry.config(state="disabled")
        self.n += 1
        self.log(f"\n=== task {self.n}: {task}")
        threading.Thread(target=self.work, args=(task,), daemon=True).start()

    def close(self):
        if self.busy:
            self.pending_stop = True
            self.answer = "stop"; self.ans_ev.set()
        try:
            self.cams.close()
        finally:
            self.root.destroy()

    # ------------------------------------------------------------------ worker thread
    def confirm(self, text):
        if self.pending_stop:
            return "stop"
        if self.a.auto:
            self.log("MOTION: " + text)
            return "go"
        self.ans_ev.clear()
        self.q.put(("confirm", text))
        self.ans_ev.wait()
        return self.answer

    def work(self, task):
        a = self.a
        self.bm.stopped = None
        out = HERE / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_win{self.n}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "rig.json").write_text(json.dumps(self.rig.c, indent=1))
        cfg = rc.Config(task=task, model=a.model, effort=a.effort, max_moves=a.max_moves, max_api_usd=a.max_api_usd,
                        hedge_s=a.hedge_s, dry=False, batch=a.batch)
        self.set_status("Claude is looking and thinking ...")
        try:
            att = rc.run(self.bm, self.cams, self.client, cfg, out, log=self.log)
            msg = f"task {self.n} ended: {att['end']} after {att['moves']} moves. Type the next task."
        except Exception as e:  # noqa: BLE001
            msg = f"task {self.n} failed: {type(e).__name__}: {str(e)[:200]}"
            self.log(msg)
        self.q.put(("done", msg))

    def mainloop(self):
        self.root.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", choices=["fake", "piper"], default="piper")
    ap.add_argument("--cams", choices=["synthetic", "live"], default="live")
    ap.add_argument("--depth", action=argparse.BooleanOptionalAction, default=True,
                    help="wrist stereo depth for deproject (live cameras; needs stereo + hand-eye in the calibration file)")
    ap.add_argument("--rig", default=str(HERE / "rig.json"))
    ap.add_argument("--provider", choices=["plan", "api"], default="plan")
    ap.add_argument("--model", default="claude-opus-5-5")
    ap.add_argument("--effort", default="high", choices=["low", "medium", "high", "xhigh", "max"])
    ap.add_argument("--max-moves", type=int, default=25)
    ap.add_argument("--auto", action=argparse.BooleanOptionalAction, default=True,
                    help="run motions without RUN clicks (STOP still works between commands)")
    ap.add_argument("--batch", type=int, default=4, help="commands Claude may send per answer")
    ap.add_argument("--max-api-usd", type=float, default=10.0, help="per task; on the plan this is API-equivalent $")
    ap.add_argument("--hedge-s", type=float, default=0.0, help="resend an unanswered call after this (0 = never)")
    Window(ap.parse_args()).mainloop()


if __name__ == "__main__":
    main()
