#!/usr/bin/env python3
"""Localhost web page to drive the arms with Claude: task box, live stats, command list, camera views every few s.

  .venv/bin/python web_control.py                                   # real arms + live cameras, http://127.0.0.1:8780
  .venv/bin/python web_control.py --robot fake --cams synthetic     # page only, nothing moves

Auto mode: motions run without asking; STOP ends the task before the next command (the arm finishes its current
<= 5 cm step and holds). Claude may send up to --batch commands per answer. Arms are enabled only by the page's
"Enable arms" button and are never disabled here. Standard library HTTP server, bound to 127.0.0.1 by default
(no login: do not use --host 0.0.0.0 on a shared network). Each task is logged in runs/<time>_web<N>/.
"""
import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import bimanual as bm_
import hw
import rig as rg
import run_claude as rc

HERE = Path(__file__).resolve().parent


class Controller:
    def __init__(self, a):
        self.a, self.lock = a, threading.Lock()
        rig_path = Path(a.rig)
        if not rig_path.exists():
            if a.robot == "piper":
                raise SystemExit(f"{rig_path} not found: generate it (rig_calib.py claude -o rig.json)")
            rig_path = HERE / "rig.example.json"
        self.rig = rg.Rig.load(rig_path)
        self.cams = hw.Synthetic(rc.KEYS, 360, 480) if a.cams == "synthetic" else \
            hw.LiveCams({k: self.rig.c["cams"][k] for k in rc.KEYS}, streams=self.rig.c.get("cam_streams"))
        if a.robot == "fake":
            self.arms, enabled = rc.fake_arms(self.rig), True
        else:
            self.arms, enabled = {k: hw.PiperX(channel=self.rig.arms[k]["can"]) for k in ("left", "right")}, False
        self.bm = bm_.Bimanual(self.rig, self.arms, confirm=self.confirm, depth=rc.make_depth(a, self.rig))
        if a.provider == "plan":
            import claude_cli_client
            client = claude_cli_client.Client(a.model, batch=a.batch)
        else:
            import anthropic_client
            client = anthropic_client.Client(a.model)
        self.client = client
        self._create, self._execute = client.create, self.bm.execute
        client.create, self.bm.execute = self._hook_create, self._hook_execute
        self.pending_stop = False
        self.s = {"robot": a.robot, "model": a.model, "effort": a.effort, "batch": a.batch, "auto": True,
                  "speed_percent": self.rig.c["speed_percent"], "enabled": enabled, "busy": False, "phase": "idle",
                  "task": None, "task_n": 0, "started": None, "moves": 0, "max_moves": a.max_moves, "turns": 0,
                  "cost": 0.0, "answers_s": [], "said": "", "commands": [], "obs": None, "log": [], "history": [],
                  "run": None, "note": "Enable the arms, then send a task." if not enabled else "Send a task."}
        try:
            self.s["obs"] = self.bm.obs("start")
        except Exception as e:  # noqa: BLE001
            self.s["note"] = f"could not read the arms: {e}"

    # ----------------------------------------------------------------- hooks into run_claude.run
    def _set(self, **kw):
        with self.lock:
            self.s.update(kw)

    def log(self, m):
        with self.lock:
            self.s["log"] = (self.s["log"] + [time.strftime("%H:%M:%S ") + m.strip()])[-300:]

    def _hook_create(self, *args, **kw):
        self._set(phase="thinking")
        t = time.time()
        ix = self._create(*args, **kw)
        said = " ".join(c.text for st in (ix.steps or []) if st.type == "model_output" for c in (st.content or [])
                        if getattr(c, "text", None))
        n = sum(1 for st in (ix.steps or []) if st.type == "function_call")
        with self.lock:
            self.s["turns"] += 1
            self.s["answers_s"] = self.s["answers_s"] + [round(time.time() - t, 1)]
            self.s["cost"] += float(getattr(ix.usage, "cost_usd", 0.0) or 0.0)
            self.s["said"] = said
            self.s["phase"] = f"running {n} command{'s' if n != 1 else ''}"
        return ix

    def _hook_execute(self, name, args):
        self._set(phase=f"moving: {name}")
        t = time.time()
        o = self._execute(name, args)
        try:
            obs = self.bm.obs(o["status"])
        except Exception as e:  # noqa: BLE001
            obs = {"error": str(e)}
        with self.lock:
            self.s["moves"] += 1
            self.s["commands"] = (self.s["commands"] + [{"t": time.strftime("%H:%M:%S"), "name": name, "args": args,
                                                          "status": o["status"], "error": o.get("error", ""),
                                                          "s": round(time.time() - t, 1)}])[-40:]
            self.s["obs"] = obs
        return o

    def confirm(self, text):
        return "stop" if self.pending_stop else "go"

    # ----------------------------------------------------------------- actions from the page
    def enable(self):
        if self.s["enabled"]:
            return "already enabled"
        for arm in self.arms.values():
            arm.enable(self.rig.c["speed_percent"])
        self._set(enabled=True, note="Arms enabled. Send a task.")
        self.log(f"ARMS ENABLED at {self.rig.c['speed_percent']}% speed (never disabled here)")
        return "enabled"

    def stop(self):
        if self.s["busy"]:
            self.pending_stop = True
            self._set(phase="stopping", note="STOP: no further command runs; the arm finishes its current step and holds.")
            self.log("STOP pressed")
        return "ok"

    def task(self, text):
        text = (text or "").strip()
        with self.lock:
            if not text:
                return "empty task"
            if self.s["busy"]:
                return "a task is running"
            if not self.s["enabled"]:
                return "press Enable arms first"
            self.s["task_n"] += 1
            n = self.s["task_n"]
            self.s.update(busy=True, task=text, started=time.time(), moves=0, turns=0, cost=0.0, answers_s=[], said="",
                          commands=[], phase="thinking", note="")
        self.pending_stop = False
        threading.Thread(target=self._work, args=(n, text), daemon=True).start()
        return "started"

    def _work(self, n, text):
        a = self.a
        self.bm.stopped = None
        out = HERE / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_web{n}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "rig.json").write_text(json.dumps(self.rig.c, indent=1))
        self._set(run=str(out.relative_to(HERE)))
        self.log(f"=== task {n}: {text}")
        cfg = rc.Config(task=text, model=a.model, effort=a.effort, max_moves=a.max_moves, max_api_usd=a.max_api_usd,
                        hedge_s=0.0, dry=False, batch=a.batch)
        try:
            att = rc.run(self.bm, self.cams, self.client, cfg, out, log=self.log)
            end, note = att["end"], f"task {n} ended: {att['end']} after {att['moves']} moves"
        except Exception as e:  # noqa: BLE001
            end, note = "crash", f"task {n} failed: {type(e).__name__}: {str(e)[:200]}"
            self.log(note)
        with self.lock:
            self.s["history"] = (self.s["history"] + [{"n": n, "task": text, "end": end, "moves": self.s["moves"],
                                                      "cost": round(self.s["cost"], 2),
                                                      "wall_s": round(time.time() - self.s["started"])}])[-20:]
            self.s.update(busy=False, phase="idle", note=note + ". Send the next task.")

    def state(self):
        with self.lock:
            s = dict(self.s)
        s["elapsed_s"] = round(time.time() - s["started"]) if s["busy"] and s["started"] else None
        s["log"] = s["log"][-60:]
        return s

    def jpeg(self, key, width=480):
        img = np.asarray(self.cams.read(key), np.uint8)
        h, w = img.shape[:2]
        img = cv2.resize(img, (width, round(h * width / w)), interpolation=cv2.INTER_AREA)
        return cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


PAGE = r"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>Claude - Piper</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#f4f4f2;color:#222}
header{background:#222;color:#fff;padding:8px 14px;display:flex;gap:18px;align-items:center;flex-wrap:wrap}
header b{font-size:17px} .pill{padding:2px 9px;border-radius:10px;background:#555;font-size:13px}
.ok{background:#2e7d32}.warn{background:#b26a00}.bad{background:#b71c1c}
main{display:grid;grid-template-columns:minmax(380px,1fr) minmax(380px,1.1fr);gap:12px;padding:12px}
.card{background:#fff;border-radius:8px;padding:10px 12px;box-shadow:0 1px 3px #0002}
h3{margin:0 0 8px;font-size:14px;text-transform:uppercase;color:#666;letter-spacing:.04em}
#taskrow{display:flex;gap:6px} #task{flex:1;font-size:15px;padding:8px} button{font-size:14px;padding:8px 12px;cursor:pointer}
#stop{background:#c62828;color:#fff;border:0;font-weight:bold} #enable{background:#2e7d32;color:#fff;border:0}
.stats{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}.stat{background:#f6f6f6;border-radius:6px;padding:6px}
.stat .v{font-size:20px;font-weight:600}.stat .k{font-size:11px;color:#777}
table{width:100%;border-collapse:collapse;font-size:12.5px} td{padding:3px 4px;border-bottom:1px solid #eee;vertical-align:top}
.st-ok{color:#2e7d32}.st-refused,.st-not_run,.st-skipped{color:#b26a00}.st-error,.st-grasp_failed,.st-not_reached{color:#b71c1c}
#cams{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px} #cams img{width:100%;border-radius:4px;background:#ddd}
#cams div{font-size:11px;color:#666;text-align:center} pre{font-size:11.5px;max-height:220px;overflow:auto;background:#fafafa;margin:0;padding:6px}
#said{font-style:italic;min-height:1.2em} .arm{font-size:13px}
</style></head><body>
<header><b>Claude &rarr; Piper X</b><span id="phase" class="pill">-</span><span id="en" class="pill">-</span>
<span id="cfg" class="pill"></span><span id="note"></span></header>
<main>
<div style="display:flex;flex-direction:column;gap:12px">
 <div class="card"><h3>Task</h3>
  <div id="taskrow"><input id="task" placeholder="Type a task and press Enter" autofocus>
  <button onclick="send()">Send</button><button id="stop" onclick="post('/stop')">STOP</button></div>
  <div style="margin-top:8px;display:flex;gap:8px;align-items:center"><button id="enable" onclick="post('/enable')">Enable arms</button>
  <span style="font-size:12px;color:#666">Auto mode: motions run without asking. STOP ends the task before the next command; power switch = e-stop.</span></div>
  <div style="margin-top:8px"><b id="curtask"></b></div><div id="said"></div></div>
 <div class="card"><h3>Stats</h3><div class="stats">
  <div class="stat"><div class="v" id="moves">-</div><div class="k">commands run</div></div>
  <div class="stat"><div class="v" id="turns">-</div><div class="k">Claude answers</div></div>
  <div class="stat"><div class="v" id="ans">-</div><div class="k">last / avg answer s</div></div>
  <div class="stat"><div class="v" id="el">-</div><div class="k">task time</div></div>
  <div class="stat"><div class="v" id="cost">-</div><div class="k">API-equiv $ (plan)</div></div>
  <div class="stat"><div class="v" id="okr">-</div><div class="k">ok / refused / other</div></div>
  <div class="stat" style="grid-column:span 2"><div class="arm" id="arms">-</div><div class="k">arms (world m, pinch point)</div></div>
 </div></div>
 <div class="card"><h3>Commands (newest first)</h3><table id="cmds"></table></div>
</div>
<div style="display:flex;flex-direction:column;gap:12px">
 <div class="card"><h3>Cameras <span style="font-weight:normal;text-transform:none">(every <span id="camint">3</span> s)</span></h3>
  <div id="cams"><div><img id="c0"><br>external</div><div><img id="c1"><br>left wrist</div><div><img id="c2"><br>right wrist</div></div></div>
 <div class="card"><h3>Log</h3><pre id="log"></pre></div>
 <div class="card"><h3>Earlier tasks</h3><table id="hist"></table></div>
</div></main>
<script>
const $=id=>document.getElementById(id);
function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})}).then(r=>r.json()).then(j=>{if(j.msg)$('note').textContent=j.msg;tick()})}
function send(){const t=$('task').value.trim();if(!t)return;post('/task',{text:t}).then(()=>{$('task').value=''})}
$('task').addEventListener('keydown',e=>{if(e.key==='Enter')send()});
function esc(s){return String(s).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]))}
function fmt(s){if(s==null)return '-';const m=Math.floor(s/60);return m?m+'m'+String(s%60).padStart(2,'0'):s+'s'}
function tick(){fetch('/state').then(r=>r.json()).then(s=>{
 $('phase').textContent=s.phase;$('phase').className='pill '+(s.phase==='idle'?'':s.phase.startsWith('stop')?'bad':'warn');
 $('en').textContent=s.enabled?('arms enabled '+s.speed_percent+'%'):'arms NOT enabled';$('en').className='pill '+(s.enabled?'ok':'bad');
 $('enable').disabled=s.enabled;$('cfg').textContent=s.robot+' | '+s.model+' '+s.effort+' | batch '+s.batch;
 $('note').textContent=s.note||'';$('curtask').textContent=s.task?('Task '+s.task_n+': '+s.task):'';
 $('said').textContent=s.said?('Claude: '+s.said):'';
 $('moves').textContent=s.moves+' / '+s.max_moves;$('turns').textContent=s.turns;
 const a=s.answers_s;$('ans').textContent=a.length?(a[a.length-1]+' / '+(a.reduce((x,y)=>x+y,0)/a.length).toFixed(0)):'-';
 $('el').textContent=fmt(s.elapsed_s);$('cost').textContent='$'+s.cost.toFixed(2);
 const c=s.commands,ok=c.filter(x=>x.status==='ok').length,rf=c.filter(x=>x.status==='refused').length;
 $('okr').textContent=ok+' / '+rf+' / '+(c.length-ok-rf);
 if(s.obs&&s.obs.left){$('arms').innerHTML=['left','right'].map(k=>{const o=s.obs[k];return '<b>'+k+'</b> '+o.pinch.map(v=>v.toFixed(3)).join(', ')+
  ' &nbsp;pitch '+o.pitch_deg+'&deg; grip '+o.gripper_cm+' cm'+(o.holding?' HOLDING':'')}).join('<br>')+'<br>apart '+s.obs.grippers_apart_cm+' cm'}
 $('cmds').innerHTML=c.slice().reverse().map(x=>'<tr><td>'+x.t+'</td><td><b>'+x.name+'</b> '+esc(JSON.stringify(x.args))+
  '</td><td class="st-'+x.status+'">'+x.status+(x.error?'<br><small>'+esc(x.error.slice(0,120))+'</small>':'')+'</td><td>'+x.s+'s</td></tr>').join('');
 $('log').textContent=s.log.join('\n');$('log').scrollTop=1e9;
 $('hist').innerHTML=s.history.slice().reverse().map(h=>'<tr><td>'+h.n+'</td><td>'+esc(h.task)+'</td><td>'+h.end+'</td><td>'+h.moves+' cmds</td><td>'+fmt(h.wall_s)+'</td><td>$'+h.cost+'</td></tr>').join('');
}).catch(()=>{$('phase').textContent='server not reachable';$('phase').className='pill bad'})}
const CAM_MS=3000;$('camint').textContent=CAM_MS/1000;
function cams(){const t=Date.now();['external','left_wrist','right_wrist'].forEach((k,i)=>{$('c'+i).src='/cam/'+k+'.jpg?t='+t})}
setInterval(tick,1000);setInterval(cams,CAM_MS);tick();cams();
</script></body></html>"""


def make_handler(ctl):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _json(self, o, code=200):
            self._send(code, json.dumps(o, default=float).encode(), "application/json")

        def do_GET(self):
            p = self.path.split("?")[0]
            if p == "/":
                return self._send(200, PAGE.encode(), "text/html; charset=utf-8")
            if p == "/state":
                return self._json(ctl.state())
            if p.startswith("/cam/") and p.endswith(".jpg") and p[5:-4] in rc.KEYS:
                try:
                    return self._send(200, ctl.jpeg(p[5:-4]), "image/jpeg")
                except Exception as e:  # noqa: BLE001
                    return self._json({"msg": str(e)}, 503)
            self._json({"msg": "not found"}, 404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            try:
                if self.path == "/task":
                    return self._json({"msg": ctl.task(body.get("text"))})
                if self.path == "/stop":
                    return self._json({"msg": ctl.stop()})
                if self.path == "/enable":
                    return self._json({"msg": ctl.enable()})
            except Exception as e:  # noqa: BLE001
                return self._json({"msg": f"{type(e).__name__}: {e}"}, 500)
            self._json({"msg": "not found"}, 404)
    return H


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
    ap.add_argument("--max-moves", type=int, default=30)
    ap.add_argument("--max-api-usd", type=float, default=10.0, help="per task; on the plan this is API-equivalent $")
    ap.add_argument("--batch", type=int, default=4, help="commands Claude may send per answer")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8780)
    a = ap.parse_args()
    ctl = Controller(a)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(ctl))
    print(f"open http://{a.host}:{a.port}  ({a.robot}, auto, batch {a.batch}); Ctrl+C stops the server "
          f"(the arms hold their pose)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctl.cams.close()


if __name__ == "__main__":
    main()
