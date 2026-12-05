"""Claude through the Claude Code CLI (`claude -p`) on the user's Claude plan login: no API key file.

Same surface as anthropic_client.Client (create -> id, steps, usage), so run_claude.run drives it unchanged.
Each create() runs one `claude -p` process:
  - no built-in tools (--tools ""), no MCP servers, no user/project settings or hooks, a fixed empty working folder
    (~/.cache/claude_piper_cli, so no CLAUDE.md is picked up), our own system prompt;
  - the robot commands go in the system prompt; the answer is forced into ONE command by --json-schema
    ({"say", "name", "arguments"}), returned as one function_call step (arguments are checked by bimanual.py);
  - the conversation lives in the CLI's own session files: the returned id is the session id, and the next turn
    runs --resume <id> --fork-session, so hedged duplicate calls each fork their own copy and never disturb each other;
  - tool results go back as text ("Result of your command <name>: {...}"), pictures as image blocks.
Cost: the CLI's total_cost_usd is the API-equivalent price of the whole SESSION so far (a resumed / forked session
carries its parent's total: seen 2026-12-05, 17 calls rising 0.06 -> 1.26), so each call is charged the difference to
its parent's total. On a plan nothing is billed per call; the runner's $ cap still counts it (a usage brake).

Self-check (no network, no CLI): python claude_cli_client.py
"""
import json
import os
import shutil
import subprocess
import uuid
from types import SimpleNamespace as NS

WORKDIR = os.path.expanduser("~/.cache/claude_piper_cli")
EFFORTS = {"minimal": "low", "low": "low", "medium": "medium", "high": "high", "xhigh": "xhigh", "max": "max"}

SYSTEM = """You control a bimanual robot (two Piper X arms) through commands. The user message describes the rig, \
the task, the pictures and obs.json. Each turn, answer as structured output with 1 to {batch} commands:
  {{"say": "<one short sentence: what you see and why>", "commands": [{{"name": "<command>", "arguments": {{...}}}}, ...]}}
They run in order; the results, new pictures and obs.json come back in the next user message.
Commands (name, what it does, JSON schema of its arguments):
"""


def schema(tools, batch=1):
    cmd = {"type": "object", "additionalProperties": False, "required": ["name", "arguments"],
           "properties": {"name": {"type": "string", "enum": [t["name"] for t in tools]}, "arguments": {"type": "object"}}}
    return {"type": "object", "additionalProperties": False, "required": ["say", "commands"],
            "properties": {"say": {"type": "string"},
                           "commands": {"type": "array", "minItems": 1, "maxItems": batch, "items": cmd}}}


def system_prompt(tools, batch=1):
    return SYSTEM.format(batch=batch) + "\n".join(f"- {t['name']}: {t['description']}\n  arguments: {json.dumps(t['parameters'])}"
                              for t in tools)


def to_content(inp):
    """Runner input -> content blocks of ONE user message (results as text first, then text and pictures in order)."""
    res, parts = [], []
    for it in inp:
        if it["type"] == "function_result":
            res.append({"type": "text", "text": f"Result of your command {it['name']}: {it['result']}"})
        else:
            for p in (it["content"] if it["type"] == "user_input" else [it]):
                if p["type"] == "text":
                    parts.append({"type": "text", "text": p["text"]})
                elif p["type"] == "image":
                    parts.append({"type": "image", "source": {"type": "base64", "media_type": p["mime_type"],
                                                              "data": p["data"]}})
                else:
                    raise ValueError(f"unsupported input item {p['type']}")
    return res + parts


def parse(result, base_cost=0.0):
    """The CLI's final `result` event -> (session_id, steps, usage)."""
    if result.get("is_error") or result.get("subtype") != "success":
        raise RuntimeError(f"claude CLI: {result.get('subtype')}: {str(result.get('result') or result.get('errors'))[:300]}")
    so = result.get("structured_output")
    steps = []
    if isinstance(so, dict) and so.get("say"):
        steps.append(NS(type="model_output", content=[NS(text=str(so["say"]))]))
    cmds = so.get("commands") if isinstance(so, dict) else None
    for c in cmds if isinstance(cmds, list) else []:
        if isinstance(c, dict) and isinstance(c.get("name"), str) and isinstance(c.get("arguments"), dict):
            steps.append(NS(type="function_call", id="cli_" + uuid.uuid4().hex[:12], name=c["name"],
                            arguments=c["arguments"]))
    if not steps:
        steps.append(NS(type="model_output", content=[NS(text=f"[no command: {str(result.get('result'))[:300]}]")]))
    u = result.get("usage") or {}
    i, cr, cc = (int(u.get(k) or 0) for k in ("input_tokens", "cache_read_input_tokens", "cache_creation_input_tokens"))
    usage = NS(total_input_tokens=i + cr + cc, total_cached_tokens=cr, total_output_tokens=int(u.get("output_tokens") or 0),
               total_thought_tokens=0, cost_usd=max(0.0, float(result.get("total_cost_usd") or 0.0) - base_cost))
    return result["session_id"], steps, usage


class Client:
    def __init__(self, model, run=None, timeout_s=900, claude="claude", batch=1):
        self.model, self.timeout_s, self.batch = model, timeout_s, batch
        self.total = {}             # session id -> its cumulative total_cost_usd
        if run is None:
            exe = shutil.which(claude)
            if exe is None:
                raise RuntimeError("`claude` (Claude Code CLI) not found on PATH; install it and run `claude` once to log in")
            os.makedirs(WORKDIR, exist_ok=True)
            run = lambda cmd, stdin: subprocess.run([exe, *cmd[1:]], input=stdin, capture_output=True, text=True,  # noqa: E731
                                                    timeout=self.timeout_s, cwd=WORKDIR)
        self.run = run

    def create(self, tools, input, previous_interaction_id=None, generation_config=None):
        level = (generation_config or {}).get("thinking_level")
        effort = "high" if level is None else EFFORTS.get(level)
        if effort is None:
            raise ValueError(f"unsupported thinking_level {level!r}")
        cmd = ["claude", "-p", "--model", self.model, "--effort", effort,
               "--input-format", "stream-json", "--output-format", "stream-json", "--verbose",
               "--tools", "", "--strict-mcp-config", "--setting-sources", "",
               "--system-prompt", system_prompt(tools, self.batch), "--json-schema", json.dumps(schema(tools, self.batch))]
        if previous_interaction_id:
            cmd += ["--resume", previous_interaction_id, "--fork-session"]
        msg = {"type": "user", "message": {"role": "user", "content": to_content(input)}}
        p = self.run(cmd, json.dumps(msg) + "\n")
        result = None
        for line in (p.stdout or "").splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("type") == "result":
                result = d
        if result is None:
            raise RuntimeError(f"claude CLI exit {p.returncode}, no result: {(p.stderr or p.stdout or '')[-300:]}")
        sid, steps, usage = parse(result, self.total.get(previous_interaction_id, 0.0))
        self.total[sid] = float(result.get("total_cost_usd") or 0.0)
        return NS(id=sid, steps=steps, usage=usage)


def demo():
    tools = [{"type": "function", "name": "move_by", "description": "d", "parameters": {"type": "object"}},
             {"type": "function", "name": "done", "description": "d", "parameters": {"type": "object"}}]
    calls = []

    def fake(cmd, stdin):
        calls.append((cmd, json.loads(stdin)))
        out = {"type": "result", "subtype": "success", "is_error": False, "session_id": f"s{len(calls)}",
               "total_cost_usd": 0.05 * len(calls), "structured_output": {"say": "go", "commands": [{"name": "move_by", "arguments": {"arm": "left"}}]},
               "usage": {"input_tokens": 10, "cache_read_input_tokens": 100, "cache_creation_input_tokens": 5,
                         "output_tokens": 7}}
        return NS(returncode=0, stdout='{"type":"system"}\n' + json.dumps(out) + "\n", stderr="")
    c = Client("claude-opus-5-5", run=fake)
    r = c.create(tools, [{"type": "text", "text": "obs"}, {"type": "image", "mime_type": "image/jpeg", "data": "QQ=="}])
    assert r.id == "s1" and [s.type for s in r.steps] == ["model_output", "function_call"]
    assert r.steps[1].name == "move_by" and r.steps[1].arguments == {"arm": "left"}
    assert r.usage.total_input_tokens == 115 and r.usage.cost_usd == 0.05
    cmd, msg = calls[0]
    assert "--resume" not in cmd and cmd[cmd.index("--tools") + 1] == "" and cmd[cmd.index("--effort") + 1] == "high"
    assert [b["type"] for b in msg["message"]["content"]] == ["text", "image"]
    r2 = c.create(tools, [{"type": "function_result", "call_id": "x", "name": "move_by", "result": '{"status": "ok"}'}],
                  previous_interaction_id=r.id, generation_config={"thinking_level": "max"})
    cmd, msg = calls[1]
    assert cmd[cmd.index("--resume") + 1] == "s1" and "--fork-session" in cmd and cmd[cmd.index("--effort") + 1] == "max"
    assert msg["message"]["content"][0]["text"].startswith("Result of your command move_by:")
    assert r2.id == "s2" and abs(r2.usage.cost_usd - 0.05) < 1e-12     # 0.10 cumulative - 0.05 parent
    bad = Client("m", run=lambda cmd, s: NS(returncode=1, stdout=json.dumps(
        {"type": "result", "subtype": "error_max_turns", "is_error": True, "session_id": "z"}), stderr=""))
    try:
        bad.create(tools, [{"type": "text", "text": "x"}])
        raise AssertionError("error result must raise (the runner retries, then ends api_error)")
    except RuntimeError:
        pass
    c4 = Client("m", batch=4, run=lambda cmd, st: calls.append((cmd, None)) or NS(returncode=0, stderr="", stdout=json.dumps(
        {"type": "result", "subtype": "success", "session_id": "b", "structured_output": {"say": "x", "commands": [
            {"name": "move_by", "arguments": {}}, {"name": "done", "arguments": {}}]}})))
    r4 = c4.create(tools, [{"type": "text", "text": "x"}])
    assert [s.name for s in r4.steps if s.type == "function_call"] == ["move_by", "done"]
    assert json.loads(calls[-1][0][calls[-1][0].index("--json-schema") + 1])["properties"]["commands"]["maxItems"] == 4
    print("claude_cli_client ok")


if __name__ == "__main__":
    demo()
