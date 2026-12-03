"""Anthropic (Claude) client with the small Interactions-API surface the runner uses (create -> id, steps, usage),
mirroring baseline/openrouter.py so the same harness can drive Claude models directly.

The conversation lives here, not on a server: each create() returns a new id whose stored history is the previous
id's history + this turn, so hedged duplicate calls never disturb each other. Key: file KB_ANTHROPIC_JSON (default
~/.config/kosha/anthropic.json), {"api_key": "sk-ant-..."}, must be chmod 600; it is passed explicitly to the SDK
(an ambient ANTHROPIC_API_KEY is never used) and never logged. The `anthropic` package is imported lazily, only
when no sdk is injected. Cost per call is computed here from PRICES ($ per million tokens); a model missing from
PRICES is refused at init, and an unknown model name in a response is priced at the most expensive rates, so the
runner's spend cap over-counts rather than under-counts. Responses with stop_reason refusal/max_tokens yield no
function_call and are not stored in history (no truncated or unpaired tool_use is sent back).

Self-check (no network): python anthropic_client.py   (copied unchanged from kosha_real/baseline @ 56dcf42)
"""
import json
import os
import uuid
from types import SimpleNamespace as NS

KEY_FILE = os.environ.get("KB_ANTHROPIC_JSON", os.path.expanduser("~/.config/kosha/anthropic.json"))

# $ per million tokens
PRICES = {
    "claude-opus-5-5": {"in": 4, "out": 20, "cache_read": 0.20, "cache_write": 5.0},
    "claude-opus-5": {"in": 5, "out": 25, "cache_read": 0.50, "cache_write": 6.25},
    "claude-opus-4-8": {"in": 5, "out": 25, "cache_read": 0.50, "cache_write": 6.25},
    "claude-sonnet-5-5": {"in": 2, "out": 10, "cache_read": 0.10, "cache_write": 2.5},
    "claude-sonnet-5": {"in": 2, "out": 10, "cache_read": 0.20, "cache_write": 2.5},
    "claude-fable-5-2": {"in": 8, "out": 40, "cache_read": 0.20, "cache_write": 10.0},
}
_MAX_RATES = {k: max(p[k] for p in PRICES.values()) for k in ("in", "out", "cache_read", "cache_write")}
EFFORTS = {"minimal": "low", "low": "low", "medium": "medium", "high": "high", "xhigh": "xhigh", "max": "max"}
BETAS = ["server-side-fallback-2026-07-01"]


def tools_anthropic(tools):
    return [{"name": t["name"], "description": t["description"], "input_schema": t["parameters"]} for t in tools]


def _part(item):
    if item["type"] == "text":
        return {"type": "text", "text": item["text"]}
    if item["type"] == "image":
        return {"type": "image", "source": {"type": "base64", "media_type": item["mime_type"], "data": item["data"]}}
    raise ValueError(f"unsupported input item {item['type']}")


def to_message(inp):
    """Runner input -> ONE user message: tool_result blocks first, then user_input / loose text and image parts in order."""
    results, parts = [], []
    for it in inp:
        if it["type"] == "function_result":
            results.append({"type": "tool_result", "tool_use_id": it["call_id"], "content": it["result"]})
        elif it["type"] == "user_input":
            parts += [_part(p) for p in it["content"]]
        else:
            parts.append(_part(it))
    return {"role": "user", "content": results + parts}


def _n(x):
    return int(x or 0)


def _price(u, rates):
    return (_n(getattr(u, "input_tokens", 0)) * rates["in"] + _n(getattr(u, "cache_read_input_tokens", 0)) * rates["cache_read"]
            + _n(getattr(u, "cache_creation_input_tokens", 0)) * rates["cache_write"]
            + _n(getattr(u, "output_tokens", 0)) * rates["out"]) / 1e6


def cost_of(response):
    """Dollar cost of one response. usage.iterations (list of per-hop entries, each with its own model, e.g. a
    server-side fallback hop) is summed when non-empty; otherwise the top-level usage is priced."""
    u = response.usage
    resp_rates = PRICES.get(getattr(response, "model", None), _MAX_RATES)
    its = getattr(u, "iterations", None)
    if its:
        return sum(_price(e, PRICES.get(getattr(e, "model", None), resp_rates)) for e in its)
    return _price(u, resp_rates)


def to_usage(response):
    u = response.usage
    i, cr, cc = (_n(getattr(u, k, 0)) for k in ("input_tokens", "cache_read_input_tokens", "cache_creation_input_tokens"))
    return NS(total_input_tokens=i + cr + cc, total_cached_tokens=cr, total_output_tokens=_n(getattr(u, "output_tokens", 0)),
              total_thought_tokens=0, cost_usd=cost_of(response))


def parse(response):
    """Response -> (steps, keep) where keep is the assistant message to store, or None when it must not be stored."""
    if response.stop_reason in ("refusal", "max_tokens"):
        cat = getattr(getattr(response, "stop_details", None), "category", None)
        text = f"[model stopped: {response.stop_reason}, category={cat}]"
        return [NS(type="model_output", content=[NS(text=text)])], None
    steps = []
    for b in response.content:
        if b.type == "text":
            steps.append(NS(type="model_output", content=[NS(text=b.text)]))
        elif b.type == "tool_use":
            steps.append(NS(type="function_call", id=b.id, name=b.name, arguments=dict(b.input)))
    return steps, {"role": "assistant", "content": response.content}


class Client:
    def __init__(self, model, sdk=None):
        if model not in PRICES:
            raise ValueError(f"model {model!r} has no price entry in PRICES; refusing (spend cap needs real prices)")
        self.model, self.hist = model, {}
        if sdk is None:
            path = os.environ.get("KB_ANTHROPIC_JSON", KEY_FILE)
            if os.stat(path).st_mode & 0o077:
                raise RuntimeError(f"{path} is readable by group/other; run: chmod 600 {path}")
            with open(path) as f:
                key = json.load(f)["api_key"]
            import anthropic
            sdk = anthropic.Anthropic(api_key=key, timeout=900, max_retries=2)
        self.sdk = sdk

    def create(self, tools, input, previous_interaction_id=None, generation_config=None):
        level = (generation_config or {}).get("thinking_level")
        effort = "high" if level is None else EFFORTS.get(level)
        if effort is None:
            raise ValueError(f"unsupported thinking_level {level!r}")
        msgs = list(self.hist.get(previous_interaction_id, [])) + [to_message(input)]
        r = self.sdk.beta.messages.create(
            model=self.model, max_tokens=16000, messages=msgs, tools=tools_anthropic(tools),
            tool_choice={"type": "auto", "disable_parallel_tool_use": True}, cache_control={"type": "ephemeral"},
            output_config={"effort": effort}, betas=list(BETAS), fallbacks="default")
        steps, keep = parse(r)
        new_id = uuid.uuid4().hex
        self.hist[new_id] = msgs + ([keep] if keep else [])
        return NS(id=new_id, steps=steps, usage=to_usage(r))


def demo():
    m = to_message([{"type": "user_input", "content": [{"type": "text", "text": "hi"}]},
                    {"type": "function_result", "call_id": "c1", "name": "goto", "result": "ok"}])
    assert [b["type"] for b in m["content"]] == ["tool_result", "text"]
    blk = NS(type="tool_use", id="t1", name="look_at", input={"x": 0.4})
    resp = NS(content=[NS(type="text", text="go"), blk], stop_reason="tool_use", stop_details=None, model="claude-opus-5",
              usage=NS(input_tokens=1000, output_tokens=500, cache_read_input_tokens=2000, cache_creation_input_tokens=400, iterations=None))
    calls = []
    sdk = NS(beta=NS(messages=NS(create=lambda **kw: calls.append(kw) or resp)))
    r = Client("claude-opus-5", sdk=sdk).create([{"type": "function", "name": "look_at", "description": "d", "parameters": {}}],
                                               [{"type": "text", "text": "obs"}])
    assert [s.type for s in r.steps] == ["model_output", "function_call"] and r.steps[1].arguments == {"x": 0.4}
    assert r.usage.total_input_tokens == 3400 and abs(r.usage.cost_usd - 0.021) < 1e-9
    assert calls[0]["output_config"] == {"effort": "high"} and "thinking" not in calls[0]
    print("anthropic_client ok")


if __name__ == "__main__":
    demo()
