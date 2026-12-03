"""Live check of the Anthropic API key and model, before an AI run with --provider anthropic.

Key: JSON file {"api_key": "sk-ant-..."} at env KB_ANTHROPIC_JSON (default ~/.config/kosha/anthropic.json), mode 600.
The key is never printed. Run it with this repo's venv (needs the anthropic package):

  .venv/bin/python claude_check.py                   # --ping: models.retrieve, free, no tokens
  .venv/bin/python claude_check.py --image photo.jpg # one real call through anthropic_client.py
Exit 0 = OK.
"""
import argparse, base64, io, json, os, stat, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
DEFAULT_KEY = Path.home() / ".config/kosha/anthropic.json"
DEFAULT_MODEL = "claude-opus-5-5"
INSTRUCTION = "Call report_point once with the pixel coordinates of the most prominent object and its name."
TOOL = {"type": "function", "name": "report_point", "description": "Report one point in the picture.",
        "parameters": {"type": "object", "required": ["x", "y", "label"], "properties": {
            "x": {"type": "number"}, "y": {"type": "number"}, "label": {"type": "string"}}}}

ap = argparse.ArgumentParser()
ap.add_argument("--ping", action="store_true", help="default mode: models.retrieve, free")
ap.add_argument("--image", help="JPEG/PNG to send (resized to max 1280 px); one real call, costs tokens")
ap.add_argument("--model", default=DEFAULT_MODEL)
a = ap.parse_args()


def die(msg):
    print(f"FAIL: {msg}", file=sys.stderr); sys.exit(1)


key = Path(os.environ.get("KB_ANTHROPIC_JSON") or DEFAULT_KEY).expanduser()
if not key.is_file():
    die(f"no key file at {key}; create it (mode 600) or export KB_ANTHROPIC_JSON=<path>")
if stat.S_IMODE(key.stat().st_mode) != 0o600:
    die(f"{key} must have mode 600 (chmod 600 it)")
try:
    api_key = json.loads(key.read_text())["api_key"]
except Exception as e:
    die(f"{key} is not JSON with an api_key ({type(e).__name__})")
try:
    import anthropic
except ImportError:
    die("anthropic not installed in this python; use .venv/bin/python (bash jetson/setup.sh)")

ERRS = (anthropic.AuthenticationError, anthropic.PermissionDeniedError, anthropic.NotFoundError,
        anthropic.RateLimitError, anthropic.APIConnectionError)


def run_ping():
    c = anthropic.Anthropic(api_key=api_key)
    m = c.models.retrieve(a.model)
    print(f"OK: key works, model {m.id} visible")


def run_image():
    from PIL import Image
    import anthropic_client
    im = Image.open(a.image).convert("RGB"); im.thumbnail((1280, 1280))
    buf = io.BytesIO(); im.save(buf, format="JPEG", quality=90)
    inp = [{"type": "text", "text": INSTRUCTION},
           {"type": "image", "mime_type": "image/jpeg", "data": base64.b64encode(buf.getvalue()).decode()}]
    ix = anthropic_client.Client(a.model).create(tools=[TOOL], input=inp)
    calls = [s for s in (ix.steps or []) if getattr(s, "type", None) == "function_call"]
    for s in calls:
        print(f"function_call {getattr(s, 'name', '?')} {getattr(s, 'arguments', None)}")
    u = ix.usage
    print(f"tokens in {getattr(u, 'total_input_tokens', '?')} out {getattr(u, 'total_output_tokens', '?')} "
          f"cost_usd {getattr(u, 'cost_usd', '?')}")
    if not calls:
        die("the model made no function_call")
    print(f"OK: {a.model} answered with {len(calls)} function_call(s)")


try:
    run_image() if a.image else run_ping()
except ERRS as e:
    die(type(e).__name__)
except ValueError as e:                               # model not in the price table
    die(f"ValueError: {str(e)[:200]}")
