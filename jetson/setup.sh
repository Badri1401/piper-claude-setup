#!/bin/bash
# jetson/setup.sh: user-level install (no sudo) on the laptop or a Jetson (JetPack 6, Python >= 3.10). Run from anywhere:
#   bash piper_claude_setup/jetson/setup.sh
# Creates .venv with the system python3, installs requirements.txt, copies AgileX's CAN scripts to jetson/can_scripts/,
# then runs the offline tests (test_claude.py) and the virtual-CAN SDK check (sdk_check.py). Moves nothing.
set -euo pipefail
cd "$(dirname "$0")/.."
T0=$(date +%s)
step() { echo "$(date +%T) [$(( $(date +%s) - T0 ))s] $*"; }
step "machine: $(uname -m) | $(head -1 /etc/nv_tegra_release 2>/dev/null || echo 'not a Jetson') | python3 $(python3 -V 2>&1)"
python3 -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' \
  || { echo "python3 >= 3.10 needed (anthropic 2.x). JetPack 5 has 3.8: run on the laptop or JetPack 6."; exit 1; }
if ! command -v uv >/dev/null && [ ! -x "$HOME/.local/bin/uv" ]; then
  step "installing uv to ~/.local/bin (no sudo)"
  curl -LsSf https://astral.sh/uv/install.sh | sh
fi
UV=$(command -v uv || echo "$HOME/.local/bin/uv")
rm -rf .venv   # a venv copied from another machine does not work here
step "venv with system python3"
"$UV" venv -q --python "$(command -v python3)" .venv
step "pip install -r requirements.txt (progress below)"
"$UV" pip install --python .venv/bin/python -r requirements.txt
SCR=$(.venv/bin/python -c "import pyAgxArm, os; print(os.path.join(os.path.dirname(pyAgxArm.__file__), 'scripts', 'linux'))")
mkdir -p jetson/can_scripts && cp "$SCR"/*.sh jetson/can_scripts/
step "AgileX CAN scripts copied to jetson/can_scripts/ (from $SCR)"
step "offline tests"
.venv/bin/python test_claude.py
step "Piper X SDK on virtual CAN"
.venv/bin/python sdk_check.py
step "pose_check on fake arms"
.venv/bin/python pose_check.py --fake >/dev/null && echo "PASS  pose_check.py --fake"
step "setup done: every check above must say passed"
