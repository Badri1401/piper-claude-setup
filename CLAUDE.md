# claude_piper: rules for Claude Code

**Goal:** Claude Opus 5.5 (effort high) drives the bimanual Piper X; first real run 2026-12-03.
**Next step:** first unticked box in `TODO.md`. Context: `HANDOVER.md`. Usage: `README.md`.

- Rig calibration: `piper_rig/` (identical in both repos: change both, `diff -r` them). Runbook: `piper_rig/CALIBRATION_RUNBOOK.md`.
- The user runs all `sudo` and hardware (arms, CAN, cameras) commands: give numbered steps (`operator-commands`), diagnose
  only from pasted output. Never call `disable()` on a Piper. Every long script shows a live progress bar (`progress.py`).
- Before saying "done", a short `brutal-review` pass. At session end update `HANDOVER.md` and tick `TODO.md`.
- Use this folder's `.venv` (`bash jetson/setup.sh`), not `../.venv`.
- Do not loosen the safety limits in `rig.py` / `rig.json` (box, keep-apart, table heights, step size) without asking.
- After any code change: `.venv/bin/python test_claude.py` must say 11/11 (or more) before committing.
