# claude_piper: rules for Claude Code

**Goal:** Claude Opus 5.5 (effort high) drives the bimanual Piper X; first real run 2026-12-03.
**Next step:** first unticked box in `TODO.md`. Context: `HANDOVER.md`. Usage: `README.md`.

- Rig calibration: `piper_rig/` (identical in both repos: change both, `diff -r` them). Runbook: `piper_rig/CALIBRATION_RUNBOOK.md`.
- The user runs all `sudo` and hardware (arms, CAN, cameras) commands: give numbered steps (`operator-commands`), diagnose
  only from pasted output. Exception (user, 2026-12-05): when the user explicitly asks Claude to run an arm command and
  is at the physical stop (people behind a barrier), Claude may run it, time-capped (`timeout -s INT`), no `sudo`. Never call `disable()` on a Piper. Every long script shows a live progress bar (`progress.py`).
- Before saying "done", a short `brutal-review` pass. At session end update `HANDOVER.md` and tick `TODO.md`.
- Use this folder's `.venv` (`bash jetson/setup.sh`), not `../.venv`.
- Do not loosen the safety limits in `rig.py` / `rig.json` (box, keep-apart, table heights, step size) without asking.
- After any code change: `.venv/bin/python test_claude.py` must say 12/12 (or more) before committing.
- Jetson, after every reboot: `sudo insmod ~/piper_workspace/gs_usb_driver/gs_usb.ko` (kernel has no `gs_usb`), then CAN up.
- `home.py`, `joint_test.py`, `ee_check.py`, `gripper.py` move real hardware with NO table or collision checks.
  Check motor faults, not only `arm_status` (it read 0 while `can1` J2 had faulted: TODO F3).
- GitHub: `origin` is SSH (`~/.ssh/id_ed25519_github`). Cron runs `jetson/autopush.sh` every 30 min while the Jetson is on:
  skips if nothing changed, commits (`auto: snapshot …`) only if `test_claude.py` passes, then pushes; never forces.
  Log: `runs/autopush.log`. Check it with `crontab -l`. Push failed = remote has new commits: `git pull --rebase` by hand.
