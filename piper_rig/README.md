# piper_rig: one calibration for the bimanual Piper X, whatever software drives it

The rig (2 Piper X arms, 2 grippers, 3 ORB stereo cameras, table) is the same for every controller: Claude
(`claude_piper`), DreamZero (`dream_sample`), pi0.5 (later). So the hardware is calibrated once, into ONE file on the rig
PC, `~/piper_rig_data/calibration.json`, and each controller's settings are generated from it.
This folder is **identical in both repos** (dream-sample and piper-claude-setup).

**How to run it:** [`CALIBRATION_RUNBOOK.md`](CALIBRATION_RUNBOOK.md), steps 0-13 (terminals, commands, pass limits, failure branches).

## Files
| File | What |
|---|---|
| `board.json` | the ACTIVE ChArUco board (a copy of a preset in `boards/` + its ruler measurement and thickness); first board: 9x12, 30 mm, 22 mm, DICT_5X5_100, legacy=False. Every session keeps its own copy (`sessions/<s>/board.json`) |
| `board_photo.jpg` | photo of the board (88/88 corners detected: checks the board settings) |
| `boards/` | board presets (`charuco_9x12_30mm`, `charuco_5x7_110mm`, `charuco_6x8_90mm`), the A1 print PDFs of the two table boards, and `<preset>.measured.json` (a board's ruler measurement, kept when switching) |
| `board_print.py` | makes a preset's print PDF (exact mm, checked by rendering it back) and switches the active board (`--use`) |
| `cam_modes.py`, `uvc_xu.py`, `CAMERAS.md` | real camera picture size per mode (the SC233HGS 1080/1200 swap), read-only vendor-control dump, camera notes |
| `calibration.example.json` | template of the calibration file; every gap is `FILL_ME (<tool that fills it>)` |
| `cam_probe.py`, `arm_probe.py` | cameras (by-path device, USB port, stream size); arms read-only (USB port, firmware) |
| `capture.py` | live capture: `intrinsics`, `handeye` (board fixed), `pivot` (fingertip touches); `--move` = keyboard jog |
| `solve.py` | intrinsics, hand-eye, world frame, TCP; prints PASS/FAIL against limits; writes the calibration file |
| `rig_calib.py` | `check` the file, `gate` (manual checks), generate `claude` rig.json / `dream` flags / `pi05` keys, `selftest` |
| `calib_core.py`, `calib_math.py` | shared code (board, PnP, cameras, jog, file I/O) and solvers |
| `selftest_calib.py` | offline tests: real photo, rendered views through detection, PnP, intrinsics, hand-eye, world, pivot, jog, end to end |

## Pattern taken from the FR3 repo (`VLA Eval/fr3-hand-eye-calibration`)
- `T_a_b` maps frame b into frame a (`hec_common.py:7-9`).
- ChArUco eye-in-hand hand-eye with a board fixed on the table.
- The board pose seen through every capture must agree ("board spread").
- A see-then-touch test as the independent check (`touch_validate.py`).
- Matrix checks before use (`NEW_RIG_SETUP.md` §0).
- A source note next to every number, and gates with thresholds and evidence.
- Unknowns stay `FILL_ME`, never another rig's numbers.

## Tests (2026-12-04, laptop, OpenCV 5.1.0, numpy 2.2.6)
- `selftest_calib.py`: 11/11 passed.
  - Synthetic recovery errors: hand-eye ≤ 0.4 mm and 0.02°, base positions 0.12 mm, tip length ≤ 0.6 mm, touch vs camera ≤ 0.8 mm.
- `rig_calib.py selftest`: 9/9 passed, run against the real `claude_piper/rig.py` and `dream_sample/retarget.py`.
- **Not yet run on the rig.**
