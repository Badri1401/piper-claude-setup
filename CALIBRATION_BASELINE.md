# Calibration baseline: 2026-12-05 (Jetson, session `s2`)

First real calibration of the rig. Later recalibrations are compared against these numbers.
Source of truth: `~/piper_rig_data/calibration.json` (backups in `~/piper_rig_data/backups/`). Data:
`~/piper_rig_data/sessions/s2/` (`handeye_left.jsonl`, `handeye_right.jsonl`, images per capture).
Method: `piper_rig/CALIBRATION_RUNBOOK.md`, "5-9 short route" (board taped first, no board held by hand).

## Board
| | |
|---|---|
| Preset | `charuco_5x7_140mm` (A0), DICT_4X4_50, legacy=False, 24 corners |
| Measured | 5 squares = 700.0 mm (square 140.000 mm, marker 105.000 mm) |
| Thickness | 0.1 mm (plain paper taped on the table) |

## Cameras (eye 1920x1200 of each 3840x1200 side-by-side stream)
| Camera | USB | Source | fx | fy | cx | cy | D (k1 k2 p1 p2 k3) | rms px | Views | Result |
|---|---|---|---|---|---|---|---|---|---|---|
| left_wrist (ar0234) | 2.1 | hand-eye captures | 650.9 | 653.5 | 951.5 | 578.4 | 0.0611 -0.0256 -0.0024 0.0013 -0.0067 | 0.55 | 13 | PASS |
| right_wrist (ar0234) | 2.2 | hand-eye captures | 647.8 | 649.6 | 937.1 | 594.4 | 0.0606 -0.0277 -0.0021 0.0010 -0.0051 | 0.55 | 13 | PASS |
| external (SC233HGS) | 2.3 | one fixed view | 614.8 | 614.8 | 959.5 (fixed) | 599.5 (fixed) | 0 (not measurable) | 0.89 | 1 view, 19/24 corners | PASS |

- External: focal length only; f moves 615-642 px with the corner set, pose about +-20-30 mm. Not for pixel -> 3-D.
- Both ar0234 units report the same USB serial (`2026090911402500`): units cannot be told apart by serial.

## Hand-eye (camera on the flange)
| | Left | Right |
|---|---|---|
| Captures used | 13 (17:00-17:02) | 10 of 13 (17:29-17:32; #0-#2 left out) |
| Arm rotation range | 42.0 deg | 56.3 deg |
| Board spread (limit 5 mm, proposed) | **18.8 mm** (0.99 deg) | **12.0 mm** (0.69 deg) |
| Leave-one-out max (limit 5 mm) | 7.3 mm | 5.6 mm |
| Arm turn vs camera turn, all pairs | median 0.31 deg, max 1.17 deg | median ~0.5 deg (#3-#12) |
| Camera in flange frame t (mm) | [-46.1, -84.1, 24.6] (99.0 from origin) | [-22.0, -110.4, 50.2] (123.2) |
| Status | ACCEPTED by the operator (TODO F4) | ACCEPTED by the operator (TODO F4) |

- Left: each view fits the board at 0.4-0.7 px, but a joint fit with the lens free still leaves 8.4 px: arm pose vs
  camera disagree by ~1 deg between poses. Operator: slight play in the arm and in the wrist-camera mount.
- Right: captures #0-#2 disagree with the rest by 6-13 deg (arm says 36 deg turned, camera 5 deg): the camera
  shifted on its mount between #2 and #3 (after the USB cable swap). With all 13: 236 mm spread.
- The board shifted ~1.2-1.4 px in the external camera (~2-3 mm) between the left and the right session.

## World frame (`solve.py world`): written, left tilt ACCEPTED (TODO F5)
| | Left base | Right base |
|---|---|---|
| xyz (m, world: origin between the bases on the table top) | [0.000, +0.2248, 0.3654] | [0.000, -0.2248, 0.3769] |
| Yaw | 5.44 deg | 4.84 deg |
| Tilt (limit 2 deg; rig.py models yaw only) | **2.85 deg, ACCEPTED by the operator** | 0.51 deg PASS |

- Bases 449.6 mm apart; board centre x = 0.776 m (> 0: CAN names not swapped).
- External camera at [-0.17, -0.011, 0.899] m (world).
- Proposed boxes written by the world solve (`box_world_m`, marked PROPOSED): check them.
- Open: is the left base really tilted ~3 deg (check with a level), or is part of it the ~1 deg left hand-eye error?
  Untilted model + 2.85 deg tilt = up to ~2.5 cm height error 0.5 m out, more than the 0.5 cm table margin.

## Not yet measured
Touch test (pivot, `tcp_m`, jaw axes, touch-vs-camera gate) both arms; axes gate; e-stop gate; `rig.json`.

## Hardware state that day
| Camera | Connects | Disconnects | USB -71 errors | Note |
|---|---|---|---|---|
| left_wrist | 1 | 0 | 0 | OK |
| external | 1 | 0 | 0 | OK |
| right_wrist, old cable (16:05-17:21) | 16 | 13 | 757 | dropped out when the cable moved; cable replaced |
| right_wrist, new cable (17:27-17:32) | 1 | 0 | 0 | 13 captures with the arm moving, no error |

Stream test, all three at once, 30 s: 10.1 / 10.6 / 12.4 fps (external / left / right), longest gap 110-130 ms,
0 corrupt frames.
