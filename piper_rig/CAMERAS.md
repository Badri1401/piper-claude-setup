# Cameras on the Piper X rig: resolution, frame rate, H.264 recording

Measured 2026-12-04 on the Jetson Orin NX (JetPack R36.5, OpenCV 5.1.0 in `.venv`). Read this before calibrating or
recording on a new setup: the cameras do not always send the size they agree to.

## Short version
1. **SC233HGS units: the 3840x1080 and 3840x1200 modes are swapped in the camera.** Ask 3840x1200 -> you get 3840x1080;
   ask **3840x1080 -> you get the full 3840x1200** (MJPEG and H.264, 30 fps). The ar0234 unit is correct.
   `cam_probe.py --assign` now finds the mode that really gives 3840x1200 and stores it as `stream.request`;
   `calib_core.Cam` and `record_h264.py` ask for that mode. Nothing to set by hand.
2. **Never trust the size V4L2/OpenCV reports** (`CAP_PROP_FRAME_HEIGHT`, `v4l2-ctl --get-fmt-video`): it echoes the
   request. Read it from inside the stream: `piper_rig/cam_modes.py`, or the `real` column of `record_h264.py`.
3. **Three MJPEG streams at full size do not reach 30 fps here** (one USB 2.0 hub link). **H.264 does: 30.0 fps on all
   three at once, about 3.3 MB/s in total**, no decode on the Jetson.
4. Intrinsics hold only for the size they were measured at: calibrate at 3840x1200 (eye 1920x1200), the size you record.

## The cameras (this rig, 2026-12-04)
| Role | USB port (by-path `...usb-0:<port>:1.0-video-index0`) | `/sys/.../name` | Ask (UVC) | Real |
|---|---|---|---|---|
| external | 2.3 | ZXCZ SC233HGS Dual | **3840x1080** | 3840x1200 |
| left_wrist | 2.1 | zxcz_ar0234_mic (also a USB microphone) | 3840x1200 | 3840x1200 |
| right_wrist | 2.2 | zxcz_ar0234_mic (REPLACED 2026-12-04 22:30; was an SC233HGS that asked 3840x1080) | 3840x1200 | 3840x1200 |

- All units enumerate as USB **1d6b:0004** (Linux Foundation gadget ID: the camera runs Linux as a UVC gadget), vendor
  string ZXCZ, bcdDevice 0x0510, UVC 1.10. The ID does not tell units apart: use the by-path name (it follows the USB
  port; re-plugging into another port changes it, then run `cam_probe.py` again).
- Each unit has two nodes; only `-video-index0` gives pictures.
- Roles: put a hand in front of one gripper, run `cam_probe.py`, the snapshot with the hand is that wrist. "Left/right"
  = the arm seen from behind the bases (= from the external camera).
- `bcdUSB 2.00`; video endpoint bulk, 512 bytes.

### What they advertise (USB descriptors; read without opening the camera)
```bash
lsusb -t
for d in 1-2.1 1-2.2 1-2.3; do lsusb -v -s $(cat /sys/bus/usb/devices/$d/busnum):$(cat /sys/bus/usb/devices/$d/devnum) 2>/dev/null \
  | grep -E "bcdUSB|bcdUVC|FORMAT|wWidth|wHeight|dwFrameInterval|dwMaxBitRate|Transfer Type"; done
```
All units: formats H.264, H.265 (frame-based), MJPEG; sizes 3840x1200, 3840x1080, 3200x1200; one interval each,
333333 x 100 ns = 30 fps; dwMaxBitRate 221/199/184 Mbit/s in every format (a placeholder, not a measured rate).
H.265 is not usable through OpenCV's V4L2 backend here: asking `HEVC` falls back to MJPEG.

## Issue 1: asked 1200 rows, got 1080 (SC233HGS) — SOLVED by asking the 1080 mode
`python piper_rig/cam_modes.py` (2026-12-04, all three units, 2 s per mode; real size read from the JPEG SOF header or
the H.264 SPS, and confirmed by decoding the frames):

| Unit | Asked | V4L2 reports | Real | fps |
|---|---|---|---|---|
| SC233HGS (2.2 and 2.3), MJPEG and H.264 | 3840x1200 | 3840x1200 | **3840x1080** (H.264 SPS: coded 3840x1088, crop 8 rows) | 30 |
| | 3840x1080 | 3840x1080 | **3840x1200** (SPS coded 3840x1200, no crop) | 30 |
| | 3200x1200 | 3200x1200 | 3200x1200 | 30 |
| ar0234 (2.1), MJPEG and H.264 | each of the three | as asked | as asked | 30 |

**The 1200 picture is real, not padded or scaled.** Template matching of the left eye (both SC233HGS units, MJPEG and
H.264): the 1080 picture sits inside the 1200 picture at scale 1.00, x offset 0, **y offset 60 px**, match 0.999.
So 1080 = the 1200 picture with 60 rows cut off at the top and 60 at the bottom; 1200 is the full sensor picture.
(SmartSens lists the SC233HGS as 2.3 MP, 3.45 um pixels: https://smartsenstech.com/en/page?id=212 ; 1920x1200 = 2.30 MP.)

Recording check after the fix (`record_h264.py --secs 10`, then `--verify`): external, left_wrist, right_wrist all
**real 3840x1200, 30.0 fps**, 235 / 195 / 232 frames written, all decoded.

SPS bytes, kept as test vectors in `selftest_calib.py`:
- 1080 picture `674d0032963540780113f2cdc040405000005dc00015f90840`
- 1200 picture `674d003296354078012f4dc040405000005dc00015f90840`

Not tried, because not needed: 3200x1200 is 1600x1200 per eye (narrower view, side crop or scale unknown); compare
`~/piper_rig_data/cam_modes/port*_3200x1200.jpg` if it ever matters.

### Settings that do NOT change the size
- Standard UVC controls: input terminal (auto-exposure, exposure time), processing unit (brightness, contrast, hue,
  saturation, white balance, power line). No size or crop control.
- Extension unit 10: it carries the GUID of the standard UVC 1.1 H.264 XU, but its controls are vendor-specific
  (selector 1 is 4 bytes, not the 46-byte VIDEO_CONFIG; 9 selectors on SC233HGS, 11 on ar0234, some 60-byte command
  buffers with "RC"/"IM" headers). None of the current values holds a width or height. Undocumented: do not write to
  it. `python piper_rig/uvc_xu.py` dumps it read-only.

### calibration.json after `cam_probe.py --assign`
```json
"stream": {"width": 3840, "height": 1200, "request": [3840, 1080], "layout": "side_by_side", "eye": "left",
           "_request": "this unit sends 3840x1200 when asked 3840x1080 (modes swapped in its firmware; ...)"}
```
`width/height` = real picture, `request` = UVC mode to ask. `intrinsics.size` = [1920, 1200] for all three.
`calib_core.Cam` asks `request` and refuses a camera whose decoded frame is not `width x height`.

## Issue 2: low frame rate with MJPEG
- `lsusb -t`: cameras on 1-2.1/2.2/2.3, CAN adapters and a keyboard receiver on 1-2.4.x: **all on hub 1-2, one USB 2.0
  link (480 Mbit/s, about 35-40 MB/s usable)**. The cameras are USB 2.0 devices, so a USB 3.0 port alone does not help.
- One camera at a time, MJPEG streams at 30 fps (`cam_modes.py`, 2 s, raw frames, no decode). `cam_probe.py` shows
  0.5-17 fps because its 2 s window includes the camera start and decodes every frame on the CPU.
- Three MJPEG streams at once, and the CPU decode of three 4.6 MP streams: not measured (`runs/tools/cam_fps.py`, not
  run). For calibration it does not matter: each capture is a still board.

## H.264 recording (30 fps, no decode on the Jetson)
```bash
.venv/bin/python record_h264.py --secs 10           # claude repo; roles and modes from ~/piper_rig_data/calibration.json
.venv/bin/python record_h264.py --verify runs/rec/<time>
```
- OpenCV V4L2 with `CAP_PROP_FOURCC=H264` and `CAP_PROP_CONVERT_RGB=0` hands back each access unit as raw bytes (a 1-row
  buffer, checked). The file is the camera's own stream, not re-encoded.
- The summary prints the real size from the SPS and FAILs if it is not the asked `--size` (default 3840x1200).
- Per camera about 0.8-1.3 MB/s, 38-52 KB per frame; largest gap between frames 42 ms; driver timestamps 33.3 ms apart.
- GOP: one IDR every 30 frames (1 s), SPS + PPS before each IDR, SEI before every frame. Frames before the first IDR
  cannot be decoded and are not written (each file starts about 1 s after the camera starts).
- Cameras start up to ~2 s apart: align by `wall_time_s` / `v4l2_ts_ms` in the csv, not by frame number.
- To mp4 without re-encoding: `ffmpeg -framerate 30 -i left_wrist.h264 -c copy left_wrist.mp4` (constant 30 fps
  assumed; the csv has the real times).
- Jetson hardware decode if ever needed: `nvv4l2decoder` (installed) takes H.264, H.265, JPEG; `h264parse` and
  `fpsdisplaysink` need `sudo apt install gstreamer1.0-plugins-bad` (not installed). `.venv` OpenCV has FFmpeg, no
  GStreamer.

## Board size for the external camera: measured limits (2026-12-04)
Marker size = SHORT side in px of the 1920x1200 eye (foreshortening shrinks one side; that side limits decoding).

| Limit | px | Source |
|---|---|---|
| fail | < 14.4 | OpenCV default `minMarkerPerimeterRate` 0.03 x 1920 / 4: such markers are never even tried |
| lower limit | 18 | >= 95 % of DICT_4X4 markers decode in simulation (blur 1 px, noise, JPEG q80); DICT_5X5 needs 20 |
| target, worst marker | 27 | lower limit x 1.5 buffer |

Measured on real frames (`board_scale.py`, scale error <= 4.6 % in its selftest):
- External, 9x12 board flat on the robot base plane (270x360 mm footprint, centre px (947, 646)): **0.386 px/mm
  (5th percentile) / 0.456 (median)** in the short direction. Its markers 8.5 / 10.0 px: **0/54 decoded, also with the
  size floor switched off**: this camera does not decode DICT_5X5 at <= ~10-15 px.
- Left wrist (ar0234), same board (distance not measured): with the floor off, 22/54 decode, the smallest at 8.1 px; with the
  default floor only those >= 14.3 px (5). DICT_4X4 markers on a loose sheet: decoded at 28.5-29.7 px.
- Not measured yet: the external camera's own 95 % size (simulation only), and the scale where a 550x770 board's FAR
  edge lies (outside the 9x12 footprint).

Second set, 2026-12-04 ~21:40 (operator placed: big AprilTag, a sheet of six 38 mm DICT_4X4 markers, the 9x12 board
farther out on the table; frames `m_*.png`):
- 38 mm markers (outer black square, assumed = 38 mm), external: short sides 13-15 px, long 16-18 px; scale
  **0.342-0.395 px/mm** (mean 0.374, 5 of 6 outlines measured). **DICT_4X4 decoded: 1 of 6 (id 21)**, also with the
  floor off: the real external camera at ~14 px is at the bottom of the curve, as simulated (14 px: 25 %).
- 9x12 board just behind that sheet (centre px (925, 532)): **0.308 (5th) / 0.342 (median) / 0.392 (95th) px/mm**; the
  near rows (0.392) agree with the 38 mm sheet in front of them (0.374) within 5 %: independent check of `board_scale`.
  Markers 6.8-8.6 px: 0/54 decoded.
- At this placement the 5x7 board would give 82 x 0.308 / 1.046 = **24.1 px: below the 27 px target (1.34x the
  lower limit)**. At the base-plane placement (0.386) it gives 30.3 px. **So the 5x7 keeps its 1.5x buffer only if
  its far edge is no farther out than where `board_scale` reads >= 0.345 px/mm**; farther out: markers too small.
- Right wrist (SC233HGS): the image is BLURRED (variance of Laplacian on the board 383, vs 2010 left wrist and 2785
  external; visible in the zoom). Its 9x12 markers 12.5-20.9 px: 0/54 decoded, even with the floor off; the 38 mm
  markers at 37-40 px: decoded. Clean the lens / check focus before hand-eye, then measure again.
- Left wrist (ar0234): 9x12 markers 11.7-21.1 px, 12/54 decoded (10 with the default floor).
- Repeat 2026-12-04 ~21:55, nothing moved (board centre within 1 px): 0.300 / 0.335 px/mm vs 0.308 / 0.342: the
  reading repeats within 3 % (inside the 4.6 % allowance). The 38 mm sheet decoded a DIFFERENT single marker (id 23
  instead of 21): at ~14 px which marker decodes changes from frame to frame. Right wrist sharpness 398 (was 383).
- ~22:05, 9x12 turned so its 12 rows (360 mm) run AWAY from the camera, same area: scale by image row, far -> near:
  0.285, 0.292, 0.317, 0.332, 0.342, **0.361** px/mm (image y 461 -> 569). The 1.5x target (>= 0.345) is met only in
  the nearest band and nearer (38 mm sheet 0.342-0.395; base-plane placement, image y 579-727: 0.386 / 0.456).
  Right wrist sharpness 501 (still 3-5x below the others; 0/54 decoded). Left wrist: board behind the gripper finger.
- Board options against the WORST measured scale, 0.285 / 1.046 = 0.2725 px/mm (27 px needs a >= 99 mm marker):

  | Board (DICT_4X4_50, marker = 0.745 x square) | Marker px at worst | x lower limit | Corners | Fits the measured span? |
  |---|---|---|---|---|
  | 5x7 / 110 mm, A1 (printed file) | 22.3 | 1.24 | 24 | only in the nearest ~500 mm |
  | **4x6 / 135 mm, A1** (`charuco_4x6_135mm_A1.pdf`) | 27.5 | 1.53 | 15 | yes, 540 deep (long side across) |
  | **5x7 / 140 mm, A0** (`charuco_5x7_140mm_A0.pdf`) | 28.6 | 1.59 | 24 | yes, 700 deep (long side across), 45 mm spare |
  | 6x8 / 138 mm, A0 | 28.1 | 1.56 | 35 | no: 828 deep |

  "Measured span" = image y 461 -> 727 (~745 mm deep: two 360 mm placements, ~10 px apart in the image; their mm gap was
  not measured). Both new PDFs render back exactly (15/15 at 135.03 mm, 24/24 at 140.04 mm); the synthetic chain passes
  on both (15/15). Capture needs >= 12 corners: the 4x6 leaves 3 spare, the A0 5x7 leaves 12.
- Far-edge rule per board (5th-percentile reading of `board_scale.py` where the board's FAR edge lies, for 27 px after
  the 4.6 % cut): 5x7/110 >= 0.345, 4x6/135 >= 0.280, 5x7/140 >= 0.269 px/mm. At 22:46 the 9x12 sat slightly farther
  (centre y 502) and read 0.268 / 0.313: that spot is the A0 board's limit. Live and `--sweep` paths ran (sweep with the
  board flat on the table only sees 6-8 px, 0 % decoded: hold it up to the camera to measure the 15-30 px range).
- Sweep 21:52 (`sweep_external_20261204_215203.csv`), board moved around FLAT ON THE TABLE: 365 frames, DICT_5X5 markers
  6-12 px: **0 % decoded** in every frame. On the table the 9x12 never exceeds ~12 px: the 95 % size must be measured
  with the board held up towards the camera.
- Sweep 21:55 (board held up, `sweep_external_20261204_215525.csv`): per-frame rates 50 % at 30 px, ~75 % at 45-50 px
  are NOT VALID: in many frames the board was partly outside the image and a hand covered the bottom row, but the rate
  was divided by all 54 markers (and the corner path claimed "whole board"). Fixed: the sweep now counts per marker,
  only markers fully inside the image (board placed by a homography from >= 3 decoded markers), only frames where
  the board moves < 30 px/s, and saves every frame. Re-run needed.
- Sweep 22:00 (per marker, valid: `sweep_external_20261204_220026.csv`, 12 582 marker observations, still frames,
  fully in view): DICT_5X5 decode only 50 % at 30-32 px, 77 % at 38-40, 89 % at 46-50: NEVER 95 %. Cause, from the
  frames: (1) the same markers fail every time (ids 33, 53, 35, 48, 30: ~90 %) and those are the ones with single black
  cells between white ones; rectified, the white cells have bled over them. (2) Auto exposure CLIPS the white board:
  p99 255, 17 % of board pixels at 255 (manual exposure 140: p99 165, 0 % clipped). (3) Edges are 2.3-2.7 px wide at
  every distance (table 2.3): fixed optics/processing blur, not defocus.
  Camera controls (OpenCV V4L2): auto_exposure 0 = auto (default), 1 = manual; exposure 140 in manual mode gives a
  mean of 50 (auto: 108: auto also raises gain). `board_scale.py --exposure 140` sets manual and back to auto at the end.
- **Decoder settings (the main fix, 2026-12-04 22:20).** Guided sweep 22:16 (`guided_external_20261204_221638`, 8 steps
  48 -> 17 px, all completed, manual exposure 140). Rectified markers: the camera renders white cells as rounded blobs
  (soft image), so OpenCV's default bit reading (whole cell incl. its mushy border) fails. `calib_core.detector_params()`
  now reads only the middle of each cell (`perspectiveRemoveIgnoredMarginPerCell` 0.4, `perspectiveRemovePixelPerCell`
  10) and allows the dictionary's full error correction (`errorCorrectionRate` 1.0). ChArUco corners found, 9x12
  board (DICT_5X5), same 59 frames: default 5 % (20-26 px), 8 % (26-32), 7 % (32-38), 40-45 % (38-56) -> tuned 33 %,
  71 %, 77 %, 97-98 %. Wrong corners: **0 of 2543** more than 1/4 square off the midpoint of their grid neighbours
  (median 0.012, 95th 0.023 square). (A whole-board homography flagged 21: lens distortion, not wrong corners.)
- Auto vs manual exposure, tuned decoder, corners found / 88: AUTO (sweep 22:00 frames) 20-26 px 35 %, **26-32 px 87 %,
  32-38 px 98 %**, 38-56 px 97-99 %; MANUAL 140: 30 %, 70 %, 78 %, 97-98 %. **Keep auto exposure.**
- 4x4 not measured yet (all numbers above are DICT_5X5): `boards/charuco_5x7_38mm_test_A4.pdf` = the table boards'
  layout and dictionary on A4 (38 mm squares, 28 mm markers; render-back 24/24 at 38.04 mm). Print at 100 %, then
  `board_scale.py --cam external --guided --preset charuco_5x7_38mm_test`.
- Right wrist camera REPLACED (22:30) by an ar0234: the old stored request (3840x1080, for the SC233HGS swap) made
  `Cam` refuse it (got 3840x1080); `cam_probe.py --assign` (same three ports) fixed it: all three real 3840x1200.
  Sharpness on the 9x12 board, edge width (lower = sharper): old right wrist 3.16-3.31 px, **new 1.92 px**, left wrist
  (ar0234) 1.74, external 2.32. Horizontal banding seen only in a dark out-of-focus area in front of the lens (arm).
  Its intrinsics must be measured on THIS unit (none were done before). Backup of the old calibration.json in the
  session scratchpad only.
- 38 mm sheet = DICT_4X4_50 ids 20-25 (all 6 read by the new right wrist at 23-26 px, tuned decoder). Guided sweep
  with it: `board_scale.py --cam external --guided --sheet DICT_4X4_50:20-25` (step 0 learns the layout, sheet close).
- **4x4 measured (sheet sweep 22:35, `guided_external_20261204_223522`, external camera, AUTO exposure, tuned
  decoder; 8 steps x 8 still frames x 6 markers):** median marker 48, 48, 37, 36, 31, 26 px: **100 % decoded**
  (smallest seen in those steps 24.6 px); 22 px: 81 %; 19 px: 100 %. Lower limit used from now on: **24.6 px** (every
  marker decoded from there up). Caveats: 6 markers seen 8 times per step are correlated samples, not 48 independent
  ones; loose markers on white paper, not inside a ChArUco board (check the printed board with `board_check.py`).
- **Board decision numbers** (worst measured table scale 0.285 px/mm, cut by the 4.6 % tool error = 0.2725):

  | Board | Worst marker px | x 24.6 px (measured all-decode size) | Corners (capture needs 12) |
  |---|---|---|---|
  | 5x7 / 110 mm, A1 | 22.3 | 0.91 (inside the 81-100 % zone) | 24 |
  | 4x6 / 135 mm, A1 | 27.5 | 1.12 | 15 |
  | **5x7 / 140 mm, A0** | **28.6** | **1.16** | **24 (2x)** |

  1.5x everywhere (36.9 px at the worst spot) needs >= 135 mm markers: no 5x7 fits A0. A flat board's far edge cannot
  reach 1.5x on this table; the buffer is 1.16x on the far row, more nearer, plus 2x on the corner count.
  Far-edge reading needed (raw `board_scale` 5th pct) for 1.0x / 1.2x / 1.5x: 5x7/110 0.314 / 0.377 / 0.471;
  4x6/135 0.255 / 0.306 / 0.382; 5x7/140 0.245 / 0.294 / 0.368 px/mm.
- Big AprilTag: 0 decoded by OpenCV's four AprilTag families although it is ~100 px wide (so not a size problem):
  its family (bits outside the black ring) is not one OpenCV has. Not needed for ChArUco calibration.

Calculation, with the scale cut by the 4.6 % tool error (0.386 / 1.046 = 0.369 px/mm):
- 5x7 / 110 mm board (82 mm markers): 82 x 0.369 = **30.3 px >= 27 target, 1.68x the lower limit**.
- 6x8 / 90 mm board (68 mm markers): 68 x 0.369 = **25.1 px < 27 target (1.39x)**: no full buffer. 5x7 is the pick.
- Rule for the far edge: the 5x7 keeps its 1.5x buffer where `board_scale.py` reads (5th percentile)
  **>= 0.345 px/mm** (= 27 / 82 x 1.046); the 6x8 needs >= 0.415. Lower than 0.345 there: put the board nearer the
  camera, or make bigger markers (A0).
- Upper limit: A1 paper fits at most 550 x 770 mm with margins (the 5x7 / 110 mm board); the board must also lie
  fully inside the external view and the arms' reach (check in place), and each wrist camera must see >= 12 corners at
  hand-eye height (`board_check.py --cam left_wrist`).

Procedure before printing (the operator moves only the 9x12 board; no arm):
1. `board_scale.py --cam external --sweep 60`: hold the 9x12 board facing the external camera and move it slowly
   from ~30 cm to ~2 m: prints the real decode rate per marker size; the smallest size with >= 95 % = this camera's
   lower limit for DICT_5X5. For DICT_4X4 multiply by 6/7 (a 4x4 marker is 6 cells wide, a 5x5 marker 7). If it is
   above 18, use it (`--design-px`) and redo the calculation.
2. Lay the 9x12 board flat where the FAR edge of the big board will be: `board_scale.py --cam external` (add
   `--roi x,y,w,h` if a window grid is picked: check the red circles in the `_scale.jpg` it saves). Need >= 0.345.
3. Same where the NEAR edge will be (it is always bigger; checks that the board is in view).
4. After printing: `board_print.py charuco_5x7_110mm --use`, measure, then `board_check.py` on all three cameras.

## Checklist for a new setup
1. `lsusb -t`: hub, speed, and which ports the cameras and CAN adapters share.
2. Descriptors (command above): formats, sizes, intervals per unit.
3. `python piper_rig/cam_modes.py` (~2 min): real size of every mode. Look for `<- NOT what was asked`.
4. `python piper_rig/cam_probe.py`, hand test for the roles, then
   `cam_probe.py --assign external=... left_wrist=... right_wrist=...`: every line must say `3840x1200`; it prints
   which mode it asks.
5. `python record_h264.py --secs 10`, then `--verify`: 30 fps, `real 3840x1200`, every written frame decodes.
6. Intrinsics (`CALIBRATION_RUNBOOK.md` step 5) at 3840x1200.
7. New camera units or new firmware: repeat 3-5; the swap may be different or gone.

## Files
- `piper_rig/cam_probe.py`: find cameras, snapshots, assign roles, store the real size and the mode to ask.
- `piper_rig/cam_modes.py`: every format x size, real size from JPEG SOF / H.264 SPS and a decode, fps, one frame each
  in `~/piper_rig_data/cam_modes/`.
- `piper_rig/uvc_xu.py`: read-only dump of the vendor extension unit.
- `piper_rig/board_scale.py`: px per mm at a board placement and the marker size it needs (from the 9x12 board, even
  when its markers do not decode); `--sweep`: real decode rate per marker size.
- `record_h264.py` (claude repo only): raw H.264 to disk with per-frame timestamps; `--verify`.
- `runs/tools/cam_fps.py`, `runs/tools/gst_fps.py` (gitignored, not run): MJPEG bandwidth/decode split; NVDEC path.
