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
| right_wrist | 2.2 | ZXCZ SC233HGS Dual | **3840x1080** | 3840x1200 |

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
