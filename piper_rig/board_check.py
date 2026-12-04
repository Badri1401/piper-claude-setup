#!/usr/bin/env python3
"""ChArUco board: record the ruler measurement, check detection on a photo, or show corner ids live on a camera.

  python piper_rig/board_check.py --set-measured --nine-squares-mm 270.0 --thickness-mm 5.0
  python piper_rig/board_check.py --image piper_rig/board_photo.jpg          # corners found on a photo (no camera)
  python piper_rig/board_check.py --cam external                             # live corner ids (q quits)
"""
import argparse
import json

import cv2

import calib_core as cc

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--set-measured", action="store_true")
ap.add_argument("--nine-squares-mm", type=float)
ap.add_argument("--thickness-mm", type=float)
ap.add_argument("--image")
ap.add_argument("--cam", choices=cc.CAMS)
a = ap.parse_args()

if a.set_measured:
    if a.nine_squares_mm is None or a.thickness_mm is None:
        ap.error("--set-measured needs --nine-squares-mm and --thickness-mm")
    cfg = json.loads(cc.BOARD_FILE.read_text())
    sq = a.nine_squares_mm / 9 / 1000
    if abs(sq - 0.030) > 0.0015:
        raise SystemExit(f"9 squares = {a.nine_squares_mm} mm gives {sq * 1000:.2f} mm squares, more than 5 % off the "
                         f"printed 30 mm: re-measure (or re-print at 100 %)")
    cfg.update(measured=True, nine_squares_mm=a.nine_squares_mm, thickness_mm=a.thickness_mm,
               square_length_m=round(sq, 6), marker_length_m=round(sq * 22 / 30, 6))
    cc.BOARD_FILE.write_text(json.dumps(cfg, indent=1) + "\n")
    print(f"board.json: square {sq * 1000:.3f} mm, marker {sq * 22 / 30 * 1000:.3f} mm, thickness {a.thickness_mm} mm")
    raise SystemExit(0)

cfg = cc.load_board_cfg(require_measured=False)
board = cc.make_board(cfg)
nmax = (cfg["squares_x"] - 1) * (cfg["squares_y"] - 1)
if a.image:
    img = cv2.imread(a.image)
    det = cc.detect(img, board)
    n = 0 if det is None else len(det["ids"])
    out = a.image.rsplit(".", 1)[0] + "_corners.jpg"
    cv2.imwrite(out, cc.draw(img, det, f"{n}/{nmax} corners"))
    print(f"{n}/{nmax} ChArUco corners found in {a.image}; drawn in {out}")
    raise SystemExit(0 if n >= 6 else 1)
if a.cam:
    cc.need_display()
    cal = cc.load_calib()
    cam = cc.Cam(cal["cameras"][a.cam]["device"], cal["cameras"][a.cam]["stream"])
    try:
        while True:
            img = cam.read()
            det = cc.detect(img, board)
            n = 0 if det is None else len(det["ids"])
            cv2.imshow(a.cam, cv2.resize(cc.draw(img, det, f"{a.cam}: {n}/{nmax} corners  (q quits)"), None, fx=0.6, fy=0.6))
            if cv2.waitKey(30) & 0xFF == ord("q"):
                break
    finally:
        cam.close()
