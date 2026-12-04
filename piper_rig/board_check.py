#!/usr/bin/env python3
"""ChArUco board: record the ruler measurement, check detection on a photo, or show corner ids live on a camera.

  python piper_rig/board_check.py --set-measured --squares-mm 550.0 --thickness-mm 5.0   # ALL squares along the short side
  python piper_rig/board_check.py --image piper_rig/board_photo.jpg          # corners found on a photo (no camera)
  python piper_rig/board_check.py --cam external                             # live corner ids (q quits)
"""
import argparse
import json

import cv2

import calib_core as cc

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--set-measured", action="store_true")
ap.add_argument("--squares-mm", type=float, help="length of ALL squares along the short side (ruler)")
ap.add_argument("--nine-squares-mm", type=float, help="old name, 9x12 board only")
ap.add_argument("--thickness-mm", type=float)
ap.add_argument("--image")
ap.add_argument("--cam", choices=cc.CAMS)
a = ap.parse_args()

if a.set_measured:
    cfg = json.loads(cc.BOARD_FILE.read_text())
    nx = int(cfg["squares_x"])
    nom_sq, nom_mk = cfg.get("nominal_square_mm", 30.0), cfg.get("nominal_marker_mm", 22.0)
    along = a.squares_mm if a.squares_mm is not None else (a.nine_squares_mm if nx == 9 else None)
    if along is None or a.thickness_mm is None:
        ap.error(f"--set-measured needs --squares-mm (all {nx} squares along the short side) and --thickness-mm")
    sq = along / nx / 1000
    if abs(sq * 1000 - nom_sq) > 0.05 * nom_sq:
        raise SystemExit(f"{nx} squares = {along} mm gives {sq * 1000:.2f} mm squares, more than 5 % off the printed "
                         f"{nom_sq} mm: re-measure (or re-print at 100 %)")
    mk = sq * nom_mk / nom_sq
    cfg.update(measured=True, squares_mm=along, thickness_mm=a.thickness_mm, square_length_m=round(sq, 6),
               marker_length_m=round(mk, 6))
    if nx == 9:
        cfg["nine_squares_mm"] = along
    cc.BOARD_FILE.write_text(json.dumps(cfg, indent=1) + "\n")
    print(f"board.json: square {sq * 1000:.3f} mm, marker {mk * 1000:.3f} mm, thickness {a.thickness_mm} mm")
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
