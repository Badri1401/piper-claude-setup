#!/usr/bin/env python3
"""Step 1 (no arm motion): find the three ORB cameras, their stable /dev/v4l/by-path names and real stream size.

  python piper_rig/cam_probe.py                    # list + snapshot every capture device -> ~/piper_rig_data/cam_probe/
  python piper_rig/cam_probe.py --assign external=<by-path> left_wrist=<by-path> right_wrist=<by-path>

The snapshot file names carry the by-path name; open them to see which camera is which (cover a lens to be sure).

--assign finds, per camera, the UVC mode that REALLY delivers --width x --height (default 3840x1200) and stores it as
stream.request: the SC233HGS units have the 1080 and 1200 modes swapped (ask 3840x1080 -> get 3840x1200). CAMERAS.md.
"""
import argparse
import glob
import os
import subprocess
import time

import cv2

import calib_core as cc

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--assign", nargs=3, metavar="ROLE=DEVICE")
ap.add_argument("--width", type=int, default=3840)
ap.add_argument("--height", type=int, default=1200)
a = ap.parse_args()


def probe(dev, w=None, h=None):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w or a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h or a.height)
    if not cap.isOpened():
        return None
    n, t0, f = 0, time.time(), None
    while time.time() - t0 < 2.0:
        ok, fr = cap.read()
        if ok:
            n, f = n + 1, fr
    cap.release()
    if f is None:
        return None
    return {"width": f.shape[1], "height": f.shape[0], "fps": round(n / 2.0, 1), "frame": f}


if a.assign:
    cal = cc.load_calib()
    for item in a.assign:
        role, dev = item.split("=", 1)
        if role not in cc.CAMS:
            raise SystemExit(f"role {role}: use one of {cc.CAMS}")
        req, p = None, None
        for rw, rh in [(a.width, a.height)] + [m for m in cc.UVC_SIZES if m != (a.width, a.height)]:
            q = probe(dev, rw, rh)
            if q is not None and (q["width"], q["height"]) == (a.width, a.height):
                req, p = (rw, rh), q
                break
            if q is not None:
                print(f"  {role}: asked {rw}x{rh}, the camera sent {q['width']}x{q['height']}")
        if p is None:
            raise SystemExit(f"{dev}: no advertised mode delivers {a.width}x{a.height} (see the lines above)")
        c = cal["cameras"][role]
        sbs = p["width"] >= 2 * p["height"]                  # 3840x1200: two 1920x1200 eyes side by side
        c["device"] = dev
        c["usb_port"] = os.path.basename(dev).split("-video-")[0]
        c["stream"].update(width=p["width"], height=p["height"], request=list(req),
                           layout="side_by_side" if sbs else "single", fps_measured=p["fps"], _source=f"cam_probe.py {cc.now()}")
        if req != (p["width"], p["height"]):
            c["stream"]["_request"] = (f"this unit sends {p['width']}x{p['height']} when asked {req[0]}x{req[1]} "
                                       "(modes swapped in its firmware; piper_rig/CAMERAS.md)")
        else:
            c["stream"].pop("_request", None)
        c["intrinsics"]["size"] = [p["width"] // 2 if sbs else p["width"], p["height"]]
        print(f"{role}: {dev}  {p['width']}x{p['height']} @ {p['fps']} fps (asks {req[0]}x{req[1]})  "
              f"layout {c['stream']['layout']}")
    cc.save_calib(cal, what="cam_probe --assign")
    raise SystemExit(0)

out = cc.DATA / "cam_probe"
out.mkdir(parents=True, exist_ok=True)
devs = sorted(glob.glob("/dev/v4l/by-path/*-video-index0"))
print(f"{len(devs)} capture devices under /dev/v4l/by-path (only -video-index0 nodes deliver images)")
bar = cc.progress(len(devs), "probing cameras")
for d in devs:
    bar.set_note(os.path.basename(d))
    p = probe(d)
    if p is None:
        print(f"\n  {d}: no frames (busy or not a camera)")
    else:
        fn = out / (os.path.basename(d).replace(":", "_") + ".jpg")
        cv2.imwrite(str(fn), cv2.resize(p["frame"], None, fx=0.4, fy=0.4))
        print(f"\n  {d}\n     -> {os.path.realpath(d)}  {p['width']}x{p['height']} @ {p['fps']} fps  snapshot {fn}")
        try:
            fm = subprocess.run(["v4l2-ctl", "-d", d, "--list-formats-ext"], capture_output=True, text=True, timeout=5)
            (out / (fn.stem + "_formats.txt")).write_text(fm.stdout + fm.stderr)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass
    bar.step()
bar.close()
print(f"\nOpen the snapshots in {out}, then run --assign with the three by-path names.")
