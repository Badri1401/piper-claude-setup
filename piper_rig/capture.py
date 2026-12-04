#!/usr/bin/env python3
"""Capture calibration data (live window; keys go to the window). Data -> ~/piper_rig_data/sessions/<session>/.

  intrinsics : python piper_rig/capture.py intrinsics --cam left_wrist --session s1
               no arm. Hold the board in front of the camera (tilted, near, far, all image corners); SPACE = capture.
  handeye    : python piper_rig/capture.py handeye --arm left --session s1 [--move]
               board FIXED flat on the table. Wrist camera sees it from 12-20 different arm poses; SPACE = capture.
               Also records the external camera at every capture. Do the left AND right arm without moving the board.
  pivot      : python piper_rig/capture.py pivot --arm left --corner 40 --session s1 [--move]
               fingers CLOSED; fingertips touch board corner 40 (ids: board_check.py --cam) from 5-8 tilts; SPACE each.

Without --move the tool only READS the arm (move it your own way). With --move: keyboard jog, small steps at
--speed percent, inside a box around the start pose. Never disables the arm. E-stop in reach.
Keys: SPACE capture | x delete last capture | q finish | c close gripper (pivot, --move) | (with --move) """
import argparse
import json
import time

import cv2
import numpy as np

import calib_core as cc

ap = argparse.ArgumentParser(description=__doc__ + cc.Jog.HELP, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("mode", choices=["intrinsics", "handeye", "pivot"])
ap.add_argument("--session", required=True)
ap.add_argument("--cam", choices=cc.CAMS)
ap.add_argument("--arm", choices=cc.ARMS)
ap.add_argument("--corner", type=int, help="pivot: id of the board corner the fingertips touch")
ap.add_argument("--move", action="store_true", help="jog the arm with the keyboard (else read-only)")
ap.add_argument("--speed", type=int, default=10, help="jog speed percent (max 20)")
ap.add_argument("--box-cm", type=float, default=20.0, help="jog box half-size around the start pose")
ap.add_argument("--min-corners", type=int, default=12)
ap.add_argument("--max-rms-px", type=float, default=1.0)
a = ap.parse_args()
if a.mode == "intrinsics" and not a.cam:
    ap.error("intrinsics needs --cam")
if a.mode != "intrinsics" and not a.arm:
    ap.error(f"{a.mode} needs --arm")
if a.mode == "pivot" and a.corner is None:
    ap.error("pivot needs --corner")
if a.speed > 20:
    ap.error("--speed above 20 % is refused (safety.speed_percent_max)")
cc.need_display()

cal = cc.load_calib()
bcfg = cc.load_board_cfg()
board = cc.make_board(bcfg)
NMAX = (bcfg["squares_x"] - 1) * (bcfg["squares_y"] - 1)
out = cc.session_dir(a.session)
tag = f"{a.mode}_{a.cam or a.arm}"
log = out / f"{tag}.jsonl"
imgdir = out / tag
imgdir.mkdir(exist_ok=True)
rows = [json.loads(l) for l in log.read_text().splitlines()] if log.exists() else []
print(f"{log}: {len(rows)} captures already there (new ones are appended)")

view_cam = a.cam if a.mode == "intrinsics" else f"{a.arm}_wrist"
cams = {view_cam: cc.Cam(cal["cameras"][view_cam]["device"], cal["cameras"][view_cam]["stream"])}
ext_ok = a.mode == "handeye" and not str(cal["cameras"]["external"]["device"]).startswith("FILL_ME")
if ext_ok:
    cams["external"] = cc.Cam(cal["cameras"]["external"]["device"], cal["cameras"]["external"]["stream"])
K = D = None
if a.mode == "handeye":
    K, D = cc.KD(cal, view_cam)
arm = jog = None
if a.mode != "intrinsics":
    arm = cc.open_arm(cal["arms"][a.arm]["can"])
    if a.move:
        print("--move: the arm will be ENABLED and hold its pose. E-stop in reach. Enter to continue, Ctrl+C to stop.")
        input()
        jog = cc.Jog(arm, a.speed, a.box_cm / 100, z_floor_drop_m=a.box_cm / 100)

msg = "SPACE capture, x delete last, q finish" + ("" if jog is None else " | " + jog.HELP)
try:
    while True:
        img = cams[view_cam].read()
        det = cc.detect(img, board)
        n = 0 if det is None else len(det["ids"])
        extra = ""
        if a.mode == "handeye" and det is not None and n >= 6:
            _, rms = cc.board_pose(det, board, K, D)
            extra = f"  pnp {rms:.2f}px"
        if a.mode == "handeye" and len(rows) >= 2:
            R0 = cc.T_pose(rows[0]["pose"])[:3, :3]
            rr = max(cc.rot_deg(R0.T @ cc.T_pose(r["pose"])[:3, :3]) for r in rows)
            extra += f"  rotation range {rr:.0f} deg (want > 40)"
        txt = f"{tag}: {len(rows)} captures | {n}/{NMAX} corners{extra}\n{(jog.msg if jog else msg)[:110]}"
        cv2.imshow(tag, cv2.resize(cc.draw(img, det, txt), None, fx=0.6, fy=0.6))
        k = cv2.waitKey(30) & 0xFF
        ch = chr(k) if k < 255 else ""
        if ch == "q":
            break
        if ch == "x" and rows:
            rows.pop()
            log.write_text("".join(json.dumps(r) + "\n" for r in rows))
            print(f"deleted capture {len(rows)}")
            continue
        if jog is not None and ch == "c" and a.mode == "pivot":
            arm.move(arm.pose(), 0.0)                          # close the gripper (hw.PiperX.move: width 0)
            jog.msg = "gripper closing (width 0)"
            continue
        if jog is not None and ch and jog.key(ch):
            continue
        if ch != " ":
            continue
        # ------------------------------------------------------------------ one capture
        rec = {"i": len(rows), "t": cc.now()}
        if arm is not None:
            pose = cc.still_pose(arm)
            if pose is None:
                print("REJECTED: the arm moved during the capture (let go / wait)")
                continue
            rec["pose"] = [float(v) for v in pose]
        if a.mode != "pivot":
            img = cams[view_cam].read()
            det = cc.detect(img, board)
            if det is None or len(det["ids"]) < a.min_corners:
                print(f"REJECTED: {0 if det is None else len(det['ids'])} corners (< {a.min_corners})")
                continue
            if a.mode == "handeye":
                _, rms = cc.board_pose(det, board, K, D)
                if rms > a.max_rms_px:
                    print(f"REJECTED: PnP rms {rms:.2f} px > {a.max_rms_px} (blur / glare / board not flat)")
                    continue
                rec["pnp_rms_px"] = rms
            rec[view_cam] = {"ids": det["ids"].tolist(), "px": det["px"].round(3).tolist(), "size": list(img.shape[1::-1])}
            cv2.imwrite(str(imgdir / f"{rec['i']:03d}_{view_cam}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if ext_ok:
                eimg = cams["external"].read()
                edet = cc.detect(eimg, board)
                rec["external"] = None if edet is None else {"ids": edet["ids"].tolist(), "px": edet["px"].round(3).tolist(),
                                                             "size": list(eimg.shape[1::-1])}
                cv2.imwrite(str(imgdir / f"{rec['i']:03d}_external.jpg"), eimg, [cv2.IMWRITE_JPEG_QUALITY, 95])
        else:
            rec["corner"] = a.corner
        rows.append(rec)
        with open(log, "a") as f:
            f.write(json.dumps(rec) + "\n")
        print(f"CAPTURED #{rec['i']}" + (f"  corners {len(rec[view_cam]['ids'])}" if view_cam in rec else ""))
finally:
    for c in cams.values():
        c.close()
    cv2.destroyAllWindows()

if a.mode == "pivot" and arm is not None:
    print("\nJaw direction: point the gripper roughly straight down now (current pose is used).")
    ans = ""
    while ans not in ("x", "y"):
        ans = input(f"Do the {a.arm} jaws close along this arm's base x (forward/back) or base y (left/right)? [x/y] ").strip()
    pose = arm.pose()
    (out / f"pivot_{a.arm}_jaw.json").write_text(json.dumps({"pose": [float(v) for v in pose],
                                                             "jaw_dir_base": [1, 0, 0] if ans == "x" else [0, 1, 0]}))
print(f"{len(rows)} captures in {log}")
