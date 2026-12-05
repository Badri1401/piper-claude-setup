#!/usr/bin/env python3
"""Capture calibration data (live window; keys go to the window). Data -> ~/piper_rig_data/sessions/<session>/.

  intrinsics : python piper_rig/capture.py intrinsics --cam left_wrist --session s1
               no arm. Hold the board in front of the camera (tilted, near, far, all image corners); SPACE = capture.
  handeye    : python piper_rig/capture.py handeye --arm left --session s1 [--move]
               board FIXED flat on the table. Wrist camera sees it from 12-20 different arm poses; SPACE = capture.
               Also records the external camera at every capture. Do the left AND right arm without moving the board.
  pivot      : python piper_rig/capture.py pivot --arm left --corner <id> --session s2 [--move]
               fingers CLOSED; fingertips touch one board corner near the centre (ids: board_check.py --cam; centre corners
               9x12: 43 or 44, 5x7: 9, 10, 13 or 14, 6x8: 17, 4x6: 7) from 5-8 tilts; SPACE each.

Without --move the tool only READS the arm (move it your own way). With --move: keyboard jog, small steps at
--speed percent, inside a box around the start pose. Never disables the arm. E-stop in reach.
Keys: SPACE capture | x delete last capture | q finish | c close gripper (pivot, --move) | (with --move) """
import argparse
import json
import os
import sys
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
ap.add_argument("--no-others", action="store_true", help="do not show the other cameras beside the main view")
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


def confirm_in_window(name):
    """--move without a terminal: ENTER in this window enables the arm, q / ESC quits. Nothing moves before."""
    img = np.zeros((360, 1100, 3), np.uint8)
    for k, (t, c) in enumerate([("--move: the arm will be ENABLED and hold its pose.", (255, 255, 255)),
                                ("E-STOP IN YOUR HAND.", (0, 0, 255)),
                                ("ENTER (in this window) = enable    q / ESC = quit, nothing moves", (0, 255, 255))]):
        cv2.putText(img, t, (30, 90 + 90 * k), cv2.FONT_HERSHEY_SIMPLEX, 1.0, c, 2)
    while True:
        cv2.imshow(name, img)
        k = cv2.waitKey(50) & 0xFF
        if k in (13, 10):
            print("enabled from the window (ENTER)", flush=True)
            cv2.destroyWindow(name)
            return
        if k in (ord("q"), 27):
            raise SystemExit("not confirmed in the window: nothing moved")


def with_others(disp):
    """The main view, and every other camera stacked small on its right (labels only, no detection)."""
    if not others:
        return disp
    h = disp.shape[0]
    th = h // len(others)
    tiles = []
    for c, cam in others.items():
        try:
            f = cam.read()
            t = cv2.resize(f, (int(f.shape[1] * th / f.shape[0]), th))
        except RuntimeError as e:
            t = np.zeros((th, int(th * 1.6), 3), np.uint8)
            cv2.putText(t, str(e)[:40], (10, th // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.putText(t, c, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        tiles.append(t)
    w = max(t.shape[1] for t in tiles)
    col = np.zeros((h, w, 3), np.uint8)
    for k, t in enumerate(tiles):
        col[k * th:k * th + t.shape[0], :t.shape[1]] = t
    out = np.hstack([disp, col])
    if out.shape[1] > 1900:                     # the Jetson screen is 1920 wide
        out = cv2.resize(out, None, fx=1900 / out.shape[1], fy=1900 / out.shape[1])
    return out

cal = cc.load_calib()
bcfg = cc.load_board_cfg()
board = cc.make_board(bcfg)
NMAX = (bcfg["squares_x"] - 1) * (bcfg["squares_y"] - 1)
if a.mode == "pivot" and not 0 <= a.corner < NMAX:
    ap.error(f"--corner {a.corner}: this board has corners 0..{NMAX - 1} (see them live: board_check.py --cam ...)")
out = cc.session_dir(a.session)
cc.session_board(out, bcfg)                    # the session remembers its board; another board -> refused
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
others = {}                                   # view only: every other camera, small, beside the main view
if not a.no_others:
    for c in cc.CAMS:
        if c in cams or str(cal["cameras"][c]["device"]).startswith("FILL_ME"):
            continue
        try:
            others[c] = cc.Cam(cal["cameras"][c]["device"], cal["cameras"][c]["stream"])
        except RuntimeError as e:                 # a view-only feed must never stop a calibration
            print(f"{c}: not shown ({e})")
K = D = None
if a.mode == "handeye":
    if cal["cameras"][view_cam]["intrinsics"].get("K") is not None:
        K, D = cc.KD(cal, view_cam)
    else:   # no lens calibration yet: these captures also give it (solve.py intrinsics --from handeye); no PnP check
        print(f"{view_cam}: no intrinsics yet. Captures are kept WITHOUT the PnP check; solve them first with\n"
              f"  solve.py intrinsics --cam {view_cam} --from handeye --session {a.session}\n"
              "Spread the board over the whole picture (coverage grid) and tilt the camera: 15-20 captures.")
arm = jog = None
if a.mode != "intrinsics":
    arm = cc.open_arm(cal["arms"][a.arm]["can"])
    if a.move:
        print("--move: the arm will be ENABLED and hold its pose. E-stop in reach. Enter to continue, Ctrl+C to stop.")
        if sys.stdin.isatty():
            input()
        else:                                     # started without a terminal: the operator confirms in the window
            confirm_in_window(f"{a.mode}_{a.arm}")
        jog = cc.Jog(arm, a.speed, a.box_cm / 100, z_floor_drop_m=a.box_cm / 100)

msg = "SPACE capture, x delete last, q finish" + ("" if jog is None else " | " + jog.HELP)
banner = ["", (0, 0, 0), 0.0]          # text, colour, show until (on-screen answer to every key press)


def say(text, ok):
    """Print AND show it in the window for 2.5 s (the terminal may not be visible)."""
    print(text, flush=True)
    banner[:] = [text, (0, 200, 0) if ok else (0, 0, 255), time.time() + 2.5]


def show(frame):
    if time.time() < banner[2]:
        h, w = frame.shape[:2]
        (tw, th), _ = cv2.getTextSize(banner[0], cv2.FONT_HERSHEY_SIMPLEX, 1.1, 3)
        x0, y0 = max(10, (w - tw) // 2), h - 40
        cv2.rectangle(frame, (x0 - 15, y0 - th - 20), (x0 + tw + 15, y0 + 20), banner[1], -1)
        cv2.putText(frame, banner[0], (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 3)
    return frame
CELL_NAMES = [["TOP-LEFT", "TOP", "TOP-RIGHT"], ["LEFT", "CENTRE", "RIGHT"], ["BOTTOM-LEFT", "BOTTOM", "BOTTOM-RIGHT"]]


def coverage(frame, shape):
    """intrinsics: 3x3 grid over the picture; a cell is covered by a capture with >= 5 corners in it. Uncovered cells
    are outlined red, and the top line names the next one to fill (corners of the picture fix the lens distortion)."""
    H, W = shape[:2]
    cnt = np.zeros((3, 3), int)
    near = 0
    for r in rows:
        px = np.array(r[view_cam]["px"])
        span = px.max(0) - px.min(0)
        near += span[0] * span[1] > 0.2 * W * H
        hit = np.zeros((3, 3), int)
        for x, y in px:
            hit[min(int(y / H * 3), 2), min(int(x / W * 3), 2)] += 1
        cnt += hit >= 5
    h, w = frame.shape[:2]
    for i in range(3):
        for j in range(3):
            p0, p1 = (j * w // 3, i * h // 3), ((j + 1) * w // 3 - 1, (i + 1) * h // 3 - 1)
            ok = cnt[i, j] >= 2
            cv2.rectangle(frame, p0, p1, (0, 200, 0) if ok else (0, 0, 255), 2 if ok else 3)
            cv2.putText(frame, f"{cnt[i, j]}", (p0[0] + 8, p1[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (0, 200, 0) if ok else (0, 0, 255), 2)
    todo = [(cnt[i, j], CELL_NAMES[i][j]) for i in range(3) for j in range(3) if cnt[i, j] < 2]
    if todo:
        nxt = "NEXT: put the board in the " + min(todo)[1] + " of the picture (red boxes need 2 captures each)"
    elif near < 4:
        nxt = f"NEXT: board CLOSE to the camera, filling most of the picture, tilted ({near}/4 done)"
    elif len(rows) < 20:
        nxt = f"NEXT: tilt the board ~30 deg left/right/up/down in different places ({len(rows)}/20)"
    else:
        nxt = "ENOUGH: press q"
    cv2.rectangle(frame, (0, h - 110), (w, h - 72), (0, 0, 0), -1)          # above the CAPTURED/REJECTED banner
    cv2.putText(frame, nxt, (10, h - 82), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)
    return frame


_retry = {}


def grab(name, full=False):
    """Newest frame of a camera, or None while it is lost (USB dropout: flaky cable). A lost camera is reopened every
    2 s, so the window survives a dropout instead of crashing; the captures so far are already on disk.
    full=True: the whole side-by-side frame (both eyes)."""
    try:
        return cams[name].read(full=full)
    except RuntimeError:
        pass
    if time.time() - _retry.get(name, 0) > 2.0:
        _retry[name] = time.time()
        try:
            cams[name].close()
            cams[name] = cc.Cam(cal["cameras"][name]["device"], cal["cameras"][name]["stream"])
            print(f"{name}: camera back", flush=True)
            return cams[name].read(full=full)
        except (RuntimeError, cv2.error) as e:
            print(f"{name}: camera lost ({e})", flush=True)
    return None


try:
    while True:
        img = grab(view_cam)
        if img is None:                                  # nothing to aim with: show it, take no captures, q still quits
            lost = np.zeros((600, 1150, 3), np.uint8)
            for k, t in enumerate([f"CAMERA LOST: {view_cam}", "check its USB cable; reconnecting every 2 s",
                                   f"{len(rows)} captures saved so far   |   q = quit"]):
                cv2.putText(lost, t, (30, 120 + 90 * k), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255) if k == 0 else (255, 255, 255), 2)
            cv2.imshow(tag, lost)
            if (cv2.waitKey(100) & 0xFF) == ord("q"):
                break
            continue
        det = cc.detect(img, board)
        n = 0 if det is None else len(det["ids"])
        extra = ""
        if a.mode == "handeye" and K is not None and det is not None and n >= 6:
            _, rms = cc.board_pose(det, board, K, D)
            extra = f"  pnp {rms:.2f}px"
        if a.mode == "handeye" and len(rows) >= 2:
            R0 = cc.T_pose(rows[0]["pose"])[:3, :3]
            rr = max(cc.rot_deg(R0.T @ cc.T_pose(r["pose"])[:3, :3]) for r in rows)
            extra += f"  rotation range {rr:.0f} deg (want > 40)"
        hint = "" if n >= a.min_corners else (f"\nboard NOT detected ({n} < {a.min_corners} corners): bring it closer, "
                                                "less glare, hold still")
        txt = f"{tag}: {len(rows)} captures | {n}/{NMAX} corners{extra}\n{(jog.msg if jog else msg)[:110]}{hint}"
        col = (0, 255, 0) if n >= a.min_corners else (0, 0, 255)
        disp = cv2.resize(cc.draw(img, det, txt, col), None, fx=0.6, fy=0.6)
        if a.mode == "intrinsics" or (a.mode == "handeye" and K is None):
            disp = coverage(disp, img.shape)
        disp = with_others(show(disp))
        cv2.imshow(tag, disp)
        if os.environ.get("CAPTURE_DUMP"):                       # test: save what the operator sees
            cv2.imwrite(os.environ["CAPTURE_DUMP"], disp)
        k = cv2.waitKey(30) & 0xFF
        ch = chr(k) if k < 255 else ""
        if ch == "q":
            break
        if ch == "x" and rows:
            rows.pop()
            log.write_text("".join(json.dumps(r) + "\n" for r in rows))
            say(f"deleted capture #{len(rows)}  ({len(rows)} left)", True)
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
                say("REJECTED: the arm moved during the capture (let go / wait)", False)
                continue
            rec["pose"] = [float(v) for v in pose]
        if a.mode != "pivot":
            full = grab(view_cam, full=True)                # one frame: the calibrated eye is cut from it
            img = None if full is None else cc.crop_eye(full, cal["cameras"][view_cam]["stream"])
            if img is None:
                say(f"REJECTED: {view_cam} camera lost (USB)", False)
                continue
            det = cc.detect(img, board)
            if det is None or len(det["ids"]) < a.min_corners:
                say(f"REJECTED: {0 if det is None else len(det['ids'])} corners (need >= {a.min_corners})", False)
                rj = out / "rejected"                               # keep it: why it failed can be checked later
                rj.mkdir(exist_ok=True)
                cv2.imwrite(str(rj / f"{a.mode}_{view_cam}_{time.strftime('%H%M%S')}.jpg"), img)
                continue
            if a.mode == "handeye" and K is not None:
                _, rms = cc.board_pose(det, board, K, D)
                if rms > a.max_rms_px:
                    say(f"REJECTED: PnP rms {rms:.2f} px > {a.max_rms_px} (blur / glare / not flat)", False)
                    continue
                rec["pnp_rms_px"] = rms
            rec[view_cam] = {"ids": det["ids"].tolist(), "px": det["px"].round(3).tolist(), "size": list(img.shape[1::-1])}
            cv2.imwrite(str(imgdir / f"{rec['i']:03d}_{view_cam}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if full.shape[1] != img.shape[1]:               # both eyes, for stereo_calib.py
                cv2.imwrite(str(imgdir / f"{rec['i']:03d}_{view_cam}_full.jpg"), full, [cv2.IMWRITE_JPEG_QUALITY, 95])
            efull = grab("external", full=True) if ext_ok else None
            eimg = None if efull is None else cc.crop_eye(efull, cal["cameras"]["external"]["stream"])
            if eimg is not None:
                edet = cc.detect(eimg, board)
                rec["external"] = None if edet is None else {"ids": edet["ids"].tolist(), "px": edet["px"].round(3).tolist(),
                                                             "size": list(eimg.shape[1::-1])}
                cv2.imwrite(str(imgdir / f"{rec['i']:03d}_external.jpg"), eimg, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if efull.shape[1] != eimg.shape[1]:
                    cv2.imwrite(str(imgdir / f"{rec['i']:03d}_external_full.jpg"), efull, [cv2.IMWRITE_JPEG_QUALITY, 95])
        else:
            rec["corner"] = a.corner
        rows.append(rec)
        with open(log, "a") as f:
            f.write(json.dumps(rec) + "\n")
        say(f"CAPTURED #{rec['i']}" + (f"  corners {len(rec[view_cam]['ids'])}" if view_cam in rec else "") +
            f"  ({len(rows)} total)", True)
finally:
    for c in list(cams.values()) + list(others.values()):
        c.close()
    cv2.destroyAllWindows()

if a.mode == "pivot" and arm is not None:
    print("\nJaw direction: point the gripper roughly straight down now (current pose is used).")
    ans = ""
    q = f"Do the {a.arm} jaws close along this arm's base x (forward/back) or base y (left/right)? [x/y]"
    if sys.stdin.isatty():
        while ans not in ("x", "y"):
            ans = input(q + " ").strip()
    else:                                         # started without a terminal: answer in a window
        img = np.zeros((300, 1500, 3), np.uint8)
        for k, t in enumerate(["Point the gripper roughly straight down now (this pose is used).",
                               f"Do the {a.arm.upper()} jaws close along base x (forward/back) or base y (left/right)?",
                               "press x or y in this window"]):
            cv2.putText(img, t, (30, 80 + 80 * k), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255) if k == 2 else (255, 255, 255), 2)
        while ans not in ("x", "y"):
            cv2.imshow("jaw direction", img)
            k = cv2.waitKey(100) & 0xFF
            ans = chr(k) if k < 255 else ""
        cv2.destroyAllWindows()
    print(f"jaw direction: base {ans}", flush=True)
    pose = arm.pose()
    (out / f"pivot_{a.arm}_jaw.json").write_text(json.dumps({"pose": [float(v) for v in pose],
                                                             "jaw_dir_base": [1, 0, 0] if ans == "x" else [0, 1, 0]}))
print(f"{len(rows)} captures in {log}")
