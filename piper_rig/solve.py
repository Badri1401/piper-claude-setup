#!/usr/bin/env python3
"""Solve the captured data and write the results into the calibration file (old file kept in backups/).

  python piper_rig/solve.py intrinsics --cam left_wrist --session s1
  python piper_rig/solve.py intrinsics --cam left_wrist --from handeye --session s2   # lens from the hand-eye captures
  python piper_rig/solve.py intrinsics --cam external --from fixed --session s2       # fixed camera, fixed board
  python piper_rig/solve.py handeye    --arm left --session s1        # needs that wrist camera's intrinsics
  python piper_rig/solve.py world      --session s1                   # needs handeye of BOTH arms, same board placement
  python piper_rig/solve.py pivot      --arm left --session s1        # needs handeye of that arm (pinch-touch gate)

Each prints its numbers against the limits (PASS/FAIL). Limits marked (proposed) are this tool's suggestion, not agreed.
"""
import argparse
import json
import sys

import numpy as np

import calib_core as cc
import calib_math as cm

LIM = {"intr_rms_px": 1.0, "intr_views": 12, "he_n": 10, "he_rot_deg": 30.0, "he_spread_mm": 5.0, "he_loo_mm": 5.0,
       "ext_spread_mm": 3.0, "base_tilt_deg": 2.0, "pivot_n": 5, "pivot_rot_deg": 20.0, "pivot_rms_mm": 2.0,
       "tcp_offaxis_mm": 5.0, "touch_mm": 10.0}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("what", choices=["intrinsics", "handeye", "world", "pivot"])
ap.add_argument("--session", required=True)
ap.add_argument("--cam", choices=cc.CAMS)
ap.add_argument("--arm", choices=cc.ARMS)
ap.add_argument("--from", dest="src", choices=["intrinsics", "handeye", "fixed"], default="intrinsics",
                help="intrinsics: which captures. handeye = the wrist camera views of that arm's hand-eye session; "
                     "fixed = external camera, ONE fixed view of the table board (focal length only, no distortion)")
ap.add_argument("--exclude", type=int, nargs="*", default=[], help="capture numbers to leave out")
ap.add_argument("--accept", metavar="REASON", help="handeye, world: write even if only (proposed) limits fail; the reason "
                "and the failing numbers are stored with the result (the operator's decision, not a new limit)")
a = ap.parse_args()

cal = cc.load_calib()
sdir = cc.DATA / "sessions" / a.session
_ses, _cur = cc.session_board(sdir), cc.load_board_cfg()
# the board this session was captured with; the active board.json when it is the same board (it may carry a newer
# thickness measurement)
bcfg = _cur if _ses is None or all(_ses.get(k) == _cur.get(k) for k in cc.BOARD_KEYS) else _ses
board = cc.make_board(bcfg)
fails = []


def row(name, val, lim, ok, fmt="{:.2f}"):
    st = "PASS" if ok else "FAIL"
    if not ok:
        fails.append(name)
    print(f"{st:4}  {name:34} {fmt.format(val) if val is not None else '-':>10}   limit {lim}")


def try_accept(**numbers):
    """--accept REASON: if every failed limit is a (proposed) one, record the operator's decision and let the result
    be written. -> the record to store with the result, or None."""
    if not (fails and a.accept):
        return None
    hard = [f for f in fails if "proposed)" not in f]   # "(proposed)" or "(merged, proposed)"
    if hard:
        print(f"--accept ignored: {hard} are not proposed limits")
        return None
    rec = {"reason": a.accept, "failed": list(fails), "at": cc.now(), **numbers}
    print(f"ACCEPTED by the operator despite {fails}: {a.accept}")
    fails.clear()
    return rec


def load(tag):
    p = sdir / f"{tag}.jsonl"
    if not p.exists():
        sys.exit(f"{p} missing: capture first")
    return [r for r in (json.loads(l) for l in p.read_text().splitlines()) if r["i"] not in a.exclude]


def M(T):
    return np.asarray(T, float).round(9).tolist()


def external_rows():
    """Every capture of this session that holds an external camera view (both arms' hand-eye, intrinsics)."""
    rows = []
    for tag in ("handeye_left", "handeye_right", "intrinsics_external"):
        p = sdir / f"{tag}.jsonl"
        if p.exists():
            rows += [r for r in (json.loads(l) for l in p.read_text().splitlines()) if r.get("external")]
    return rows


def merge_fixed(rows):
    """The external camera never moves and the board is taped down: every capture is the same view, with different
    corners hidden by the arms. A corner half hidden by a gripper is found a few px off: keep a corner only where
    >= 2 captures agree within 1 px (median of those). -> ids, px, dropped, median jitter, corners seen."""
    seen = {}
    for r in rows:
        for i, xy in zip(np.ravel(r["external"]["ids"]), np.reshape(r["external"]["px"], (-1, 2))):
            seen.setdefault(int(i), []).append(xy)
    ids, px, dropped, jits = [], [], [], []
    for i in sorted(seen):
        obs = np.array(seen[i])
        dev = np.linalg.norm(obs - np.median(obs, axis=0), axis=1)
        good = obs[dev <= 1.0]
        jits.append(float(dev.max()))
        if len(good) >= 2 and (len(obs) > 2 or len(good) == len(obs)):
            ids.append(i)
            px.append(np.median(good, axis=0))
        else:
            dropped.append(i)
    return ids, np.array(px), dropped, float(np.median(jits)), len(seen)


boards = cal.setdefault("board_placements", {}).setdefault(a.session, {})

if a.what == "intrinsics" and a.src == "fixed":
    # the external camera never moves and the board is taped down: every capture is the same view, with different
    # corners hidden by the arms. Merge them (median pixel per corner id) into one view.
    if a.cam != "external":
        ap.error("--from fixed: only --cam external")
    rows = external_rows()                                     # --exclude does not apply here
    if not rows:
        sys.exit(f"no external camera views in session {a.session}: capture handeye (or intrinsics --cam external) first")
    ids, px, dropped, jit, nseen = merge_fixed(rows)
    size = rows[0]["external"]["size"]
    nmax = len(cc.board_corners(board))
    print(f"      {len(rows)} captures merged: {nseen}/{nmax} corners seen, {len(ids)} kept (>= 2 agree within 1 px), "
          f"dropped {dropped}")
    row("corners kept", len(ids), ">= 12", len(ids) >= 12, "{:d}")
    row("median corner jitter px (camera/board moved?)", jit, "<= 1", jit <= 1.0)
    if len(ids) < 4:
        sys.exit("too few corners to solve")
    res = cm.intrinsics_fixed_view(ids, px, board, size)
    row("reprojection rms px (proposed)", res["rms_px"], f"<= {LIM['intr_rms_px']}", res["rms_px"] <= LIM["intr_rms_px"])
    K = np.array(res["K"])
    dd = abs(res["dist_k1_m"] - res["dist_m"]) * 1000
    print(f"      f {K[0, 0]:.1f} px, principal point fixed at the centre ({K[0, 2]:.1f}, {K[1, 2]:.1f}), distortion 0 (not measurable)")
    print(f"      camera {res['dist_m'] * 1000:.0f} mm from the board origin. With k1 free: f {res['f_k1']:.1f}, k1 {res['k1']:+.3f}, "
          f"distance {res['dist_k1_m'] * 1000:.0f} mm -> expect about +-{dd:.0f} mm on this camera's pose")
    if size != cal["cameras"]["external"]["intrinsics"]["size"]:
        fails.append("size")
        print(f"FAIL  image size {size} != calibration file {cal['cameras']['external']['intrinsics']['size']}")
    if not fails:
        cal["cameras"]["external"]["intrinsics"].update(
            K=res["K"], D=res["D"], size=size, rms_px=res["rms_px"], n_views=1, n_corners=len(ids),
            model="pinhole, one fixed view: f only, principal point = centre, no distortion",
            pose_uncertainty_mm=round(dd, 1),
            _source=f"solve.py intrinsics --from fixed ({len(rows)} captures merged), session {a.session}, {cc.now()}")
        cc.save_calib(cal, what=f"intrinsics external, fixed view ({a.session})")

elif a.what == "intrinsics":
    if not a.cam:
        ap.error("--cam")
    if a.src == "handeye":
        if not a.cam.endswith("_wrist"):
            ap.error("--from handeye: only a wrist camera (the external camera sees the board from one place only)")
        rows = [r for r in load(f"handeye_{a.cam[:-len('_wrist')]}") if r.get(a.cam)]
    else:
        rows = load(f"intrinsics_{a.cam}")
    if not rows:
        sys.exit(f"no {a.cam} views in session {a.session}")
    views = [{"ids": np.array(r[a.cam]["ids"]), "px": np.array(r[a.cam]["px"])} for r in rows]
    size = rows[0][a.cam]["size"]
    res = cm.intrinsics(views, board, size)
    row("views", res["n_views"], f">= {LIM['intr_views']}", res["n_views"] >= LIM["intr_views"], "{:d}")
    row("reprojection rms px (proposed)", res["rms_px"], f"<= {LIM['intr_rms_px']}", res["rms_px"] <= LIM["intr_rms_px"])
    worst = int(np.argmax(res["per_view_px"]))
    print(f"      worst view #{rows[worst]['i']}: {res['per_view_px'][worst]:.2f} px (leave it out with --exclude)")
    K = np.array(res["K"])
    print(f"      fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  D {np.round(res['D'], 4).tolist()}")
    if size != cal["cameras"][a.cam]["intrinsics"]["size"]:
        fails.append("size")
        print(f"FAIL  image size {size} != calibration file {cal['cameras'][a.cam]['intrinsics']['size']}")
    if not fails:
        cal["cameras"][a.cam]["intrinsics"].update(K=res["K"], D=res["D"], size=size, rms_px=res["rms_px"],
                                                   n_views=res["n_views"], _source=f"solve.py intrinsics --from {a.src}, session {a.session}, {cc.now()}")
        cc.save_calib(cal, what=f"intrinsics {a.cam} ({a.session})")

elif a.what == "handeye":
    if not a.arm:
        ap.error("--arm")
    cam = f"{a.arm}_wrist"
    K, D = cc.KD(cal, cam)
    rows = load(f"handeye_{a.arm}")
    A, B = [], []
    for r in rows:
        T, rms = cc.solve_pnp(cc.board_corners(board)[r[cam]["ids"]], np.array(r[cam]["px"]), K, D)
        A.append(cc.T_pose(r["pose"]))
        B.append(T)
    res = cm.hand_eye(A, B)
    row("captures", res["n"], f">= {LIM['he_n']}", res["n"] >= LIM["he_n"], "{:d}")
    row("arm rotation range deg", res["rotation_range_deg"], f">= {LIM['he_rot_deg']}", res["rotation_range_deg"] >= LIM["he_rot_deg"])
    row("board spread mm (proposed)", res["board_spread_mm"], f"<= {LIM['he_spread_mm']}", res["board_spread_mm"] <= LIM["he_spread_mm"])
    row("leave-one-out max mm (proposed)", res["loo_max_mm"], f"<= {LIM['he_loo_mm']}",
        res["loo_max_mm"] is not None and res["loo_max_mm"] <= LIM["he_loo_mm"])
    print(f"      method {res['method']}; all methods: {res['methods']}")
    X = res["T_flange_cam"]
    print(f"      camera {np.linalg.norm(X[:3, 3]) * 1000:.1f} mm from the flange origin, t = {np.round(X[:3, 3] * 1000, 1).tolist()} mm")
    if np.linalg.norm(X[:3, 3]) > 0.2:
        fails.append("distance")
        print("FAIL  wrist camera more than 0.2 m from the flange: wrong arm/camera pairing?")
    # external camera: board pose from the merged fixed view (all captures of the session; the arms hide different
    # corners in each, so one PnP per capture would mostly measure the occlusion, not the camera)
    ext = external_rows()
    if ext and cal["cameras"]["external"]["intrinsics"].get("K") is not None:
        Ke, De = cc.KD(cal, "external")
        eids, epx, _, _, _ = merge_fixed(ext)
        if len(eids) >= 6:
            Te, erms = cc.solve_pnp(cc.board_corners(board)[eids], epx, Ke, De)
            row("external board PnP rms px (merged, proposed)", erms, f"<= {LIM['intr_rms_px']}", erms <= LIM["intr_rms_px"])
            boards["T_external_board"] = M(Te)
        else:
            print(f"INFO  external camera: only {len(eids)} stable corners, no board pose")
    else:
        print("INFO  external camera: no board views or no intrinsics yet (world solve needs them)")
    accepted = try_accept(board_spread_mm=round(res["board_spread_mm"], 2),
                          board_spread_deg=round(res["board_spread_deg"], 3), loo_max_mm=res["loo_max_mm"])
    if not fails:
        if accepted:
            cal["cameras"][cam]["extrinsics"]["accepted"] = accepted
        else:
            cal["cameras"][cam]["extrinsics"].pop("accepted", None)
        boards[f"T_{a.arm}base_board"] = M(res["T_base_board"])
        boards[f"{a.arm}_wristcam_in_board"] = (cc.inv(B[0]))[:3, 3].tolist()
        cal["cameras"][cam]["extrinsics"].update(
            T_flange_camera=M(X), method=f"ChArUco eye-in-hand, OpenCV {res['method']}, {res['n']} poses",
            error_mm=round(res["board_spread_mm"], 2), _source=f"solve.py handeye, session {a.session}, {cc.now()}")
        cc.save_calib(cal, what=f"handeye {a.arm} ({a.session})")

elif a.what == "world":
    need = ["T_leftbase_board", "T_rightbase_board", "T_external_board"]
    miss = [k for k in need if k not in boards]
    if miss:
        sys.exit(f"session {a.session} lacks {miss}: run handeye for both arms (and external intrinsics) first")
    if bcfg.get("thickness_mm") is None:
        sys.exit("board thickness unknown: board_check.py --set-measured ... --thickness-mm")
    corners = cc.board_corners(board)
    w = cm.world_frame(np.array(boards["T_leftbase_board"]), np.array(boards["T_rightbase_board"]),
                       bcfg["thickness_mm"] / 1000, corners.mean(axis=0), boards["left_wristcam_in_board"])
    for arm in cc.ARMS:
        r = w[arm]
        row(f"{arm} base tilt deg (proposed)", r["base_tilt_deg"], f"<= {LIM['base_tilt_deg']} (rig.py models yaw only)",
            r["base_tilt_deg"] <= LIM["base_tilt_deg"])
        print(f"      {arm} base xyz {np.round(r['base_xyz_m'], 4).tolist()} m, yaw {r['base_yaw_deg']:.2f} deg")
    bc = w["board_center_world"]
    row("board centre in front of the bases (x>0)", bc[0], "> 0 (else left/right CAN swapped)", bc[0] > 0, "{:.3f}")
    T_w_ext = w["T_world_board"] @ cc.inv(np.array(boards["T_external_board"]))
    print(f"      external camera at {np.round(T_w_ext[:3, 3], 3).tolist()} m (world)")
    accepted = try_accept(**{f"{arm}_base_tilt_deg": round(w[arm]["base_tilt_deg"], 3) for arm in cc.ARMS})
    if not fails:
        for arm in cc.ARMS:
            A_ = cal["arms"][arm]
            if accepted:
                A_["_base_accepted"] = accepted
            else:
                A_.pop("_base_accepted", None)
            A_.update(base_xyz_m=[round(v, 5) for v in w[arm]["base_xyz_m"]], base_yaw_deg=round(w[arm]["base_yaw_deg"], 3),
                      base_tilt_deg=round(w[arm]["base_tilt_deg"], 3),
                      _base=f"ChArUco: one fixed board seen by both wrist cameras, session {a.session}, {cc.now()}")
            if isinstance(A_.get("box_world_m"), str):          # first time: proposed box, same shape as rig.example.json
                x0, y0 = A_["base_xyz_m"][0], A_["base_xyz_m"][1]
                inner = -1 if arm == "left" else 1                # towards the other arm
                ys = sorted([y0 + inner * 0.35, y0 - inner * 0.30])
                A_["box_world_m"] = [[round(x0 + 0.10, 3), round(x0 + 0.50, 3)], [round(ys[0], 3), round(ys[1], 3)], [0.0, 0.40]]
                A_["_box"] = "PROPOSED by solve.py world (rig.example.json box shape around the measured base). Check it."
        cal["cameras"]["external"]["extrinsics"].update(T_world_camera=M(T_w_ext), method="ChArUco via both arms' hand-eye",
                                                        _source=f"solve.py world, session {a.session}, {cc.now()}")
        boards["T_world_board"] = M(w["T_world_board"])
        cc.save_calib(cal, what=f"world frame ({a.session})")

elif a.what == "pivot":
    if not a.arm:
        ap.error("--arm")
    rows = load(f"pivot_{a.arm}")
    Ts = [cc.T_pose(r["pose"]) for r in rows]
    t, q, rms, spread = cm.pivot(Ts)
    axis, tcp, off = cm.tcp_from_offset(t)
    row("touches", len(rows), f">= {LIM['pivot_n']}", len(rows) >= LIM["pivot_n"], "{:d}")
    row("tilt range deg", spread, f">= {LIM['pivot_rot_deg']}", spread >= LIM["pivot_rot_deg"])
    row("pivot rms mm (proposed)", rms, f"<= {LIM['pivot_rms_mm']}", rms <= LIM["pivot_rms_mm"])
    row("tip off the approach axis mm (proposed)", off, f"<= {LIM['tcp_offaxis_mm']} (rig.py: tip on one axis)",
        off <= LIM["tcp_offaxis_mm"])
    print(f"      tip in flange frame {np.round(t * 1000, 1).tolist()} mm -> approach_axis {axis}, tcp_m {tcp:.4f}")
    jf = sdir / f"pivot_{a.arm}_jaw.json"
    jaw = None
    if jf.exists():
        j = json.loads(jf.read_text())
        jaw, ang = cm.jaw_axis(cc.T_pose(j["pose"])[:3, :3], j["jaw_dir_base"], axis)
        print(f"      jaw_axis {jaw} ({ang:.0f} deg from your x/y answer)")
    else:
        fails.append("jaw"); print("FAIL  no jaw answer file (finish the pivot capture with q)")
    key = f"T_{a.arm}base_board"
    touch = None
    if key in boards:
        cid = rows[0]["corner"]
        p_vis = (np.array(boards[key]) @ np.append(cc.board_corners(board)[cid], 1))[:3]
        touch = float(np.linalg.norm(q - p_vis) * 1000)
        row(f"touch vs camera, corner {cid} mm (proposed)", touch, f"<= {LIM['touch_mm']}", touch <= LIM["touch_mm"])
    else:
        print(f"INFO  no {key} in session {a.session}: run handeye first for the touch check")
    if not fails:
        g = cal["arms"][a.arm]["gripper"]
        g.update(tcp_m=round(tcp, 5), approach_axis=axis, jaw_axis=jaw, tip_offset_flange_mm=np.round(t * 1000, 2).tolist(),
                 _tcp_m=f"pivot on board corner, {len(rows)} touches, rms {rms:.2f} mm, session {a.session}, {cc.now()}. "
                        "tcp_m is the closed FINGERTIP end (safe for the table-height checks).")
        cal["gates"][f"pinch_touch_{a.arm}"].update(max_error_mm=None if touch is None else round(touch, 2),
                                           passed=None if touch is None else touch <= LIM["touch_mm"],
                                           evidence=str(sdir / f"pivot_{a.arm}.jsonl"))
        cc.save_calib(cal, what=f"pivot {a.arm} ({a.session})")

print(f"\n{'NOT written: ' + ', '.join(fails) if fails else 'written to ' + str(cc.CALIB)}")
sys.exit(1 if fails else 0)
