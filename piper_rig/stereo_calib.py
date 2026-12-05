#!/usr/bin/env python3
"""Stereo calibration of one side-by-side ORB camera, for depth (depth_stereo.py in claude_piper).

The eye named in the calibration file (stream.eye, the "reference" eye: its K/D and hand-eye are already solved) stays
fixed; this fits the OTHER eye's lens and the pose of the other eye relative to the reference eye, from the full
frames that capture.py saves as <NNN>_<cam>_full.jpg (any mode: intrinsics, handeye).

  python piper_rig/stereo_calib.py --cam left_wrist --session s3        # all *_full.jpg of that camera in the session
  python piper_rig/stereo_calib.py --selftest                           # synthetic check, no files, no cameras

>= 6 views: the other eye's K/D are fitted (calibrateCamera), then stereoCalibrate with both lenses fixed.
1-5 views (e.g. the fixed external camera): the other eye is ASSUMED to have the reference eye's lens (same module,
same lens; recorded as "assumed_same_lens"), only R, T are fitted. Writes cameras.<cam>.stereo:
  K_other, D_other, R, T (X_other = R X_ref + T, metres), baseline_m, rms_px, n_views, ref_is_left, size.
Gates: rms <= 1.0 px, baseline 0.02..0.10 m, depth of the board corners vs PnP p95 <= 3 %;
rectified row error p95 <= 1.0 px (WARN up to 2.5 px). n views of ONE board pose count as one view.
"""
import argparse
import glob
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import calib_core as cc  # noqa: E402

MIN_COMMON = 8


def halves(full, stream):
    h, w = full.shape[:2]
    a, b = full[:, :w // 2], full[:, w // 2:]
    return (a, b) if stream.get("eye", "left") == "left" else (b, a)       # (reference eye, other eye)


def views_from_files(files, stream, board):
    obj, pr, po, size = [], [], [], None
    allc = cc.board_corners(board).astype(np.float32)
    for f in files:
        full = cv2.imread(f)
        if full is None:
            continue
        ref, oth = halves(full, stream)
        size = ref.shape[1::-1]
        dr, do = cc.detect(ref, board), cc.detect(oth, board)
        if not dr or not do:
            continue
        common = np.intersect1d(dr["ids"], do["ids"])
        if len(common) < MIN_COMMON:
            continue
        mr = {int(i): p for i, p in zip(dr["ids"], dr["px"].reshape(-1, 2))}
        mo = {int(i): p for i, p in zip(do["ids"], do["px"].reshape(-1, 2))}
        obj.append(allc[common].reshape(-1, 1, 3))
        pr.append(np.array([mr[int(i)] for i in common], np.float32).reshape(-1, 1, 2))
        po.append(np.array([mo[int(i)] for i in common], np.float32).reshape(-1, 1, 2))
    return obj, pr, po, size


def distinct_views(obj, pr, K, D):
    """Number of really different board poses (a fixed camera looking at a taped board gives the same view every time:
    those count once). Two views differ when the board turned >= 5 deg or moved >= 3 cm in the reference eye."""
    poses = []
    for o, p in zip(obj, pr):
        ok, rv, tv = cv2.solvePnP(o, p, K, D)
        poses.append((cv2.Rodrigues(rv)[0], tv.reshape(3)))
    keep = []
    for Rv, tv in poses:
        if any(np.degrees(np.arccos(np.clip((np.trace(Rk.T @ Rv) - 1) / 2, -1, 1))) < 5 and
               np.linalg.norm(tv - tk) < 0.03 for Rk, tk in keep):
            continue
        keep.append((Rv, tv))
    return len(keep), poses


def solve(obj, pr, po, size, K, D):
    """-> dict (the stereo block) and a list of (status, text) rows."""
    n = len(obj)
    if n == 0:
        return None, [("FAIL", f"no view with >= {MIN_COMMON} board corners seen by both eyes")]
    nd, poses = distinct_views(obj, pr, K, D)
    if nd >= 6:
        rms_o, Ko, Do, _, _ = cv2.calibrateCamera(obj, po, size, None, None)
        how = f"other eye lens fitted from {nd} distinct views (rms {rms_o:.2f} px)"
    else:
        Ko, Do = K.copy(), D.copy()
        how = f"{nd} distinct view(s) of {n}: other eye ASSUMED to have the reference lens (fixed camera / too few poses)"
    rms, _, _, _, _, R, T, _, _ = cv2.stereoCalibrate(obj, pr, po, K, D, Ko, Do, size, flags=cv2.CALIB_FIX_INTRINSIC,
                                                       criteria=(cv2.TERM_CRITERIA_MAX_ITER + cv2.TERM_CRITERIA_EPS, 200, 1e-9))
    T = T.reshape(3)
    base = float(np.linalg.norm(T))
    # rectified row error: the same corner must land on the same row in both rectified eyes
    R1, R2, P1, P2, *_ = cv2.stereoRectify(K, D, Ko, Do, size, R, T.reshape(3, 1), alpha=0)
    dy, dz = [], []
    for (Rv, tv), o, a_, b_ in zip(poses, obj, pr, po):
        ra = cv2.undistortPoints(a_, K, D, R=R1, P=P1).reshape(-1, 2)
        rb = cv2.undistortPoints(b_, Ko, Do, R=R2, P=P2).reshape(-1, 2)
        dy += list(np.abs(ra[:, 1] - rb[:, 1]))
        # depth check: corners triangulated by the stereo pair vs the same corners from the reference eye alone (PnP)
        X = cv2.triangulatePoints(P1, P2, ra.T.astype(np.float64), rb.T.astype(np.float64))
        Xr = R1.T @ (X[:3] / X[3])                                      # rectified -> reference camera frame
        Xp = Rv @ o.reshape(-1, 3).T + tv[:, None]
        dz += list(np.abs(Xr[2] - Xp[2]) / Xp[2])
    dy, dz = np.array(dy), np.array(dz)
    d50, d95 = float(np.median(dy)), float(np.percentile(dy, 95))
    z50, z95 = float(np.median(dz)) * 100, float(np.percentile(dz, 95)) * 100
    rows = [("INFO", how),
            ("PASS" if rms <= 1.0 else "FAIL", f"stereo rms {rms:.3f} px (<= 1.0)"),
            ("PASS" if 0.02 <= base <= 0.10 else "FAIL", f"baseline {base * 1000:.1f} mm (20..100)"),
            ("PASS" if d95 <= 1.0 else "WARN" if d95 <= 2.5 else "FAIL",
             f"rectified row error median {d50:.2f} / p95 {d95:.2f} / max {dy.max():.2f} px (p95 <= 1.0; WARN to 2.5: "
             f"the depth check below decides)"),
            ("PASS" if z95 <= 3.0 else "FAIL", f"depth vs board (PnP, reference eye only): median {z50:.2f} % / p95 {z95:.2f} % "
                                              f"(p95 <= 3 %)"),
            ("INFO", f"reference eye is the {'LEFT' if T[0] < 0 else 'RIGHT'} lens of the pair (T x {T[0] * 1000:+.1f} mm)")]
    blk = {"K_other": Ko.tolist(), "D_other": Do.reshape(-1).tolist(), "R": R.tolist(), "T": T.tolist(),
           "baseline_m": base, "rms_px": float(rms), "row_err_p95_px": d95, "depth_err_p95_pct": z95, "n_views": n,
           "n_distinct": nd, "size": list(size), "ref_is_left": bool(T[0] < 0), "assumed_same_lens": nd < 6}
    return blk, rows


def selftest():
    rng = np.random.default_rng(1)
    board = cc.make_board({"dictionary": "DICT_4X4_50", "squares_x": 5, "squares_y": 7, "square_length_m": 0.14,
                           "marker_length_m": 0.105, "legacy": False})
    allc = cc.board_corners(board).astype(np.float32)
    size = (1920, 1200)
    K = np.array([[650.0, 0, 960], [0, 650, 600], [0, 0, 1]]); D = np.zeros(5)
    Ko = np.array([[655.0, 0, 955], [0, 653, 604], [0, 0, 1]])
    R_true = cv2.Rodrigues(np.array([0.004, -0.006, 0.002]))[0]; T_true = np.array([0.040, 0.0004, -0.0006])
    obj, pr, po = [], [], []
    for _ in range(10):
        rv = rng.normal(0, 0.35, 3); tv = np.array([rng.uniform(-0.3, -0.1), rng.uniform(-0.4, -0.2), rng.uniform(0.9, 1.3)])
        Rb = cv2.Rodrigues(rv)[0]
        Xr = (Rb @ allc.T).T + tv
        Xo = (R_true @ Xr.T).T + T_true
        a_ = cv2.projectPoints(Xr, np.zeros(3), np.zeros(3), K, D)[0] + rng.normal(0, 0.15, (len(allc), 1, 2))
        b_ = cv2.projectPoints(Xo, np.zeros(3), np.zeros(3), Ko, D)[0] + rng.normal(0, 0.15, (len(allc), 1, 2))
        obj.append(allc.reshape(-1, 1, 3)); pr.append(a_.astype(np.float32)); po.append(b_.astype(np.float32))
    blk, rows = solve(obj, pr, po, size, K, D)
    assert all(st != "FAIL" for st, _ in rows), rows
    assert abs(blk["baseline_m"] - np.linalg.norm(T_true)) < 0.0015, blk["baseline_m"]
    assert blk["ref_is_left"] is False and not blk["assumed_same_lens"]
    blk1, rows1 = solve(obj[:1] * 5, pr[:1] * 5, po[:1] * 5, size, K, D)    # one view repeated (fixed camera)
    assert blk1["assumed_same_lens"] and blk1["n_distinct"] == 1 and 0.03 < blk1["baseline_m"] < 0.05, blk1
    print("stereo_calib selftest ok: baseline", round(blk["baseline_m"] * 1000, 2), "mm (true 40.0); 1-view",
          round(blk1["baseline_m"] * 1000, 1), "mm")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", choices=cc.CAMS)
    ap.add_argument("--session")
    ap.add_argument("--files", nargs="*", help="explicit *_full.jpg files instead of --session")
    ap.add_argument("--dry", action="store_true", help="print, do not write the calibration file")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.cam or not (a.session or a.files):
        ap.error("needs --cam and --session (or --files)")
    cal = cc.load_calib()
    c = cal["cameras"][a.cam]
    K, D = cc.KD(cal, a.cam)
    files = a.files or sorted(glob.glob(str(cc.DATA / "sessions" / a.session / "*" / f"*_{a.cam}_full.jpg")))
    board = cc.make_board(cc.load_board_cfg())
    obj, pr, po, size = views_from_files(files, c["stream"], board)
    print(f"{a.cam}: {len(files)} full frames, {len(obj)} usable (>= {MIN_COMMON} corners in both eyes)")
    blk, rows = solve(obj, pr, po, size, K, D)
    for st, t in rows:
        print(f"{st:5} {t}")
    if blk is None or any(st == "FAIL" for st, _ in rows):
        sys.exit("not written: fix the FAIL rows (more views, sharper pictures)")
    blk.update(recorded=cc.now(), files=len(files))
    if a.dry:
        return
    c["stereo"] = blk
    cc.save_calib(cal, what=f"stereo_calib {a.cam}")
    print(f"wrote cameras.{a.cam}.stereo")


if __name__ == "__main__":
    main()
