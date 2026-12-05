"""Solvers (no hardware): camera intrinsics, eye-in-hand hand-eye, world frame from both arms, TCP by pivoting.
All tested on synthetic data with known answers in selftest_calib.py."""
import cv2
import numpy as np

from calib_core import T_from, T_mean, T_spread, inv, rot_deg, board_corners

HE_METHODS = {"TSAI": cv2.CALIB_HAND_EYE_TSAI, "PARK": cv2.CALIB_HAND_EYE_PARK, "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
              "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF, "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS}


def intrinsics(views, board, size):
    """views: list of dict(ids, px). -> dict(K, D, rms_px, per_view_px, n_views)."""
    allc = board_corners(board)
    obj = [allc[v["ids"]].astype(np.float32).reshape(-1, 1, 3) for v in views]
    img = [np.asarray(v["px"], np.float32).reshape(-1, 1, 2) for v in views]
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, tuple(size), None, None)
    per = []
    for o, i, r, t in zip(obj, img, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, D)
        per.append(float(np.sqrt(np.mean(np.sum((p - i).reshape(-1, 2) ** 2, axis=1)))))
    return {"K": K.tolist(), "D": D.reshape(-1).tolist(), "rms_px": float(rms), "per_view_px": per, "n_views": len(views)}


def intrinsics_fixed_view(ids, px, board, size):
    """A camera that never moves and sees one fixed board: one view cannot give distortion, so solve the focal length
    only (fx = fy, principal point at the picture centre, no distortion). Also fits f + k1 to show how much the answer
    depends on the unmodelled distortion. -> dict(K, D, rms_px, n_corners, f_k1, k1, dist_m, dist_k1_m)."""
    obj = [board_corners(board)[np.asarray(ids)].astype(np.float32).reshape(-1, 1, 3)]
    img = [np.asarray(px, np.float32).reshape(-1, 1, 2)]
    W, H = size
    K0 = np.array([[0.4 * W, 0, (W - 1) / 2], [0, 0.4 * W, (H - 1) / 2], [0, 0, 1]])
    base = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO |
            cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
    out = {}
    for tag, fl in (("f", base | cv2.CALIB_FIX_K1), ("f_k1", base)):
        rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, (int(W), int(H)), K0.copy(), np.zeros(5), flags=fl)
        out[tag] = (float(rms), K, D.reshape(-1), float(np.linalg.norm(tv[0])))
    rms, K, D, dist = out["f"]
    return {"K": K.tolist(), "D": [0.0] * 5, "rms_px": rms, "n_corners": len(ids), "dist_m": dist,
            "f_k1": float(out["f_k1"][1][0, 0]), "k1": float(out["f_k1"][2][0]), "dist_k1_m": out["f_k1"][3]}


def hand_eye(T_base_flange, T_cam_board):
    """Eye-in-hand: camera on the flange, board fixed. -> dict with T_flange_cam, T_base_board, quality numbers.
    Every OpenCV method is tried; the one whose board poses agree best (smallest spread) is kept."""
    Rg = [T[:3, :3] for T in T_base_flange]
    tg = [T[:3, 3] for T in T_base_flange]
    Rt = [T[:3, :3] for T in T_cam_board]
    tt = [T[:3, 3] for T in T_cam_board]
    best = None
    table = {}
    for name, m in HE_METHODS.items():
        try:
            R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=m)
        except cv2.error:
            continue
        X = T_from(R, t)
        if not np.all(np.isfinite(X)):
            continue
        boards = [A @ X @ B for A, B in zip(T_base_flange, T_cam_board)]
        sp = T_spread(boards)
        table[name] = {"board_spread_mm": round(sp[0], 2), "board_spread_deg": round(sp[1], 3)}
        if best is None or sp[0] < best[2][0]:
            best = (name, X, sp, boards)
    if best is None:
        raise ValueError("no hand-eye method gave a finite answer")
    name, X, sp, boards = best
    # leave-one-out: how much does the board pose predicted through X move when one capture is dropped?
    loo = []
    n = len(T_base_flange)
    if n >= 5:
        for i in range(n):
            keep = [k for k in range(n) if k != i]
            R, t = cv2.calibrateHandEye([Rg[k] for k in keep], [tg[k] for k in keep], [Rt[k] for k in keep],
                                        [tt[k] for k in keep], method=HE_METHODS[name])
            Xi = T_from(R, t)
            Bi = T_base_flange[i] @ Xi @ T_cam_board[i]
            loo.append(float(np.linalg.norm(Bi[:3, 3] - (T_base_flange[i] @ X @ T_cam_board[i])[:3, 3]) * 1000))
    rots = [rot_deg(Rg[0].T @ R) for R in Rg]
    return {"T_flange_cam": X, "T_base_board": T_mean(boards), "method": name, "methods": table,
            "board_spread_mm": sp[0], "board_spread_deg": sp[1], "loo_max_mm": max(loo) if loo else None,
            "rotation_range_deg": float(max(rots)), "n": n}


def world_frame(T_lbase_board, T_rbase_board, thickness_m, board_center_b, cam_above_b):
    """World frame of claude_piper/rig.py from the SAME fixed board seen through both arms' wrist cameras.
    z = table normal (up), y = horizontal direction right base -> left base, x = y cross z (forward),
    origin = midpoint of the two base origins dropped onto the table plane. -> dict."""
    T_b_lb, T_b_rb = inv(T_lbase_board), inv(T_rbase_board)          # base poses in the board frame
    nz = np.array([0, 0, 1.0])
    # "up" = the side of the board the cameras looked from (cam_above_b: a camera position in the board frame)
    up = nz if np.asarray(cam_above_b, float) @ nz > 0 else -nz
    pl, pr = T_b_lb[:3, 3], T_b_rb[:3, 3]
    d = pl - pr
    y = d - (d @ up) * up
    y /= np.linalg.norm(y)
    x = np.cross(y, up)
    R_b_w = np.stack([x, y, up], 1)                                   # world axes in the board frame
    table_pt = -thickness_m * up                                       # a point on the table plane (board frame)
    mid = (pl + pr) / 2
    origin = mid - ((mid - table_pt) @ up) * up
    T_b_w = T_from(R_b_w, origin)
    T_w_b = inv(T_b_w)
    out = {"T_world_board": T_w_b}
    for name, Tbb in (("left", T_b_lb), ("right", T_b_rb)):
        Tw = T_w_b @ Tbb
        R = Tw[:3, :3]
        out[name] = {"T_world_base": Tw, "base_xyz_m": Tw[:3, 3].tolist(),
                     "base_yaw_deg": float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))),
                     "base_tilt_deg": float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))}
    out["board_center_world"] = (T_w_b @ np.append(board_center_b, 1))[:3].tolist()
    return out


def pivot(poses_T):
    """Pivot calibration: the same physical point touched from several orientations.
    R_i t + p_i = q  ->  [R_i  -I] [t; q] = -p_i. -> (t in the flange frame, q in the base frame, rms mm, spread deg)."""
    A = np.vstack([np.hstack([T[:3, :3], -np.eye(3)]) for T in poses_T])
    b = np.concatenate([-T[:3, 3] for T in poses_T])
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    t, q = sol[:3], sol[3:]
    res = (A @ sol - b).reshape(-1, 3)
    rms = float(np.sqrt(np.mean(np.sum(res ** 2, axis=1)))) * 1000
    spread = max(rot_deg(poses_T[0][:3, :3].T @ T[:3, :3]) for T in poses_T)
    return t, q, rms, float(spread)


def tcp_from_offset(t):
    """Tool offset in the flange frame -> (approach_axis like 'z' / '-z', tcp_m along it, off-axis mm)."""
    k = int(np.argmax(np.abs(t)))
    sign = "-" if t[k] < 0 else ""
    off = float(np.linalg.norm(np.delete(t, k)) * 1000)
    return sign + "xyz"[k], float(abs(t[k])), off


def jaw_axis(R_base_flange, jaw_dir_base, approach_axis):
    """Flange axis (perpendicular to the approach axis) closest to the direction the jaws close along (base frame)."""
    v = R_base_flange.T @ (np.asarray(jaw_dir_base, float) / np.linalg.norm(jaw_dir_base))
    v[["xyz".index(approach_axis[-1])]] = 0
    k = int(np.argmax(np.abs(v)))
    return "xyz"[k], float(np.degrees(np.arccos(min(1.0, abs(v[k]) / max(np.linalg.norm(v), 1e-12)))))
