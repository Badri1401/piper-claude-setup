"""Shared pieces of the Piper rig calibration tools: ChArUco board, detection + PnP, SE(3), cameras (full stereo frame,
one eye cropped), the arm (read-only, or small confirmed jog steps), the calibration file. numpy + OpenCV >= 4.8 only.

Conventions: T_a_b maps a point in frame b into frame a (p_a = T_a_b @ p_b), as in fr3 HAND_EYE_CALIBRATION/hec_common.py.
Board frame = OpenCV ChArUco object frame (z = 0 on the printed surface).
"""
import datetime
import json
import math
import os
import shutil
import socket
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent                                   # dream_sample or claude_piper: both have hw.py + progress.py
BOARD_FILE = Path(os.environ.get("PIPER_RIG_BOARD", str(HERE / "board.json")))
DATA = Path(os.environ.get("PIPER_RIG_DATA", "~/piper_rig_data")).expanduser()
CALIB = Path(os.environ.get("PIPER_RIG_CALIB", str(DATA / "calibration.json"))).expanduser()
ARMS = ("left", "right")
CAMS = ("external", "left_wrist", "right_wrist")
UVC_SIZES = ((3840, 1200), (3840, 1080), (3200, 1200))   # what the ORB units advertise (CAMERAS.md)


# ------------------------------------------------------------------------------------------------------- SE(3)
def rpy_to_R(r, p, y):
    """R = Rz(y) Ry(p) Rx(r): pyAgxArm flange pose convention (claude_piper/rig.py:49)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    p = np.arcsin(np.clip(-R[2, 0], -1.0, 1.0))
    if abs(np.cos(p)) < 1e-6:
        return np.array([0.0, p, np.arctan2(-R[0, 1], R[1, 1])])
    return np.array([np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])])


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.asarray(R, float), np.asarray(t, float).reshape(3)
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return T_from(R.T, -R.T @ t)


def T_pose(pose):
    """pyAgxArm [x, y, z, roll, pitch, yaw] -> T_base_flange."""
    return T_from(rpy_to_R(*pose[3:6]), pose[:3])


def pose_of(T):
    return np.concatenate([T[:3, 3], R_to_rpy(T[:3, :3])])


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))))


def axis_angle_R(axis, deg):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    a = math.radians(deg)
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def T_mean(Ts):
    """Chordal mean rotation (SVD projection) + mean translation."""
    M = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return T_from(R, np.mean([T[:3, 3] for T in Ts], axis=0))


def T_spread(Ts, ref=None):
    """(max translation deviation mm, max rotation deviation deg) of poses from their mean (or ref)."""
    ref = T_mean(Ts) if ref is None else ref
    dt = [np.linalg.norm(T[:3, 3] - ref[:3, 3]) * 1000 for T in Ts]
    dr = [rot_deg(ref[:3, :3].T @ T[:3, :3]) for T in Ts]
    return float(max(dt)), float(max(dr))


# ------------------------------------------------------------------------------------------------------- board
def load_board_cfg(require_measured=True):
    cfg = json.loads(BOARD_FILE.read_text())
    if require_measured and not cfg.get("measured"):
        sys.exit(f"board.json: the printed board is not measured yet. Measure all {cfg['squares_x']} squares along the short "
                 "side and the thickness, then run\n"
                 "  python piper_rig/board_check.py --set-measured --squares-mm <mm> --thickness-mm <mm>")
    return cfg


def make_board(cfg):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["dictionary"]))
    b = cv2.aruco.CharucoBoard((int(cfg["squares_x"]), int(cfg["squares_y"])), float(cfg["square_length_m"]),
                               float(cfg["marker_length_m"]), d)
    b.setLegacyPattern(bool(cfg.get("legacy_pattern", False)))
    return b


def board_corners(board):
    return np.asarray(board.getChessboardCorners(), float).reshape(-1, 3)


def detector_params():
    """Marker decoding tuned for these cameras (2026-12-04, piper_rig/CAMERAS.md "Decoder settings"): their image is soft
    (edges 2.3-2.7 px wide) so cell borders are mush. Read only the middle of each cell (ignore 40 % margin), sample 10
    px per cell, and accept up to the dictionary's full error correction. On 59 real frames of the 9x12 board this took
    the ChArUco corners found at 26-38 px markers from 5-8 % to 71-77 % (38-56 px: 40-45 % -> 97-98 %), and 0 of 2543
    corners were more than 1/4 square off the midpoint of their grid neighbours."""
    p = cv2.aruco.DetectorParameters()
    p.perspectiveRemoveIgnoredMarginPerCell = 0.4
    p.perspectiveRemovePixelPerCell = 10
    p.errorCorrectionRate = 1.0
    return p


def detect(gray, board, min_corners=6):
    """-> dict(ids[N], px[N,2]) sorted by id, or None. No camera model needed (local homographies)."""
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    det = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), detector_params())
    cc, ci, _, _ = det.detectBoard(gray)
    if ci is None or len(ci) < min_corners:
        return None
    ids = ci.reshape(-1).astype(int)
    px = cc.reshape(-1, 2).astype(float)
    o = np.argsort(ids)
    return {"ids": ids[o], "px": px[o]}


def solve_pnp(obj, px, K, D):
    """Board pose in the camera: IPPE (planar) + LM refine. -> (T_cam_board, rms px)."""
    obj = np.ascontiguousarray(obj, float).reshape(-1, 1, 3)
    img = np.ascontiguousarray(px, float).reshape(-1, 1, 2)
    ok, rv, tv = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        ok, rv, tv = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise ValueError("PnP failed")
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, D, rv, tv)
    proj, _ = cv2.projectPoints(obj, rv, tv, K, D)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - px.reshape(-1, 2)) ** 2, axis=1))))
    return T_from(cv2.Rodrigues(rv)[0], tv), rms


def board_pose(det, board, K, D):
    return solve_pnp(board_corners(board)[det["ids"]], det["px"], K, D)


def draw(img, det, text, color=(0, 255, 0)):
    out = img.copy()
    if det is not None:
        for i, (u, v) in zip(det["ids"], det["px"]):
            cv2.circle(out, (int(u), int(v)), 4, (0, 0, 255), -1)
            cv2.putText(out, str(i), (int(u) + 4, int(v) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 0), 1)
    y = 30
    for line in text.split("\n"):
        cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        y += 30
    return out


# ------------------------------------------------------------------------------------------------------- cameras
class Cam:
    """One UVC device at its full (stereo) resolution; a grabber thread keeps the newest frame. read() returns the eye
    named in the calibration file's stream block (side_by_side: left or right half)."""

    def __init__(self, device, stream):
        self.device, self.stream = device, stream
        src = int(device) if str(device).isdigit() else device
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        rw, rh = stream.get("request") or (stream["width"], stream["height"])   # SC233HGS: ask 1080 to get 1200
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, rw)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, rh)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {device}")
        self.latest, self._stop = None, threading.Event()
        threading.Thread(target=self._grab, daemon=True).start()
        t0 = time.time()
        while self.latest is None:
            if time.time() - t0 > 5:
                raise RuntimeError(f"no frames from {device} within 5 s (another program using it?)")
            time.sleep(0.02)
        h, w = self.latest[1].shape[:2]
        if (w, h) != (stream["width"], stream["height"]):
            raise RuntimeError(f"{device} gives {w}x{h}, the calibration file says {stream['width']}x{stream['height']}:"
                               f" run cam_probe.py again")

    def _grab(self):
        while not self._stop.is_set():
            ok, f = self.cap.read()
            if ok:
                self.latest = (time.time(), f)

    def read(self, max_age_s=0.5, full=False):
        """The calibrated eye; full=True: the whole side-by-side frame (both eyes, for the stereo calibration)."""
        ts, f = self.latest
        if time.time() - ts > max_age_s:
            raise RuntimeError(f"camera {self.device} stale for {time.time() - ts:.1f} s")
        return f if full else crop_eye(f, self.stream)

    def close(self):
        self._stop.set()
        time.sleep(0.1)
        self.cap.release()


def crop_eye(img, stream):
    if stream.get("layout") != "side_by_side":
        return img
    half = img.shape[1] // 2
    return img[:, :half] if stream.get("eye", "left") == "left" else img[:, half:]


def KD(cal, cam):
    i = cal["cameras"][cam]["intrinsics"]
    if i.get("K") is None:
        sys.exit(f"{cam}: no intrinsics in {CALIB}: run intrinsics.py --cam {cam} first")
    return np.asarray(i["K"], float).reshape(3, 3), np.asarray(i["D"], float).reshape(-1)


# ------------------------------------------------------------------------------------------------------- arm
def open_arm(can):
    sys.path.insert(0, str(REPO))
    import hw                                                # the repo's tested pyAgxArm wrapper (hw.PiperX)
    return hw.PiperX(can)


def still_pose(arm, wait_s=0.3, tol_mm=0.5, tol_deg=0.2):
    """Two flange reads wait_s apart; -> pose or None if the arm moved in between."""
    a = arm.pose()
    time.sleep(wait_s)
    b = arm.pose()
    dt = np.linalg.norm(a[:3] - b[:3]) * 1000
    dr = rot_deg(T_pose(a)[:3, :3].T @ T_pose(b)[:3, :3])
    return b if dt <= tol_mm and dr <= tol_deg else None


def arm_status(arm):
    """pyAgxArm get_arm_status (as claude_piper hw.PiperX.status): 0 normal, 1 e-stop, 2 no solution, 3 singularity,
    4 joint limit, 7 collision ...; None = no feedback."""
    m = arm.r.get_arm_status()
    if m is None:
        return None
    v = m.msg.arm_status
    return int(getattr(v, "value", v))


class Jog:
    """Keyboard jog of ONE arm in small steps (move_p at low speed). Only when the tool is started with --move:
    otherwise read-only. Never calls disable(). Every target stays inside a box around the start pose."""
    STEPS = {"1": (0.010, 5.0), "2": (0.003, 2.0), "3": (0.001, 1.0)}
    KEYS = {"w": (0, +1), "s": (0, -1), "a": (1, +1), "d": (1, -1), "r": (2, +1), "f": (2, -1)}
    ROT = {"i": (0, +1), "k": (0, -1), "j": (1, +1), "l": (1, -1), "u": (2, +1), "o": (2, -1)}
    HELP = "w/s x+-  a/d y+-  r/f z+- (base frame) | i/k j/l u/o turn about flange x/y/z | 1/2/3 step 10mm5deg/3mm2deg/1mm1deg"

    def __init__(self, arm, speed_percent, box_m, z_floor_drop_m):
        self.arm, self.box, self.zdrop = arm, box_m, z_floor_drop_m
        arm.enable(speed_percent)
        self.start = arm.pose()
        self.step_m, self.step_deg = self.STEPS["1"]
        self.msg = f"jog ready, speed {speed_percent}%, box +-{box_m * 100:.0f} cm around the start pose"

    def key(self, ch):
        if ch in self.STEPS:
            self.step_m, self.step_deg = self.STEPS[ch]
            self.msg = f"step {self.step_m * 1000:.0f} mm / {self.step_deg:.0f} deg"
            return True
        if ch not in self.KEYS and ch not in self.ROT:
            return False
        T = T_pose(self.arm.pose())
        if ch in self.KEYS:
            ax, sg = self.KEYS[ch]
            T[ax, 3] += sg * self.step_m
        else:
            ax, sg = self.ROT[ch]
            e = np.zeros(3); e[ax] = 1
            T[:3, :3] = T[:3, :3] @ axis_angle_R(e, sg * self.step_deg)
        d = T[:3, 3] - self.start[:3]
        if np.any(np.abs(d) > self.box) or d[2] < -self.zdrop:
            self.msg = f"REFUSED: outside the jog box (offset {np.round(d * 100, 1).tolist()} cm)"
            return True
        target = pose_of(T)
        self.arm.move(target, None)                          # hw.PiperX.move: move_p, gripper untouched
        t0 = time.time()
        while time.time() - t0 < 4.0:
            p = self.arm.pose()
            if np.linalg.norm(p[:3] - target[:3]) < 0.0015 and rot_deg(T_pose(p)[:3, :3].T @ T[:3, :3]) < 0.5:
                break
            time.sleep(0.05)
        st = arm_status(self.arm)
        self.msg = f"moved {ch}; arm_status {st}" + ("  <-- NOT 0: check the arm" if st not in (0, None) else "")
        return True


# ------------------------------------------------------------------------------------------------------- calibration file
def load_calib(path=CALIB):
    path = Path(path)
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(HERE / "calibration.example.json", path)
        print(f"created {path} from calibration.example.json")
    return json.loads(path.read_text())


def save_calib(cal, path=CALIB, what=""):
    path = Path(path)
    if path.exists():
        bak = path.parent / "backups"
        bak.mkdir(exist_ok=True)
        shutil.copy(path, bak / f"calibration_{time.strftime('%Y%m%d_%H%M%S')}.json")
    cal["rig"]["host"] = socket.gethostname()
    cal["rig"]["recorded"] = now()
    cal.setdefault("history", []).append(f"{now()} {what}")
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(cal, indent=1) + "\n")
    os.replace(tmp, path)
    print(f"updated {path}: {what}")


def now():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def session_dir(name):
    d = DATA / "sessions" / name
    d.mkdir(parents=True, exist_ok=True)
    return d


BOARD_KEYS = ("squares_x", "squares_y", "square_length_m", "marker_length_m", "dictionary", "legacy_pattern")


def session_board(sdir, cfg=None):
    """A session keeps the board it was captured with (sdir/board.json). With cfg (capture): write it the first time,
    refuse a different board later. Without cfg (solve): return the session's board, or None for old sessions."""
    f = Path(sdir) / "board.json"
    old = json.loads(f.read_text()) if f.exists() else None
    if cfg is None:
        return old
    if old is None:
        f.write_text(json.dumps(cfg, indent=1) + "\n")
        return cfg
    diff = [k for k in BOARD_KEYS if old.get(k) != cfg.get(k)]
    if diff:
        sys.exit(f"session {Path(sdir).name} was captured with another board ({', '.join(f'{k} {old.get(k)} -> {cfg.get(k)}' for k in diff)}):"
                 f" use a new --session for this board")
    return old


def progress(total, label):
    sys.path.insert(0, str(REPO))
    from progress import Progress
    return Progress(total, label)


def need_display():
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        sys.exit("no display: run this on the Jetson's own screen (or ssh -X). The live view shows the corners found.")
