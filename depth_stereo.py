"""Depth from the ORB side-by-side stereo cameras: pixel in the calibrated eye -> 3-D point (camera, then world).

The calibrated ("reference") eye is the image Claude sees and the one with K/D and hand-eye; the other eye comes from
piper_rig/stereo_calib.py (cameras.<cam>.stereo). Both eyes are rectified (cv2.stereoRectify), disparity is computed on
the GPU with NVIDIA VPI (CUDA backend, Q10.5) or, without VPI, with OpenCV StereoSGBM, at `scale` of the eye size.
If the reference eye is the RIGHT lens (true on our ORB units: stereo_calib prints it), both rectified images are
mirrored so the reference eye plays the left image, and the disparity is mirrored back: the map is always in the
reference eye's rectified frame.

point(u, v) follows FR3 kosha_real/real/depth.py robust_depth: a 5x5 patch, at least half of it valid, refused when
its 10th-90th percentile depth spread exceeds 1.5 cm (an edge) — reasons are worded for the model.
"""
import importlib.util
import os

import cv2
import numpy as np

VPI_SO = "/usr/lib/python3/dist-packages/vpi.cpython-310-aarch64-linux-gnu.so"
HALF, MIN_VALID, MAX_SPREAD = 2, 0.5, 0.015        # FR3 real/depth.py
MIN_M, MAX_M = 0.05, 3.0


def load_vpi():
    """VPI is a system package (JetPack), not in the venv: load just that module from its file."""
    if not os.path.exists(VPI_SO):
        return None
    try:
        spec = importlib.util.spec_from_file_location("vpi", VPI_SO)
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        return m
    except Exception:  # noqa: BLE001
        return None


def halves(full, stream):
    w = full.shape[1]
    a, b = full[:, :w // 2], full[:, w // 2:]
    return (a, b) if stream.get("eye", "left") == "left" else (b, a)


class StereoDepth:
    def __init__(self, cam_cfg, scale=0.5, max_disp=128, engine="auto"):
        st = cam_cfg.get("stereo")
        if not st:
            raise RuntimeError("no stereo calibration for this camera: run piper_rig/stereo_calib.py")
        i = cam_cfg["intrinsics"]
        self.stream = cam_cfg["stream"]
        self.K, self.D = np.asarray(i["K"], float).reshape(3, 3), np.asarray(i["D"], float).reshape(-1)
        Ko, Do = np.asarray(st["K_other"], float), np.asarray(st["D_other"], float)
        R, T = np.asarray(st["R"], float), np.asarray(st["T"], float).reshape(3, 1)
        self.size = tuple(st["size"])
        self.R1, R2, P1, P2, *_ = cv2.stereoRectify(self.K, self.D, Ko, Do, self.size, R, T, alpha=0)
        self.scale, self.max_disp = scale, int(max_disp)
        S = np.diag([scale, scale, 1.0])
        self.P1s = S @ P1[:, :3]
        sz = (round(self.size[0] * scale), round(self.size[1] * scale))
        self.map_ref = cv2.initUndistortRectifyMap(self.K, self.D, self.R1, self.P1s, sz, cv2.CV_32FC1)
        self.map_oth = cv2.initUndistortRectifyMap(Ko, Do, R2, S @ P2[:, :3], sz, cv2.CV_32FC1)
        self.f, self.cx, self.cy = self.P1s[0, 0], self.P1s[0, 2], self.P1s[1, 2]
        self.B = float(np.linalg.norm(T))
        self.mirror = not st.get("ref_is_left", T[0, 0] < 0)
        self.vpi = load_vpi() if engine in ("auto", "vpi") else None
        if engine == "vpi" and self.vpi is None:
            raise RuntimeError("VPI not available")
        self.engine = "vpi-cuda" if self.vpi else "opencv-sgbm"
        self.disp = None

    def _disparity(self, L, R):
        if self.vpi is not None:
            vpi = self.vpi
            with vpi.Backend.CUDA:
                l = vpi.asimage(L).convert(vpi.Format.Y16_ER, scale=1)
                r = vpi.asimage(R).convert(vpi.Format.Y16_ER, scale=1)
                d = vpi.stereodisp(l, r, window=5, maxdisp=self.max_disp)
                return d.cpu().astype(np.float32) / 32.0
        sg = cv2.StereoSGBM_create(0, (self.max_disp + 15) // 16 * 16, 5, 8 * 25, 32 * 25, uniquenessRatio=5,
                                   mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        return sg.compute(L, R).astype(np.float32) / 16.0

    def compute(self, full_bgr):
        """Side-by-side frame -> disparity map (px at `scale`) in the reference eye's rectified frame."""
        ref, oth = halves(full_bgr, self.stream)
        g = [cv2.cvtColor(x, cv2.COLOR_BGR2GRAY) if x.ndim == 3 else x for x in (ref, oth)]
        rr = cv2.remap(g[0], *self.map_ref, cv2.INTER_LINEAR)
        ro = cv2.remap(g[1], *self.map_oth, cv2.INTER_LINEAR)
        if self.mirror:
            d = self._disparity(np.ascontiguousarray(rr[:, ::-1]), np.ascontiguousarray(ro[:, ::-1]))[:, ::-1]
        else:
            d = self._disparity(rr, ro)
        d = np.where(d > 0.5, d, np.nan)
        self.disp = np.ascontiguousarray(d)
        return self.disp

    def depth_map(self):
        """Depth (m) along the rectified reference axis, NaN where unknown, at `scale` (for overlays)."""
        return self.f * self.B / self.disp

    def point(self, u, v):
        """Pixel (u, v) of the reference eye's ORIGINAL image -> ((x, y, z) in the reference camera frame, None) or
        (None, reason). Call compute() first."""
        if self.disp is None:
            return None, "no depth computed yet"
        if not (0 <= u < self.size[0] and 0 <= v < self.size[1]):
            return None, f"pixel outside the {self.size[0]}x{self.size[1]} image"
        ur, vr = cv2.undistortPoints(np.array([[[u, v]]], np.float64), self.K, self.D, R=self.R1, P=self.P1s).reshape(2)
        H, W = self.disp.shape
        iu, iv = int(round(ur)), int(round(vr))
        if not (0 <= iu < W and 0 <= iv < H):
            return None, "that pixel is outside the part of the image both eyes see; pick one nearer the centre"
        patch = self.disp[max(0, iv - HALF):iv + HALF + 1, max(0, iu - HALF):iu + HALF + 1].ravel()
        z = self.f * self.B / patch[np.isfinite(patch)]
        z = z[(z >= MIN_M) & (z <= MAX_M)]
        if z.size < MIN_VALID * patch.size:
            return None, "no reliable depth at that pixel (plain, shiny, clear or too close); pick another pixel or look closer"
        lo, hi = np.percentile(z, [10, 90])
        if hi - lo > MAX_SPREAD:
            return None, (f"that pixel sits on an edge (depth varies {100 * (hi - lo):.1f} cm around it); "
                          "pick a pixel inside the surface")
        Z = float(np.median(z))
        Xr = np.array([(ur - self.cx) * Z / self.f, (vr - self.cy) * Z / self.f, Z])
        return self.R1.T @ Xr, None


def to_world(p_cam, T_world_cam):
    T = np.asarray(T_world_cam, float)
    return T[:3, :3] @ np.asarray(p_cam, float) + T[:3, 3]


def _rpy_to_R(r, p, y):
    """R = Rz(y) Ry(p) Rx(r): pyAgxArm convention (same formula as rig.py and piper_rig/rig_calib.py)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _T(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


CALIB = os.path.expanduser(os.environ.get("PIPER_RIG_CALIB", "~/piper_rig_data/calibration.json"))


class WristDepth:
    """Runtime depth for Claude's `deproject` (FR3 kosha_real cmd_deproject): when the pictures are taken, take() keeps
    each wrist camera's full side-by-side frame and its arm's flange pose (a snapshot); deproject(arm, u, v) turns a
    pixel of the picture Claude saw (any size: scaled to the 1920x1200 eye) into a world point:
    T_world_base (calibration: base_xyz_m, base_yaw_deg; tilt ignored like rig.py) @ T_base_flange (snapshot pose)
    @ T_flange_camera (hand-eye) @ stereo point. The disparity is computed once per snapshot, on the first deproject."""

    def __init__(self, cal, rig=None, scale=0.5, engine="auto"):
        self.cal, self.sd, self.T_fc, self.snap = cal, {}, {}, {}
        for arm in ("left", "right"):
            c = cal.get("cameras", {}).get(f"{arm}_wrist") or {}
            T = (c.get("extrinsics") or {}).get("T_flange_camera")
            if c.get("stereo") and T is not None:
                self.sd[arm] = StereoDepth(c, scale=scale, engine=engine)
                self.T_fc[arm] = np.asarray(T, float)
        if not self.sd:
            raise RuntimeError("no wrist camera has both a stereo block and a hand-eye in the calibration file")
        if rig is not None:       # grasp/goto use rig.json's bases: a stale rig.json would put depth points elsewhere
            for arm in self.sd:
                a = cal["arms"][arm]
                dp = np.linalg.norm(np.asarray(a["base_xyz_m"], float) - rig.arms[arm]["p"])
                dy = abs(np.degrees(np.arctan2(rig.arms[arm]["R"][1, 0], rig.arms[arm]["R"][0, 0])) - a["base_yaw_deg"])
                if dp > 1e-3 or dy > 0.01:
                    raise RuntimeError(f"rig.json {arm} base differs from the calibration file ({dp * 1000:.1f} mm, "
                                       f"{dy:.2f} deg): regenerate rig.json (piper_rig/rig_calib.py claude -o rig.json)")
        self.engine = next(iter(self.sd.values())).engine

    @classmethod
    def from_file(cls, path=CALIB, rig=None, **kw):
        import json
        with open(path) as f:
            return cls(json.load(f), rig=rig, **kw)

    def T_world_camera(self, arm, flange_pose):
        a = self.cal["arms"][arm]
        Twb = _T(_rpy_to_R(0.0, 0.0, np.radians(a["base_yaw_deg"])), np.asarray(a["base_xyz_m"], float))
        Tbf = _T(_rpy_to_R(*flange_pose[3:6]), np.asarray(flange_pose[:3], float))
        return Twb @ Tbf @ self.T_fc[arm]

    def take(self, arm, full_bgr, flange_pose, shown_wh):
        """Snapshot at picture time: full side-by-side BGR frame (or None), flange pose, size of the picture sent."""
        if arm in self.sd:
            self.snap[arm] = {"full": full_bgr, "pose": np.asarray(flange_pose, float), "shown": tuple(shown_wh),
                              "disp": None}

    def deproject(self, arm, u, v):
        if arm not in self.sd:
            return {"status": "no_depth", "error": f"the {arm} wrist camera has no depth calibration"}
        s = self.snap.get(arm)
        if s is None:
            return {"status": "no_depth", "error": f"no {arm} wrist picture taken yet"}
        W, H = s["shown"]
        if not (0 <= u < W and 0 <= v < H):
            return {"status": "error", "error": f"pixel ({u}, {v}) outside the {W}x{H} {arm} wrist picture"}
        sd = self.sd[arm]
        full = s["full"]
        if full is None or full.shape[1] != 2 * sd.size[0] or full.shape[0] != sd.size[1]:
            return {"status": "no_depth", "error": "the camera did not deliver its full two-eye frame"}
        if s["disp"] is None:
            s["disp"] = sd.compute(full)
        sd.disp = s["disp"]
        ex, ey = (u + 0.5) * sd.size[0] / W - 0.5, (v + 0.5) * sd.size[1] / H - 0.5
        p, why = sd.point(ex, ey)
        if p is None:
            return {"status": "no_depth", "error": why}
        pw = to_world(p, self.T_world_camera(arm, s["pose"]))
        return {"status": "ok", "x": round(float(pw[0]), 3), "y": round(float(pw[1]), 3), "z": round(float(pw[2]), 3),
                "camera_distance_m": round(float(np.linalg.norm(p)), 3)}


def synthetic_scene(W=960, H=600):
    """A textured plane (d 32 px) with a nearer box in the left third (d 44 px) seen by a 40 mm pair whose reference
    eye is the RIGHT lens (as on our units). -> (camera cfg with a stereo block, full gray frame, Z plane, Z box, K)."""
    rng = np.random.default_rng(0)
    K = np.array([[500.0, 0, W / 2], [0, 500, H / 2], [0, 0, 1]])
    B = 0.04
    cfg = {"stream": {"eye": "left", "width": 2 * W, "height": H, "layout": "side_by_side"},
           "intrinsics": {"K": K.tolist(), "D": [0] * 5},
           "stereo": {"K_other": K.tolist(), "D_other": [0] * 5, "R": np.eye(3).tolist(), "T": [B, 0, 0],
                      "size": [W, H], "ref_is_left": False}}
    tex = cv2.GaussianBlur((rng.random((H, W + 200)) * 255).astype(np.uint8), (3, 3), 0)
    d1, d2 = 32, 44                                        # whole-pixel shifts: background plane, nearer box (left third)
    Z1, Z2 = K[0, 0] * B / d1, K[0, 0] * B / d2
    ref = tex[:, 100:100 + W].copy()
    oth = np.zeros_like(ref)
    xs = np.arange(W)
    dd = np.where(xs < W // 3 + d2, d2, d1)               # reference = right lens: ref x shows up at x + d in the other eye
    for y in range(H):
        oth[y] = tex[y, np.clip(xs - dd + 100, 0, W + 199)]
    return cfg, np.hstack([ref, oth]), Z1, Z2, K


def demo():
    """Synthetic scene (synthetic_scene); point() must give the plane and box depth within 1 %, an edge must be
    refused, never blended."""
    cfg, full, Z1, Z2, K = synthetic_scene()
    W = cfg["stereo"]["size"][0]
    used = []
    for engine in ("auto", "opencv"):
        sd = StereoDepth(cfg, scale=1.0, max_disp=128, engine=engine)
        sd.compute(cv2.cvtColor(full, cv2.COLOR_GRAY2BGR))
        p, why = sd.point(700, 300)
        assert p is not None, (engine, why)
        assert abs(p[2] - Z1) / Z1 < 0.01, (engine, p)
        nb, _ = sd.point(W // 3 - 40, 300)                  # well inside the nearer box
        assert nb is not None and abs(nb[2] - Z2) / Z2 < 0.01, (engine, nb)
        scan = [sd.point(u, 300) for u in range(W // 3 - 12, W // 3 + 13)]
        assert any(q is None for q, _ in scan), engine                    # the step is refused (edge / no depth)
        bad = [q[2] for q, _ in scan if q is not None and min(abs(q[2] - Z1) / Z1, abs(q[2] - Z2) / Z2) > 0.02]
        assert not bad, (engine, bad)                                     # and never a blended, wrong depth
        used.append(sd.engine)
    print(f"depth_stereo ok: plane {p[2]:.3f} m (true {Z1:.3f}), box {nb[2]:.3f} m (true {Z2:.3f}), edge refused "
          f"({' and '.join(used)})")


if __name__ == "__main__":
    demo()
