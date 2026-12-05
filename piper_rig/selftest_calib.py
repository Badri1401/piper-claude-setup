#!/usr/bin/env python3
"""Offline tests of the calibration chain, no hardware. Synthetic images of the real board (9x12, DICT_5X5_100,
30/22 mm) rendered with known camera poses go through detection -> PnP -> solvers; answers are compared with the truth.
Also: detection on the real board photo, and planted failures.   python piper_rig/selftest_calib.py
Runs on the 9x12 preset by default; SELFTEST_BOARD=charuco_5x7_110mm (or charuco_6x8_90mm) runs the chain on that board.
"""
import copy
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

import calib_core as cc
import calib_math as cm

rng = np.random.default_rng(1)
# The synthetic chain runs on a board PRESET (piper_rig/boards/<name>.json), not on the active board.json, so the test
# does not change when the rig switches boards. SELFTEST_BOARD=charuco_5x7_110mm runs it on another preset.
PRESET = os.environ.get("SELFTEST_BOARD", "charuco_9x12_30mm")
_p = json.loads((cc.HERE / "boards" / f"{PRESET}.json").read_text())
BCFG = dict(_p, square_length_m=_p["nominal_square_mm"] / 1000, marker_length_m=_p["nominal_marker_mm"] / 1000)
BOARD = cc.make_board(BCFG)
SQ = BCFG["square_length_m"]
NMAX = (BCFG["squares_x"] - 1) * (BCFG["squares_y"] - 1)
SCALE = math.hypot(BCFG["squares_x"], BCFG["squares_y"]) * SQ / math.hypot(0.27, 0.36)   # scene scale vs the 9x12 board
MINC = min(12, NMAX // 2)                                    # corners needed per hand-eye view
PX = 80 if SCALE < 1.5 else 40                               # board render: pixels per square
BIMG = BOARD.generateImage((BCFG["squares_x"] * PX, BCFG["squares_y"] * PX), marginSize=0)
W, H = 1920, 1200
K_TRUE = np.array([[1000.0, 0, 955.0], [0, 1000.0, 610.0], [0, 0, 1]])
CENTER = cc.board_corners(BOARD).mean(axis=0)
ok_n, results = 0, []


def render(T_cam_board, K=K_TRUE):
    # pixel u of the board image covers [u, u+1) * SQ/PX: its centre is board x = (u + 0.5) * SQ/PX
    S = np.array([[SQ / PX, 0, 0.5 * SQ / PX], [0, SQ / PX, 0.5 * SQ / PX], [0, 0, 1.0]])
    Hm = K @ np.column_stack([T_cam_board[:3, 0], T_cam_board[:3, 1], T_cam_board[:3, 3]]) @ S
    img = cv2.warpPerspective(BIMG, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=255)
    img = cv2.GaussianBlur(img, (3, 3), 0.7)
    return np.clip(img.astype(float) + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)


def look_at(eye, target, roll_deg=0.0):
    """T_board_cam (in the board frame): camera at eye, optical axis to target. Board z points away from the camera
    side used here (cameras at negative board z), matching what a camera in front of the printed face sees."""
    z = target - eye; z /= np.linalg.norm(z)
    up = np.array([0, -1.0, 0]) if abs(z[1]) < 0.9 else np.array([1.0, 0, 0])
    x = np.cross(up, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z], 1) @ cc.axis_angle_R([0, 0, 1], roll_deg)
    return cc.T_from(R, eye)


def random_view(dist=(0.35, 0.6), tilt=(5, 30)):
    th, ph = math.radians(rng.uniform(*tilt)), rng.uniform(0, 2 * math.pi)
    d = rng.uniform(*dist) * SCALE
    eye = CENTER + d * np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), -math.cos(th)])
    return cc.inv(look_at(eye, CENTER + rng.normal(0, 0.02, 3) * [1, 1, 0], rng.uniform(-40, 40)))   # T_cam_board


def check(name, cond, detail=""):
    global ok_n
    results.append((name, cond))
    ok_n += bool(cond)
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


bar = cc.progress(10, "selftest")
# 1. real photo: the board parameters read off the label must detect
print(f"board preset {PRESET}: {BCFG['squares_x']}x{BCFG['squares_y']}, {SQ * 1000:.0f} mm, {NMAX} corners, scene x{SCALE:.2f}")
if PRESET == "charuco_9x12_30mm":                            # the photo is of that board
    img = cv2.imread(str(cc.HERE / "board_photo.jpg"))
    det = cc.detect(img, BOARD)
    n = 0 if det is None else len(det["ids"])
    check("real photo: ChArUco corners detected with 9x12 / DICT_5X5_100 / legacy=False", n >= 40, f"{n}/88")
    b2 = copy.deepcopy(BCFG); b2["legacy_pattern"] = True
    d2 = cc.detect(img, cc.make_board(b2))
    check("planted: legacy=True board finds fewer corners on the photo", (0 if d2 is None else len(d2["ids"])) < n,
          f"{0 if d2 is None else len(d2['ids'])} vs {n}")
else:
    print("SKIP  real photo checks (the photo shows the 9x12 board)")
bar.step(note="photo")

# 2. PnP on a rendered view
T = random_view()
det = cc.detect(render(T), BOARD)
Te, rms = cc.board_pose(det, BOARD, K_TRUE, np.zeros(5))
dt, dr = np.linalg.norm(Te[:3, 3] - T[:3, 3]) * 1000, cc.rot_deg(Te[:3, :3].T @ T[:3, :3])
check("rendered view: PnP board pose", dt < 1.0 and dr < 0.2, f"{dt:.2f} mm {dr:.3f} deg, {len(det['ids'])} corners, rms {rms:.2f} px")
bar.step(note="pnp")

# 3. intrinsics from 15 rendered views
views = []
while len(views) < 15:
    det = cc.detect(render(random_view(tilt=(10, 40))), BOARD)
    if det is not None and len(det["ids"]) >= min(20, int(0.6 * NMAX)):
        views.append(det)
r = cm.intrinsics(views, BOARD, (W, H))
K = np.array(r["K"])
check("intrinsics: fx, fy within 0.5 %, cx, cy within 3 px", abs(K[0, 0] / 1000 - 1) < 0.005 and abs(K[1, 1] / 1000 - 1) < 0.005
      and abs(K[0, 2] - 955) < 3 and abs(K[1, 2] - 610) < 3, f"fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f} rms {r['rms_px']:.2f}")
bar.step(note="intrinsics")

# 4. hand-eye through rendered images; board fixed in the base frame; 2 arms see the same board
truth = {}
T_world_board = cc.T_from(cc.axis_angle_R([0, 0, 1], 180) @ cc.axis_angle_R([1, 0, 0], 180), [0.40, 0.12, 0.004])  # face up
bases = {"left": cc.T_from(cc.axis_angle_R([0, 0, 1], 8), [0.01, 0.31, -0.012]),
         "right": cc.T_from(cc.axis_angle_R([0, 0, 1], -5), [-0.02, -0.29, -0.010])}
X_true = {"left": cc.T_from(cc.axis_angle_R([1, 0.2, 0], 25), [0.0, 0.065, 0.035]),
          "right": cc.T_from(cc.axis_angle_R([1, -0.1, 0.3], 20), [0.0, -0.06, 0.04])}
he, raw = {}, {}
for arm in ("left", "right"):
    T_base_board = cc.inv(bases[arm]) @ T_world_board
    A, B, raw[arm] = [], [], []
    while len(A) < 14:
        Tcb = random_view(tilt=(5, 35))                        # T_cam_board
        T_base_cam = T_base_board @ cc.inv(Tcb)
        A_i = T_base_cam @ cc.inv(X_true[arm])                 # flange pose that puts the camera there
        A_i[:3, :3] = cc.rpy_to_R(*cc.R_to_rpy(A_i[:3, :3]))   # through the pyAgxArm rpy round trip
        det = cc.detect(render(Tcb), BOARD)
        if det is None or len(det["ids"]) < MINC:
            continue
        Tm, _ = cc.board_pose(det, BOARD, K_TRUE, np.zeros(5))
        pose = cc.pose_of(A_i)                                 # what get_flange_pose would report
        A.append(cc.T_pose(np.round(pose, 6)))                 # pyAgxArm resolution ~1e-6 m / rad (assumed)
        B.append(Tm)
        raw[arm].append({"pose": np.round(pose, 6).tolist(), "det": det, "Tcb": Tcb})
    he[arm] = cm.hand_eye(A, B)
    Xe = he[arm]["T_flange_cam"]
    dt = np.linalg.norm(Xe[:3, 3] - X_true[arm][:3, 3]) * 1000
    dr = cc.rot_deg(Xe[:3, :3].T @ X_true[arm][:3, :3])
    check(f"hand-eye {arm}: T_flange_cam", dt < 2.0 and dr < 0.3,
          f"{dt:.2f} mm {dr:.3f} deg, method {he[arm]['method']}, spread {he[arm]['board_spread_mm']:.2f} mm, LOO {he[arm]['loo_max_mm']:.2f} mm")
    truth[arm] = (A, B)
    bar.step(note=f"handeye {arm}")

# 5. world frame from the two hand-eye results (thickness 4 mm: board top at z 0.004 on the table)
cam_in_board = cc.inv(truth["left"][1][0])[:3, 3]
w = cm.world_frame(he["left"]["T_base_board"], he["right"]["T_base_board"], 0.004, CENTER, cam_in_board)
# the true world frame of the test is NOT exactly the claude_piper convention (origin = base midpoint on the table,
# y = right->left base): build that convention from the true bases and compare in it
pl, pr = bases["left"][:3, 3], bases["right"][:3, 3]
yv = (pl - pr) * [1, 1, 0]; yv /= np.linalg.norm(yv)
Rw = np.stack([np.cross(yv, [0, 0, 1.0]), yv, [0, 0, 1.0]], 1)
Tconv = cc.inv(cc.T_from(Rw, [(pl[0] + pr[0]) / 2, (pl[1] + pr[1]) / 2, 0.0]))
errs = []
for arm in ("left", "right"):
    Tb = Tconv @ bases[arm]
    errs.append((np.linalg.norm(np.array(w[arm]["base_xyz_m"]) - Tb[:3, 3]) * 1000,
                 abs(w[arm]["base_yaw_deg"] - math.degrees(math.atan2(Tb[1, 0], Tb[0, 0])))))
check("world frame: base xyz and yaw of both arms", max(e[0] for e in errs) < 3.0 and max(e[1] for e in errs) < 0.3,
      f"max {max(e[0] for e in errs):.2f} mm, {max(e[1] for e in errs):.3f} deg; board centre x {w['board_center_world'][0]:.3f}")
bar.step(note="world")

# 6. pivot: tip 0.142 m along flange z, 7 tilts, 0.3 mm noise
t_true, q_true = np.array([0.001, -0.0005, 0.142]), np.array([0.32, 0.05, 0.02])
Ts = []
for k in range(7):
    R = cc.axis_angle_R([0, 1, 0], 180) @ cc.axis_angle_R(rng.normal(0, 1, 3), rng.uniform(10, 30))
    Ts.append(cc.T_from(R, q_true - R @ t_true + rng.normal(0, 0.0003, 3)))
t, q, rms, spread = cm.pivot(Ts)
axis, tcp, off = cm.tcp_from_offset(t)
jaw, ang = cm.jaw_axis(Ts[0][:3, :3], Ts[0][:3, :3] @ [0, 1, 0], axis)
check("pivot: tcp, approach axis, jaw axis", axis == "z" and abs(tcp - 0.142) < 0.002 and np.linalg.norm(q - q_true) < 0.002
      and jaw == "y", f"tcp {tcp * 1000:.1f} mm off-axis {off:.1f} mm rms {rms:.2f} mm, jaw {jaw}")
bar.step(note="pivot")

# 6b. jog with a fake arm: steps land where asked, rotations are about the flange axes, the box refuses
class _R:
    def get_arm_status(self):
        return None


class FakeArm:
    def __init__(self):
        self.p, self.r, self.sent = np.array([0.3, 0.0, 0.3, 0.0, math.pi / 2, 0.0]), _R(), 0

    def enable(self, speed):
        self.speed = speed

    def pose(self):
        return self.p.copy()

    def move(self, pose, width):
        self.p, self.sent = np.array(pose, float), self.sent + 1


fa = FakeArm()
jg = cc.Jog(fa, 10, 0.05, 0.05)
jg.key("w"); jg.key("w"); jg.key("3"); jg.key("r")
okj = np.allclose(fa.p[:3], [0.32, 0.0, 0.301]) and fa.sent == 3
R0 = cc.T_pose(fa.p)[:3, :3]
jg.key("1"); jg.key("u")
okj &= abs(cc.rot_deg(R0.T @ cc.T_pose(fa.p)[:3, :3]) - 5.0) < 1e-6 and np.allclose(fa.p[:3], [0.32, 0.0, 0.301])
for _ in range(5):
    jg.key("w")
okj &= fa.p[0] <= 0.35 + 1e-9 and "REFUSED" in jg.msg
check("jog: 10 mm / 1 mm steps, 5 deg turn about flange z, box refuses", okj, f"{fa.sent} moves sent, last: {jg.msg}")

# 7. end to end through the real command lines: synthetic session files -> solve.py -> rig_calib.py check / claude
import os, subprocess, tempfile, shutil
tmp = Path(tempfile.mkdtemp(prefix="piper_rig_e2e_"))
env = dict(os.environ, PIPER_RIG_DATA=str(tmp), PIPER_RIG_BOARD=str(tmp / "board.json"), PIPER_RIG_CALIB=str(tmp / "calibration.json"))
bc = dict(BCFG, measured=True, nine_squares_mm=270.0, thickness_mm=4.0)
(tmp / "board.json").write_text(json.dumps(bc))
cal = json.loads((cc.HERE / "calibration.example.json").read_text())
for c in cc.CAMS:                                            # what cam_probe.py --assign would write
    cal["cameras"][c].update(device=f"/dev/v4l/by-path/test-{c}-video-index0", usb_port=f"test-{c}")
for arm in cc.ARMS:                                          # what arm_probe.py would write
    cal["arms"][arm].update(usb_port="1-2:1.0", firmware={"software_version": "test"})
(tmp / "calibration.json").write_text(json.dumps(cal))
ses = tmp / "sessions" / "e2e"; ses.mkdir(parents=True)
J = lambda d: {"ids": d["ids"].tolist(), "px": d["px"].tolist(), "size": [W, H]}
for c in cc.CAMS:
    (ses / f"intrinsics_{c}.jsonl").write_text("".join(json.dumps({"i": i, c: J(v)}) + "\n" for i, v in enumerate(views)))
_xs = min(1.0, 1.9 / (0.9 * SCALE))           # external camera <= 1.9 m from the board (rig_calib check allows <= 2.0 m)
T_ext_board = random_view(dist=(0.8 * _xs, 0.9 * _xs), tilt=(35, 45))
edet = cc.detect(render(T_ext_board), BOARD)
corner = ((BCFG['squares_y'] - 1) // 2) * (BCFG['squares_x'] - 1) + (BCFG['squares_x'] - 1) // 2   # a centre corner
for arm in cc.ARMS:
    (ses / f"handeye_{arm}.jsonl").write_text("".join(json.dumps({"i": i, "pose": r["pose"], f"{arm}_wrist": J(r["det"]),
                                                                   "external": J(edet)}) + "\n" for i, r in enumerate(raw[arm])))
    p_c = (cc.inv(bases[arm]) @ T_world_board @ np.append(cc.board_corners(BOARD)[corner], 1))[:3]
    rows_p = []
    for k in range(6):
        Rk = cc.axis_angle_R([0, 1, 0], 180) @ cc.axis_angle_R(rng.normal(0, 1, 3), rng.uniform(12, 30))
        rows_p.append({"i": k, "corner": corner, "pose": cc.pose_of(cc.T_from(Rk, p_c - Rk @ t_true + rng.normal(0, 3e-4, 3))).tolist()})
    (ses / f"pivot_{arm}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows_p))
    P0 = cc.T_pose(rows_p[0]["pose"])
    (ses / f"pivot_{arm}_jaw.json").write_text(json.dumps({"pose": rows_p[0]["pose"], "jaw_dir_base": (P0[:3, :3] @ [0, 1, 0]).round(3).tolist()}))
py = sys.executable
cmds = [[c_ for c_ in ("intrinsics", "--cam", c)] for c in cc.CAMS] + [["handeye", "--arm", a_] for a_ in cc.ARMS] + \
       [["world"]] + [["pivot", "--arm", a_] for a_ in cc.ARMS]
logs, okc = [], True
for c in cmds:
    p = subprocess.run([py, str(cc.HERE / "solve.py"), *c, "--session", "e2e"], env=env, capture_output=True, text=True)
    logs.append(f"$ solve.py {' '.join(c)}\n{p.stdout}{p.stderr}")
    okc &= p.returncode == 0
for g in ("axes", "estop"):
    subprocess.run([py, str(cc.HERE / "rig_calib.py"), "gate", str(tmp / "calibration.json"), "--gate", g, "--passed", "yes",
                    "--evidence", "e2e"], env=env, capture_output=True, text=True)
chk = subprocess.run([py, str(cc.HERE / "rig_calib.py"), "check", str(tmp / "calibration.json")], env=env, capture_output=True, text=True)
logs.append("$ rig_calib.py check\n" + chk.stdout + chk.stderr)
(tmp / "e2e_log.txt").write_text("\n".join(logs))
calo = json.loads((tmp / "calibration.json").read_text())
errs = [np.linalg.norm(np.array(calo["arms"][a_]["base_xyz_m"]) - (Tconv @ bases[a_])[:3, 3]) * 1000 for a_ in cc.ARMS]
tcps = [calo["arms"][a_]["gripper"]["tcp_m"] for a_ in cc.ARMS]
Xl = np.array(calo["cameras"]["left_wrist"]["extrinsics"]["T_flange_camera"])
check("end to end: solve.py x8 -> rig_calib check 0 FAIL", okc and chk.returncode == 0,
      f"bases off by {max(errs):.2f} mm, tcp {[round(t_ * 1000, 1) for t_ in tcps]} mm, left cam off "
      f"{np.linalg.norm(Xl[:3, 3] - X_true['left'][:3, 3]) * 1000:.2f} mm; log {tmp / 'e2e_log.txt'}")
if okc and chk.returncode == 0:
    cl = subprocess.run([py, str(cc.HERE / "rig_calib.py"), "claude", str(tmp / "calibration.json"), "-o", str(tmp / "rig.json")],
                        env=env, capture_output=True, text=True)
    check("end to end: claude rig.json generated", cl.returncode == 0 and (tmp / "rig.json").exists(), cl.stderr[-200:])
bar.step(note="end to end")

# 7b. the rig's real plan (2026-12-05): board taped, wrist lenses from the hand-eye captures, external camera from its
# one fixed view (f only). Truth: f = 1000 px; the true principal point is 4.5 / 10.5 px off the centre that is assumed.
fv = cm.intrinsics_fixed_view(edet["ids"].ravel(), edet["px"].reshape(-1, 2), BOARD, (W, H))
check("external, one fixed view: f within 3 %", abs(fv["K"][0][0] / 1000 - 1) < 0.03 and fv["rms_px"] < 1.0,
      f"f {fv['K'][0][0]:.1f} (k1 free: {fv['f_k1']:.1f}), {fv['n_corners']} corners, rms {fv['rms_px']:.2f} px")
ses2 = tmp / "sessions" / "e2e_fixed"; ses2.mkdir(parents=True)
shutil.copy(ses / "handeye_left.jsonl", ses2 / "handeye_left.jsonl")
okf, logf = True, []
for c in (["--cam", "left_wrist", "--from", "handeye"], ["--cam", "external", "--from", "fixed"]):
    p = subprocess.run([py, str(cc.HERE / "solve.py"), "intrinsics", *c, "--session", "e2e_fixed"], env=env,
                       capture_output=True, text=True)
    okf &= p.returncode == 0 and "FAIL" not in p.stdout
    logf.append(p.stdout + p.stderr)
calf = json.loads((tmp / "calibration.json").read_text())["cameras"]
fl, fe = calf["left_wrist"]["intrinsics"]["K"][0][0], calf["external"]["intrinsics"]["K"][0][0]
# --accept: ~1 deg of arm noise (the real left arm, 2026-12-05) fails the proposed 5 mm; refused without --accept,
# written with it and the reason stored
ses3 = tmp / "sessions" / "e2e_acc"; ses3.mkdir(parents=True)
_rows = [json.loads(l) for l in (ses / "handeye_left.jsonl").read_text().splitlines()]
for r_ in _rows:
    T_ = cc.T_pose(r_["pose"]); T_[:3, :3] = T_[:3, :3] @ cc.axis_angle_R(rng.normal(0, 1, 3), 1.0)
    r_["pose"] = cc.pose_of(T_).tolist()
(ses3 / "handeye_left.jsonl").write_text("".join(json.dumps(r_) + "\n" for r_ in _rows))
_he = [py, str(cc.HERE / "solve.py"), "handeye", "--arm", "left", "--session", "e2e_acc"]
p1 = subprocess.run(_he, env=env, capture_output=True, text=True)
p2 = subprocess.run(_he + ["--accept", "selftest"], env=env, capture_output=True, text=True)
_acc = json.loads((tmp / "calibration.json").read_text())["cameras"]["left_wrist"]["extrinsics"].get("accepted") or {}
check("solve.py handeye --accept: refused without, written with the reason", p1.returncode == 1 and "NOT written" in p1.stdout
      and p2.returncode == 0 and _acc.get("reason") == "selftest",
      f"without: exit {p1.returncode}; with: exit {p2.returncode}, stored {_acc.get('failed')}" + ("" if p2.returncode == 0 else "\n" + p2.stdout[-600:]))
check("solve.py intrinsics --from handeye / --from fixed", okf and abs(fl / 1000 - 1) < 0.01 and abs(fe / 1000 - 1) < 0.03,
      f"left wrist fx {fl:.1f}, external f {fe:.1f}" + ("" if okf else "\n" + "\n".join(logf)))

# 12. cam_modes: picture size read from inside the stream (the SC233HGS says 1200 rows over USB, sends 1080)
import cam_modes as cmo  # noqa: E402
sc = cmo.h264_sps_size(bytes.fromhex("674d0032963540780113f2cdc040405000005dc00015f90840"))   # SC233HGS, 2026-12-04
ar = cmo.h264_sps_size(bytes.fromhex("674d003296354078012f4dc040405000005dc00015f90840"))     # ar0234, 2026-12-04
_, jp = cv2.imencode(".jpg", np.zeros((48, 64, 3), np.uint8))
okm = ((sc["width"], sc["height"], sc["coded"]) == (3840, 1080, (3840, 1088)) and (ar["width"], ar["height"]) == (3840, 1200)
       and cmo.jpeg_size(jp.tobytes()) == (64, 48) and cmo.jpeg_size(b"nope") is None)
detail = f"SC233HGS SPS {sc['width']}x{sc['height']}, ar0234 SPS {ar['width']}x{ar['height']}, JPEG {cmo.jpeg_size(jp.tobytes())}"
if shutil.which("gst-launch-1.0"):          # x264 High profile, odd height -> crop branch and scaling-list branch
    tmpf = Path(tempfile.mkdtemp()) / "t.h264"
    p = subprocess.run(["gst-launch-1.0", "-q", "videotestsrc", "num-buffers=2", "!", "video/x-raw,width=320,height=180",
                        "!", "x264enc", "!", "video/x-h264,stream-format=byte-stream,profile=high", "!", "filesink",
                        f"location={tmpf}"], capture_output=True)
    if p.returncode == 0:
        s = cmo.h264_size(tmpf.read_bytes())
        okm &= s is not None and (s["width"], s["height"], s["profile"]) == (320, 180, 100)
        detail += f", x264 High 320x180 -> {s and (s['width'], s['height'], s['coded'])}"
check("cam_modes: real size from H.264 SPS (with crop) and JPEG SOF", okm, detail)
import uvc_xu as ux  # noqa: E402
try:
    ux.xu_get(-1, 1, 0x01, 4)          # SET_CUR must be refused before any ioctl
    ro = False
except AssertionError:
    ro = True
import tempfile as _tf  # noqa: E402
_sd = Path(_tf.mkdtemp())
_b1 = dict(BCFG, measured=True)
_b2 = dict(_b1, squares_x=_b1["squares_x"] + 1)               # any other board
okb = cc.session_board(_sd, _b1) == _b1 and cc.session_board(_sd) == _b1 and cc.session_board(_sd, dict(_b1)) == _b1
try:
    cc.session_board(_sd, _b2)
    okb = False
except SystemExit:
    pass
import board_print as bp  # noqa: E402
_img = bp.board_image(json.loads((cc.HERE / "boards" / "charuco_5x7_110mm.json").read_text()), 120)
_big = cc.make_board(dict(squares_x=5, squares_y=7, square_length_m=0.11, marker_length_m=0.082, dictionary="DICT_4X4_50",
                          legacy_pattern=False))
_d = cc.detect(cv2.copyMakeBorder(_img, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255), _big)
check("boards: a session keeps its board and refuses another; the 5x7/110 mm print image detects 24/24",
      okb and _d is not None and len(_d["ids"]) == 24, f"{0 if _d is None else len(_d['ids'])}/24")
import contextlib as _cl, io as _io, shutil as _shu  # noqa: E401,E402
_h = Path(_tf.mkdtemp()); (_h / "boards").mkdir()
for _f in ("charuco_9x12_30mm.json", "charuco_5x7_110mm.json"):
    _shu.copy(cc.HERE / "boards" / _f, _h / "boards" / _f)
_m = dict(json.loads((_h / "boards" / "charuco_9x12_30mm.json").read_text()), preset="charuco_9x12_30mm", measured=True,
          square_length_m=0.0301, marker_length_m=0.02207, thickness_mm=4.5)
(_h / "board.json").write_text(json.dumps(_m))
_oh, _ob = bp.HERE, bp.BOARDS
bp.HERE, bp.BOARDS = _h, _h / "boards"
try:
    with _cl.redirect_stdout(_io.StringIO()):
        bp.use("charuco_5x7_110mm")
        _a1 = json.loads((_h / "board.json").read_text())
        bp.use("charuco_9x12_30mm")
        _a2 = json.loads((_h / "board.json").read_text())
finally:
    bp.HERE, bp.BOARDS = _oh, _ob
check("board_print --use: switch to 5x7 (not measured), back to 9x12 restores its ruler measurement",
      _a1["squares_x"] == 5 and _a1["measured"] is False and _a1["preset"] == "charuco_5x7_110mm"
      and _a2["square_length_m"] == 0.0301 and _a2["thickness_mm"] == 4.5 and _a2["measured"] is True,
      f"after: {_a2['square_length_m']} m, {_a2['thickness_mm']} mm")
import board_scale as _bsc  # noqa: E402
_bc = dict(json.loads((cc.HERE / "boards" / "charuco_9x12_30mm.json").read_text()), square_length_m=0.03,
           marker_length_m=0.022)
_hi = cc.make_board(_bc).generateImage((9 * 300, 12 * 300), marginSize=0)
_rg, _errs = np.random.default_rng(1), []
for _k, _fy in ((0.3, 0.85), (0.5, 0.67), (0.8, 0.8), (1.2, 0.7)):     # px/mm, foreshortening: blob and corner paths
    _im = cv2.resize(_hi, None, fx=_k * 0.1, fy=_k * 0.1 * _fy, interpolation=cv2.INTER_AREA)
    _cv = np.full((1200, 1920), 120, np.uint8)
    for _yy in range(20, 300, 24):                                        # a window-grid distractor
        for _xx in range(100, 1800, 24):
            _cv[_yy:_yy + 12, _xx:_xx + 12] = 40
    _cv[1190 - _im.shape[0]:1190, 800:800 + _im.shape[1]] = _im
    _cv = np.clip(cv2.GaussianBlur(_cv.astype(np.float32), (0, 0), 1.0) + _rg.normal(0, 3, _cv.shape), 0, 255)
    _r = _bsc.measure(_cv.astype(np.uint8), _bc)
    _errs.append(abs(_r["k_short"][1] / (_k * _fy) - 1) * 100 if "k_short" in _r else 999)
check("board_scale: px/mm of a 9x12 board at 0.2-0.85 px/mm (beside a window grid) within 5 %",
      max(_errs) < 5, "errors % " + str([round(e, 1) for e in _errs]))
_vs = []
for _name in ("charuco_5x7_110mm", "charuco_6x8_90mm"):
    _pdf = cc.HERE / "boards" / f"{_name}_A1.pdf"
    _cfg = json.loads((cc.HERE / "boards" / f"{_name}.json").read_text())
    _v = bp.verify_pdf(_pdf, _cfg) if _pdf.exists() else {"corners": 0, "of": -1, "square_mm": None}
    if _v is not None:
        _vs.append((_name, _v["corners"] == _v["of"] and abs((_v["square_mm"] or 0) - _cfg["nominal_square_mm"]) < 0.5, _v))
if _vs:
    check("board PDFs (A1): rendered back, every corner found, square size within 0.5 mm",
          all(ok for _, ok, _ in _vs), "; ".join(f"{nm}: {v['corners']}/{v['of']}, {v['square_mm'] and round(v['square_mm'], 2)} mm"
                                                 for nm, _, v in _vs))
check("uvc_xu: UVCIOC_CTRL_QUERY = linux/uvcvideo.h value; the tool refuses SET requests",
      ux.UVCIOC_CTRL_QUERY == 0xC0107521 and ro, hex(ux.UVCIOC_CTRL_QUERY))
bar.close()

print(f"\nselftest_calib: {ok_n}/{len(results)} passed")
sys.exit(0 if ok_n == len(results) else 1)
