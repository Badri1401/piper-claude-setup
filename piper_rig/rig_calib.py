#!/usr/bin/env python3
"""One calibration file for the bimanual Piper X rig, shared by every controller (Claude, DreamZero, pi0.5).

The rig (arms, grippers, cameras, table) stays the same; only the software changes. So the hardware facts live in ONE
file (calibration.json, template: calibration.example.json), and each controller's settings are generated from it
instead of being typed again per repo. Pattern from VLA Eval/fr3-hand-eye-calibration: T_a_b convention
(hec_common.py:7-9), source notes next to the numbers, matrix checks before use (NEW_RIG_SETUP.md section 0 step 5).

Needs only numpy. Commands:
  python rig_calib.py check   calibration.json                       # PASS/FAIL table; exit 1 on any FAIL
  python rig_calib.py claude  calibration.json -o ../dream_sample/claude_piper/rig.json
  python rig_calib.py dream   calibration.json --arm right           # flags for dream_sample/run_dream.py
  python rig_calib.py pi05    calibration.json                       # camera keys + state order (ALOHA layout)
  python rig_calib.py selftest                                       # offline tests against the real repo code
"""
import argparse
import copy
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent                      # this folder sits in dream_sample/ AND in claude_piper/ (same files in both repos)


def _find(fname, *cands):
    return next((c for c in cands if (c / fname).exists()), None)


CLAUDE_DIR = _find("rig.py", REPO, REPO / "claude_piper")                 # claude_piper repo (or its checkout in dream_sample)
DREAM_DIR = _find("retarget.py", REPO, REPO.parent)                       # dream_sample repo (claude_piper is checked out inside it)
DEFAULT_CALIB = Path(os.environ.get("PIPER_RIG_CALIB", "~/piper_rig_data/calibration.json")).expanduser()
# claude_piper/rig.example.json values (2026-12-03), used only to fill the template in tests
EXAMPLE = {"arms": {"left": {"can": "can_left", "base_xyz": [0.0, 0.30, 0.0], "base_yaw_deg": 0.0,
                             "box": [[0.10, 0.50], [-0.05, 0.60], [0.0, 0.40]]},
                    "right": {"can": "can_right", "base_xyz": [0.0, -0.30, 0.0], "base_yaw_deg": 0.0,
                              "box": [[0.10, 0.50], [-0.60, 0.05], [0.0, 0.40]]}},
           "tcp_m": 0.13, "approach_axis": "z", "jaw_axis": "y",
           "cams": {"external": "/dev/video4", "left_wrist": "/dev/video0", "right_wrist": "/dev/video2"}}
ARMS = ("left", "right")
CAMS = ("external", "left_wrist", "right_wrist")
FILL = "FILL_ME"


# ------------------------------------------------------------------------------------------------------- SE(3)
def rpy_to_R(r, p, y):
    """R = Rz(y) Ry(p) Rx(r): the pyAgxArm convention (same formula as claude_piper/rig.py:49-54)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def T_world_base(cal, arm):
    a = cal["arms"][arm]
    return T_from(rpy_to_R(0.0, 0.0, math.radians(a["base_yaw_deg"])), np.asarray(a["base_xyz_m"], float))


def T_base_flange(pose):
    """pyAgxArm get_flange_pose() [x, y, z, roll, pitch, yaw] -> 4x4."""
    return T_from(rpy_to_R(*pose[3:6]), np.asarray(pose[:3], float))


def T_world_camera(cal, cam, flange_poses=None):
    """Pose of a camera's optical frame in the world. Wrist cameras need that arm's current flange pose."""
    ext = cal["cameras"][cam]["extrinsics"]
    if cam == "external":
        return None if ext["T_world_camera"] is None else np.asarray(ext["T_world_camera"], float)
    if ext["T_flange_camera"] is None:
        return None
    arm = cam.split("_")[0]
    return T_world_base(cal, arm) @ T_base_flange(flange_poses[arm]) @ np.asarray(ext["T_flange_camera"], float)


def crop_eye(img, cam_cfg):
    """Side-by-side stereo frame -> the eye named in the file. Other layouts pass through unchanged."""
    s = cam_cfg["stream"]
    if s.get("layout") != "side_by_side" or img.shape[1] != s["width"]:
        return img        # not the full stereo frame (driver gave another mode): caller must check the size
    half = img.shape[1] // 2
    return img[:, :half] if s.get("eye", "left") == "left" else img[:, half:]


# ------------------------------------------------------------------------------------------------------- load / check
def load(path):
    return json.loads(Path(path).read_text())


def _fill_paths(o, path=""):
    if isinstance(o, dict):
        for k, v in o.items():
            if not k.startswith("_"):           # notes may say FILL_ME; only values count
                yield from _fill_paths(v, f"{path}.{k}" if path else k)
    elif isinstance(o, list):
        for i, v in enumerate(o):
            yield from _fill_paths(v, f"{path}[{i}]")
    elif isinstance(o, str) and o.startswith(FILL):
        yield path


def _matrix_rows(T, name, near_m=None, origin=None):
    """fr3 NEW_RIG_SETUP.md section 0 step 5: orthonormal, det +1, last row 0 0 0 1, plausible distance."""
    rows = []
    T = np.asarray(T, float)
    if T.shape != (4, 4):
        return [("FAIL", f"{name}: shape {T.shape}, want 4x4")]
    R = T[:3, :3]
    e = float(np.abs(R.T @ R - np.eye(3)).max())
    rows.append(("PASS" if e < 1e-6 else "FAIL", f"{name}: |R^T R - I| = {e:.1e} (< 1e-6)"))
    d = float(np.linalg.det(R))
    rows.append(("PASS" if abs(d - 1) < 1e-6 else "FAIL", f"{name}: det R = {d:.6f} (+1)"))
    ok = np.allclose(T[3], [0, 0, 0, 1])
    rows.append(("PASS" if ok else "FAIL", f"{name}: last row {T[3].tolist()} (0 0 0 1)"))
    if near_m is not None:
        dist = float(np.linalg.norm(T[:3, 3] - (np.zeros(3) if origin is None else origin)))
        rows.append(("PASS" if dist <= near_m else "FAIL", f"{name}: translation {dist:.3f} m (<= {near_m} m)"))
    return rows


def check(cal):
    """List of (PASS|FAIL|INFO, text). Any FAIL = not usable for motion."""
    rows = []
    fills = list(_fill_paths(cal))
    rows.append(("PASS" if not fills else "FAIL", f"{len(fills)} values still FILL_ME" + (": " + ", ".join(fills) if fills else "")))
    if cal.get("schema") != "piper_rig_calib/1":
        rows.append(("FAIL", f"schema {cal.get('schema')!r}, want 'piper_rig_calib/1'"))
    s, tz = cal["safety"], cal["table"]["z_m"]
    bases = {}
    for arm in ARMS:
        a = cal["arms"][arm]
        g = a["gripper"]
        if isinstance(a.get("base_xyz_m"), list) and not isinstance(a.get("base_yaw_deg"), str):
            bases[arm] = np.asarray(a["base_xyz_m"], float)
            rows += _matrix_rows(T_world_base(cal, arm), f"T_world_base[{arm}]", near_m=1.0)
        if isinstance(g.get("tcp_m"), (int, float)):
            rows.append(("PASS" if 0.05 <= g["tcp_m"] <= 0.25 else "FAIL", f"{arm} tcp_m {g['tcp_m']} (0.05..0.25 m)"))
        ax = [g.get("approach_axis"), g.get("jaw_axis")]
        if all(isinstance(v, str) and not v.startswith(FILL) for v in ax):
            same = ax[0].strip("+-") == ax[1].strip("+-")
            rows.append(("FAIL" if same else "PASS", f"{arm} approach_axis {ax[0]} / jaw_axis {ax[1]} differ"))
        box = a.get("box_world_m")
        if isinstance(box, list):
            b = np.asarray(box, float)
            rows.append(("PASS" if np.all(b[:, 0] < b[:, 1]) else "FAIL", f"{arm} box lo < hi on every axis"))
            rows.append(("PASS" if b[2, 0] >= tz - 1e-9 else "FAIL",
                         f"{arm} box z_lo {b[2, 0]} >= table z {tz} (pinch_min is checked per move by the controller)"))
            if arm in bases:
                corners = np.array([[x, y, z] for x in b[0] for y in b[1] for z in b[2]])
                far = float(np.linalg.norm(corners - bases[arm], axis=1).max())
                rows.append(("INFO", f"{arm} box farthest corner {far:.2f} m from its base (reach {s['reach_m']} m; "
                                     f"the controller refuses targets beyond reach)"))
    if len(bases) == 2:
        rows.append(("PASS" if bases["left"][1] > bases["right"][1] else "FAIL",
                     f"left base y {bases['left'][1]:+.3f} > right base y {bases['right'][1]:+.3f} (world +y = left)"))
        d = float(np.linalg.norm(bases["left"] - bases["right"]))
        rows.append(("PASS" if d > s["keep_apart_m"] else "FAIL", f"bases {d:.3f} m apart (> keep_apart {s['keep_apart_m']})"))
    for arm in ARMS:
        tilt = cal["arms"][arm].get("base_tilt_deg")
        if tilt is not None:
            acc = cal["arms"][arm].get("_base_accepted")
            st = "PASS" if tilt <= 2.0 else ("WARN" if acc else "FAIL")
            rows.append((st, f"{arm} base tilt {tilt:.2f} deg (<= 2; claude rig.py models yaw only)"
                             + (f"; ACCEPTED by the operator {acc.get('at', '')}: {acc.get('reason', '')}" if st == "WARN" else "")))
        if str(cal["arms"][arm].get("_box", "")).startswith("PROPOSED"):
            rows.append(("INFO", f"{arm} box_world_m is a PROPOSAL from solve.py world: look at it, then delete the _box note"))
    for g in ("axes", "estop", "pinch_touch_left", "pinch_touch_right"):
        v = cal.get("gates", {}).get(g, {})
        st = "PASS" if v.get("passed") is True else ("WARN" if v.get("passed") == "waived" else "FAIL")
        rows.append((st, f"gate {g}: passed={v.get('passed')} evidence={v.get('evidence')}"
                         + (" (WAIVED by the operator: not tested)" if st == "WARN" else "")))
    cans = [cal["arms"][a]["can"] for a in ARMS]
    rows.append(("PASS" if cans[0] != cans[1] else "FAIL", f"CAN channels {cans} differ"))
    devs = [cal["cameras"][c]["device"] for c in CAMS]
    real = [d for d in devs if not str(d).startswith(FILL)]
    rows.append(("PASS" if len(set(real)) == len(real) else "FAIL", f"camera devices differ: {devs}"))
    for d in real:
        if str(d).startswith("/dev/video"):
            rows.append(("INFO", f"{d}: /dev/videoN can change after a reboot or replug; /dev/v4l/by-path/... does not"))
    for c in CAMS:
        cc = cal["cameras"][c]
        s_, intr = cc["stream"], cc["intrinsics"]
        if s_.get("layout") == "side_by_side" and intr.get("size") != [s_["width"] // 2, s_["height"]]:
            rows.append(("FAIL", f"{c}: intrinsics size {intr.get('size')} is not one eye of {s_['width']}x{s_['height']}"))
        if intr.get("K") is not None:
            K = np.asarray(intr["K"], float).reshape(3, 3)
            ok = K[0, 0] > 0 and K[1, 1] > 0 and 0 < K[0, 2] < intr["size"][0] and 0 < K[1, 2] < intr["size"][1]
            rows.append(("PASS" if ok else "FAIL", f"{c}: K fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}"))
        else:
            rows.append(("INFO", f"{c}: no intrinsics (fine for Claude / DreamZero; needed for 3-D from pixels)"))
        ext = cc["extrinsics"]
        key = "T_world_camera" if c == "external" else "T_flange_camera"
        if ext.get(key) is not None:
            rows += _matrix_rows(ext[key], f"{c} {key}", near_m=2.0 if c == "external" else 0.2)
        else:
            rows.append(("INFO", f"{c}: {key} not calibrated"))
    return rows


def _need_ready(cal, what):
    bad = [r for r in check(cal) if r[0] == "FAIL"]
    if what == "claude":                    # rig.json is needed FOR the axes check (pose_check.py), so allow open manual gates
        manual = [r for r in bad if r[1].startswith(("gate axes", "gate estop"))]
        for _, t in manual:
            print(f"WARN  {t}: no motion until this gate passes", file=sys.stderr)
        bad = [r for r in bad if r not in manual]
    if bad:
        sys.exit(f"{what}: calibration has {len(bad)} FAIL rows; run `rig_calib.py check` first:\n  "
                 + "\n  ".join(t for _, t in bad))


# ------------------------------------------------------------------------------------------------------- per-software views
CLAUDE_HW_KEYS = ("table_z", "arms", "tcp_m", "approach_axis", "jaw_axis", "reach_m", "keep_apart_m",
                  "pinch_min_above_table_m", "flange_min_above_table_m", "gripper_open_m", "cams")


def to_claude(cal, software_base):
    """claude_piper rig.json = its own software settings (step sizes, grip force ...) + the hardware from this file.
    claude_piper's Rig has ONE gripper geometry for both arms and only a base yaw (no roll/pitch)."""
    g = {a: cal["arms"][a]["gripper"] for a in ARMS}
    for k in ("approach_axis", "jaw_axis"):
        if g["left"][k] != g["right"][k]:
            sys.exit(f"claude_piper supports one gripper geometry; left {k}={g['left'][k]} right {k}={g['right'][k]}")
    if abs(g["left"]["tcp_m"] - g["right"]["tcp_m"]) > 0.003:
        sys.exit(f"claude_piper supports one tcp_m; left {g['left']['tcp_m']} and right {g['right']['tcp_m']} differ by "
                 f"more than 3 mm: re-do the pivot of one arm or check the fingers")
    out = copy.deepcopy(software_base)
    s = cal["safety"]
    out.update({
        "_readme": f"GENERATED by piper_rig/rig_calib.py from calibration '{cal['rig']['name']}' "
                   f"({cal['rig']['recorded']}). Edit the calibration file, not the hardware keys here.",
        "table_z": cal["table"]["z_m"],
        "arms": {a: {"can": cal["arms"][a]["can"], "base_xyz": cal["arms"][a]["base_xyz_m"],
                     "base_yaw_deg": cal["arms"][a]["base_yaw_deg"], "box": cal["arms"][a]["box_world_m"]} for a in ARMS},
        # one value for both arms: the LONGER tip (table-height checks then stay conservative), the SMALLER opening
        "tcp_m": max(g["left"]["tcp_m"], g["right"]["tcp_m"]), "approach_axis": g["left"]["approach_axis"],
        "jaw_axis": g["left"]["jaw_axis"], "gripper_open_m": min(g["left"]["open_max_m"], g["right"]["open_max_m"]),
        "reach_m": s["reach_m"], "keep_apart_m": s["keep_apart_m"],
        "pinch_min_above_table_m": s["pinch_min_above_table_m"], "flange_min_above_table_m": s["flange_min_above_table_m"],
        "speed_percent": min(int(software_base.get("speed_percent", s["speed_percent_max"])), s["speed_percent_max"]),
        "cams": {c: cal["cameras"][c]["device"] for c in CAMS},
        "cam_streams": {c: cal["cameras"][c]["stream"] for c in CAMS},   # mode to ask + eye crop (hw.LiveCams)
    })
    out.pop("external_cam_note", None)
    return out


def to_dream(cal, arm, z_min_cm_default=5.0):
    """Flags for dream_sample/run_dream.py driving ONE arm.
    retarget.py:91-93 turns the Franka hand displacement into the Piper base frame with Rz(base_yaw). With the virtual
    Franka aligned to the world (+x forward), the Piper base frame is the world turned by base_yaw_deg, so
    --base-yaw-deg = -base_yaw_deg (checked numerically in selftest). The z floor only ever gets stricter."""
    a, s = cal["arms"][arm], cal["safety"]
    z_floor_base = cal["table"]["z_m"] + s["flange_min_above_table_m"] - a["base_xyz_m"][2]   # flange z in the base frame
    return {"--can": a["can"], "--ext0": cal["cameras"]["external"]["device"],
            "--wrist": cal["cameras"][f"{arm}_wrist"]["device"],
            "--base-yaw-deg": -float(a["base_yaw_deg"]) + 0.0,     # + 0.0 turns -0.0 into 0.0
            "--gripper-max-mm": round(a["gripper"]["open_max_m"] * 1000, 1),
            "--z-min-cm": round(max(z_min_cm_default, z_floor_base * 100), 1),
            "--speed-percent": min(20, s["speed_percent_max"])}


def to_pi05(cal):
    """ALOHA layout as in openpi src/openpi/policies/aloha_policy.py (cameras: cam_high, cam_low, cam_left_wrist,
    cam_right_wrist; state = [left 6 joints, left gripper, right 6 joints, right gripper], 14 values). Piper X has 6
    joints + gripper per arm, so it fits. NOT checked against a pi0.5 Piper config: none exists in this folder yet."""
    return {"images": {"cam_high": cal["cameras"]["external"]["device"], "cam_low": None,
                       "cam_left_wrist": cal["cameras"]["left_wrist"]["device"],
                       "cam_right_wrist": cal["cameras"]["right_wrist"]["device"]},
            "crop": {c: cal["cameras"][c]["stream"] for c in CAMS},
            "state_order": ["left_j1..j6", "left_gripper", "right_j1..j6", "right_gripper"],
            "can": {a: cal["arms"][a]["can"] for a in ARMS},
            "gripper_open_max_m": {a: cal["arms"][a]["gripper"]["open_max_m"] for a in ARMS}}


# ------------------------------------------------------------------------------------------------------- selftest
def _filled_example():
    """The template with claude_piper/rig.example.json's placeholder numbers in the FILL_ME slots (tests only)."""
    cal = load(HERE / "calibration.example.json")
    ex = copy.deepcopy(EXAMPLE)
    if CLAUDE_DIR is not None:
        ex = load(CLAUDE_DIR / "rig.example.json")
    cal["rig"].update(host="test-host", recorded="2026-12-04")
    for arm in ARMS:
        a, e = cal["arms"][arm], ex["arms"][arm]
        a.update(usb_port="1-2.1:1.0", firmware="DEFAULT", base_xyz_m=e["base_xyz"], base_yaw_deg=e["base_yaw_deg"],
                 _base="test", box_world_m=e["box"])
        a["gripper"].update(tcp_m=ex["tcp_m"], approach_axis=ex["approach_axis"], jaw_axis=ex["jaw_axis"])
    for c in CAMS:
        cal["cameras"][c].update(device=ex["cams"][c], usb_port="1-3")
    for g in ("axes", "estop", "pinch_touch_left", "pinch_touch_right"):
        cal["gates"][g].update(passed=True, evidence="test")
    return cal, ex


def selftest():
    n = 0
    tmpl = load(HERE / "calibration.example.json")
    assert any(r[0] == "FAIL" for r in check(tmpl)), "template with FILL_ME must FAIL"; n += 1
    cal, ex = _filled_example()
    fails = [t for st, t in check(cal) if st == "FAIL"]
    assert not fails, fails; n += 1
    w = copy.deepcopy(cal); w["gates"]["pinch_touch_left"].update(passed="waived", evidence="operator: skipped")
    st = [st for st, t in check(w) if t.startswith("gate pinch_touch_left")]
    assert st == ["WARN"], st          # waived: never PASS, never silently FAIL-free without the WARN line
    w["gates"]["pinch_touch_left"]["passed"] = "yes"          # a string that is not True / "waived" stays FAIL
    assert [st for st, t in check(w) if t.startswith("gate pinch_touch_left")] == ["FAIL"]

    # 1. claude view == claude_piper's own rig.example.json for every hardware key, and its Rig accepts it
    out = to_claude(cal, ex)
    for k in CLAUDE_HW_KEYS:
        if k in ex:
            assert out[k] == ex[k] or (k == "arms" and all(out[k][a][f] == ex[k][a][f] for a in ARMS for f in ex[k][a])), k
    pose = np.array([0.25, 0.05, 0.20, 0.1, 1.2, -0.4])
    T = T_world_base(cal, "left") @ T_base_flange(pose)       # same flange point through this file's math
    if CLAUDE_DIR is None:
        print("SKIP  claude_piper/rig.py not found next to this folder (groups 1-2)")
    else:
        sys.path.insert(0, str(CLAUDE_DIR))
        import rig as claude_rig                                # the real claude_piper/rig.py
        _, _, pf = claude_rig.Rig(out).from_base("left", pose)
        assert np.allclose(T[:3, 3], pf, atol=1e-12); n += 1
        # 2. a rotated base: claude Rig and this file agree on where the flange is
        cal2 = copy.deepcopy(cal)
        cal2["arms"]["right"]["base_yaw_deg"] = 90.0
        _, _, pf2 = claude_rig.Rig(to_claude(cal2, ex)).from_base("right", pose)
        assert np.allclose((T_world_base(cal2, "right") @ T_base_flange(pose))[:3, 3], pf2, atol=1e-12); n += 1

    # 3. dream view: the sign of --base-yaw-deg, checked with the real dream_sample/retarget.py
    yaws = (90.0, -30.0, 180.0)
    if DREAM_DIR is None:
        print("SKIP  dream_sample/retarget.py not found (group 3)")
        yaws = ()
    else:
        sys.path.insert(0, str(DREAM_DIR))
        import retarget as rt
    for yaw in yaws:
        cal3 = copy.deepcopy(cal)
        cal3["arms"]["right"]["base_yaw_deg"] = yaw
        flags = to_dream(cal3, "right")
        rc = rt.RetargetCfg(scale=1.0, box_m=10, max_step_m=10, z_min_m=-10, use_rotation=False,
                            base_yaw_rad=math.radians(flags["--base-yaw-deg"]))
        q0 = rt.FRANKA_HOME.copy()
        p0 = np.array([0.3, 0.0, 0.3, 0.0, np.pi / 2, 0.0])
        re = rt.Retargeter(rc, q0, p0)
        q1 = q0.copy(); q1[0] += 0.2                            # some Franka motion
        dp_world = rt.franka_fk(q1)[:3, 3] - rt.franka_fk(q0)[:3, 3]   # virtual Franka aligned with the world
        tgt, _ = re.target(q1)
        dp_world_piper = T_world_base(cal3, "right")[:3, :3] @ (tgt[:3] - p0[:3])
        assert np.allclose(dp_world_piper, dp_world, atol=1e-9), (yaw, dp_world_piper, dp_world)
    n += bool(yaws)

    # 4. z floor only gets stricter: base 10 cm below the table top -> 15 cm in its frame; level base -> the 5 cm default
    cal4 = copy.deepcopy(cal)
    cal4["arms"]["right"]["base_xyz_m"] = [0.0, -0.30, -0.10]   # base 10 cm BELOW the table top (on a lower rail)
    assert to_dream(cal4, "right")["--z-min-cm"] == 15.0
    assert to_dream(cal, "right")["--z-min-cm"] == 5.0; n += 1

    # 5. planted errors are caught
    bad = copy.deepcopy(cal); bad["arms"]["left"]["base_xyz_m"] = [0.0, -0.4, 0.0]           # arms swapped
    assert any("left base y" in t for st, t in check(bad) if st == "FAIL")
    bad = copy.deepcopy(cal); bad["cameras"]["right_wrist"]["device"] = bad["cameras"]["left_wrist"]["device"]
    assert any("devices differ" in t for st, t in check(bad) if st == "FAIL")
    bad = copy.deepcopy(cal); bad["cameras"]["left_wrist"]["extrinsics"]["T_flange_camera"] = \
        [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, -1, 0.05], [0, 0, 0, 1]]                            # det -1
    assert any("det R" in t for st, t in check(bad) if st == "FAIL")
    bad = copy.deepcopy(cal); bad["arms"]["left"]["base_tilt_deg"] = 2.85                     # tilt: FAIL ...
    assert any("left base tilt" in t for st, t in check(bad) if st == "FAIL")
    bad["arms"]["left"]["_base_accepted"] = {"reason": "selftest", "at": "now"}                # ... WARN once accepted
    assert any("left base tilt" in t and "ACCEPTED" in t for st, t in check(bad) if st == "WARN")
    assert not any("left base tilt" in t for st, t in check(bad) if st == "FAIL")
    bad = copy.deepcopy(cal); bad["arms"]["left"]["gripper"]["jaw_axis"] = "-z"
    assert any("differ" in t and "approach" in t for st, t in check(bad) if st == "FAIL")
    bad = copy.deepcopy(cal); bad["arms"]["right"]["gripper"]["tcp_m"] = bad["arms"]["left"]["gripper"]["tcp_m"] + 0.005
    try:
        to_claude(bad, ex); raise AssertionError("different grippers must be refused for claude_piper")
    except SystemExit:
        pass
    n += 1

    # 6. wrist camera pose chain and stereo crop
    cal6 = copy.deepcopy(cal)
    Tfc = T_from(rpy_to_R(0.3, -0.2, 0.1), [0.0, 0.07, 0.03])
    cal6["cameras"]["left_wrist"]["extrinsics"]["T_flange_camera"] = Tfc.tolist()
    Twc = T_world_camera(cal6, "left_wrist", {"left": pose})
    assert np.allclose(Twc, T @ Tfc); n += 1
    img = np.zeros((1200, 3840, 3), np.uint8); img[:, 1920:] = 255
    assert crop_eye(img, cal["cameras"]["external"]).max() == 0 and crop_eye(img, cal["cameras"]["external"]).shape == (1200, 1920, 3)
    assert crop_eye(np.zeros((480, 640, 3)), cal["cameras"]["external"]).shape == (480, 640, 3); n += 1
    print(f"rig_calib selftest: {n}/{n} groups passed")


# ------------------------------------------------------------------------------------------------------- CLI
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["check", "claude", "dream", "pi05", "gate", "selftest"])
    ap.add_argument("calib", nargs="?", default=str(DEFAULT_CALIB))
    ap.add_argument("--gate", choices=["axes", "estop", "pinch_touch_left", "pinch_touch_right"],
                    help="gate: which manual check you did")
    ap.add_argument("--passed", choices=["yes", "no", "waived"],
                    help="gate: result; waived = the operator skips the test (check shows WARN, never PASS)")
    ap.add_argument("--evidence", help="gate: what you saw / log path")
    ap.add_argument("-o", "--out", help="claude: where to write rig.json (default: print)")
    ap.add_argument("--claude-base", default=None,
                    help="claude: file with claude_piper's own software settings (default: its rig.example.json if found)")
    ap.add_argument("--arm", choices=ARMS, default="right", help="dream: which arm DreamZero drives")
    a = ap.parse_args()
    if a.cmd == "selftest":
        return selftest()
    cal = load(a.calib)
    if a.cmd == "gate":
        if not (a.gate and a.passed and a.evidence):
            ap.error("gate needs --gate, --passed and --evidence")
        import datetime
        val = "waived" if a.passed == "waived" else a.passed == "yes"
        cal["gates"].setdefault(a.gate, {}).update(passed=val, evidence=a.evidence,
                                                   date=datetime.datetime.now().astimezone().isoformat(timespec="seconds"))
        Path(a.calib).write_text(json.dumps(cal, indent=1) + "\n")
        print(f"gate {a.gate}: passed={val}")
        return
    if a.cmd == "check":
        rows = check(cal)
        for st, t in rows:
            print(f"{st:4}  {t}")
        nf = sum(st == "FAIL" for st, _ in rows)
        print(f"\n{nf} FAIL, {sum(st == 'PASS' for st, _ in rows)} PASS")
        sys.exit(1 if nf else 0)
    _need_ready(cal, a.cmd)
    if a.cmd == "claude":
        if a.claude_base:
            base = load(a.claude_base)
        elif CLAUDE_DIR is not None:
            base = load(CLAUDE_DIR / "rig.example.json")
        else:                                   # claude_piper not next to this folder: its rig.py DEFAULTS fill the rest
            base = copy.deepcopy(EXAMPLE)
        txt = json.dumps(to_claude(cal, base), indent=1)
        if a.out:
            Path(a.out).write_text(txt + "\n")
            print(f"wrote {a.out}")
        else:
            print(txt)
    elif a.cmd == "dream":
        print(" ".join(f"{k} {v}" for k, v in to_dream(cal, a.arm).items()))
    elif a.cmd == "pi05":
        print(json.dumps(to_pi05(cal), indent=1))


if __name__ == "__main__":
    main()
