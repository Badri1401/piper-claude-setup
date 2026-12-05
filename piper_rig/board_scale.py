"""MEASURE, on the real camera, (1) the scale (px per mm) at a board placement and (2) the marker size the camera can
decode. Numbers from images only; nothing assumed except the printed size of the 9x12 board (board.json). No arm.

  python piper_rig/board_scale.py --cam external                  # one live frame: scale + decode at this placement
  python piper_rig/board_scale.py --image frame.png               # same, from a saved full eye image
  python piper_rig/board_scale.py --cam external --sweep 60       # 60 s: move the 9x12 board slowly near -> far;
                                                                  #  prints the REAL decode rate per marker size

How: the 9x12 board's 54 solid black squares are found as blobs (works even when its markers cannot be decoded); each
square's own short side (foreshortened by the viewing angle) gives the local scale; marker short side = square short
side x marker/square (22/30). The ArUco detector then says which markers it really decoded. Every size below is the
SHORT side: it limits decoding.

Limits (px, short side of a marker, 1920-wide eye): FAIL < 14.4 (OpenCV rejects it outright), lower limit 24.6 (every
DICT_4X4 marker decoded, measured), target 36.9 = lower limit x 1.5 buffer, applied to the WORST (5th pct) marker. Scale accuracy: worst 4 %
in 27 synthetic cases (selftest). See piper_rig/CAMERAS.md, "Board size". Replace 18 by the --sweep result.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import calib_core as cc  # noqa: E402

# Marker short side, px (1920x1200 eye). fail: OpenCV's default minMarkerPerimeterRate 0.03 rejects any marker with a
# perimeter < 0.03 x 1920 = 57.6 px (side 14.4 px). design (lower limit): 24.6 px = smallest size from which EVERY
# DICT_4X4_50 marker decoded on the external camera (guided sheet sweep 2026-12-04 22:35, auto exposure, tuned decoder
# calib_core.detector_params(); 18-24 px: 81-100 %). target = lower limit x buffer, for the WORST marker.
LIM = {"fail_below_px": 14.4, "design_px": 24.6, "buffer": 1.5}


def squares(gray, sq_x=9, sq_y=12):
    """Solid squares of the board: array [N, 4] (x, y, short side px, long side px) of the largest connected cluster of
    similar square blobs (neighbours closer than 2.2 sides, sizes within x1.5). Rotation independent."""
    _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    cnts, _ = cv2.findContours(bw, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < 20 or a > 60000:
            continue
        (cx, cy), (w, h), _ = cv2.minAreaRect(c)
        if min(w, h) <= 0:
            continue
        if a < 150:                       # small blob (side < ~12 px): near-square, solid
            bad = max(w, h) / min(w, h) > 2.0 or a / (w * h) < 0.75
        else:                             # bigger: any 4-corner blob (skewed by perspective and rotation)
            bad = max(w, h) / min(w, h) > 2.5 or a / (w * h) < 0.65 or len(cv2.approxPolyDP(c, 0.12 * np.sqrt(a), True)) != 4
        if bad:
            continue
        out.append((cx, cy, min(w, h), max(w, h)))
    if len(out) < 6:
        return np.zeros((0, 4))
    p = np.array(out)
    sz = np.sqrt(p[:, 2] * p[:, 3])
    d = np.sqrt(((p[:, None, :2] - p[None, :, :2]) ** 2).sum(-1))
    rel = sz[:, None] / sz[None, :]
    adj = (d < 2.2 * np.maximum(sz[:, None], sz[None, :])) & (rel < 1.5) & (rel > 1 / 1.5)
    np.fill_diagonal(adj, False)
    seen, comps = np.zeros(len(p), bool), []
    for i in range(len(p)):
        if seen[i]:
            continue
        comp, stack = [], [i]
        seen[i] = True
        while stack:
            j = stack.pop()
            comp.append(j)
            for k in np.nonzero(adj[j] & ~seen)[0]:
                seen[k] = True
                stack.append(k)
        comps.append(comp)
    # the board has sq_x*sq_y//2 solid squares: prefer the cluster closest to that count (a window grid or a tiled
    # floor can be a BIGGER cluster); clusters with more than 2 extra squares are not the board
    n = sq_x * sq_y // 2
    # at mid range the markers separate from the squares and join the cluster (up to ~2n blobs): then keep the n
    # biggest blobs (solid square 30 mm vs marker 22 mm)
    ok = [c for c in comps if n - 10 <= len(c) <= 2 * n + 6]
    if not ok:
        return np.zeros((0, 4))
    c = p[min(ok, key=lambda c: min(abs(len(c) - n), abs(len(c) - 2 * n)))]
    if len(c) > n + 2:
        c = c[np.argsort(-np.sqrt(c[:, 2] * c[:, 3]))[:n]]
    return c


def measure(img, bcfg, roi=None, ann=None):
    """roi = (x, y, w, h) in eye pixels: look for the board only there. ann = path: save the frame with the squares
    that were measured (check that they are the board)."""
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    gfull = g                    # decoding always on the FULL frame: OpenCV's size floor is relative to the image size
    x0 = y0 = 0
    if roi:
        x0, y0, w, h = roi
        g = g[y0:y0 + h, x0:x0 + w]
    nx = bcfg["squares_x"] - 1
    det = cc.detect(gfull, cc.make_board(bcfg))
    if det is not None and roi:
        m = ((det["px"][:, 0] >= x0) & (det["px"][:, 0] < x0 + roi[2]) & (det["px"][:, 1] >= y0)
             & (det["px"][:, 1] < y0 + roi[3]))
        det = {"ids": det["ids"][m], "px": det["px"][m] - (x0, y0)} if m.sum() >= 6 else None
    if det is not None:
        # exact: ChArUco corners with known grid positions; pitch = distance to the next corner in x and in y
        pos = dict(zip(det["ids"].tolist(), det["px"]))
        short_c, long_c, pts = [], [], []
        for i, q in pos.items():
            r_, d_ = pos.get(i + 1) if (i % nx) < nx - 1 else None, pos.get(i + nx)
            if r_ is not None and d_ is not None:
                u, v = np.linalg.norm(r_ - q), np.linalg.norm(d_ - q)
                short_c.append(min(u, v))
                long_c.append(max(u, v))
                pts.append(q)
        if len(short_c) >= 4:
            sq = np.array([(x, y, a_, b_) for (x, y), a_, b_ in zip(pts, short_c, long_c)])
            src = f"{len(det['ids'])} ChArUco corners (exact)"
        else:
            det = None
    if det is None:
        sq = squares(g, bcfg["squares_x"], bcfg["squares_y"])
        src = "square blobs (markers not decodable)"
    if ann is not None:
        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
        for cx, cy, a, b in sq:
            cv2.circle(vis, (int(cx + x0), int(cy + y0)), max(3, int(a / 2)), (0, 0, 255), 2)
        if roi:
            cv2.rectangle(vis, (x0, y0), (x0 + roi[2], y0 + roi[3]), (255, 0, 0), 2)
        cv2.imwrite(str(ann), vis)
    res = {"blobs": len(sq), "expected": bcfg["squares_x"] * bcfg["squares_y"] // 2}
    if len(sq) < 12:
        return res
    sq_mm = bcfg["square_length_m"] * 1000
    ratio = bcfg["marker_length_m"] / bcfg["square_length_m"]
    res["source"] = src
    if det is not None:
        short, long_ = sq[:, 2], sq[:, 3]
        nmax = (bcfg["squares_x"] - 1) * (bcfg["squares_y"] - 1)      # not "whole board" unless every corner is seen
        res["blobs"] = round(res["expected"] * len(det["ids"]) / nmax)
        return _finish(res, gfull, bcfg, sq, short, long_, sq_mm, ratio, x0, y0)
    # local square pitch from centre-to-centre vectors (not blob size: thresholding shrinks blobs). The same-colour
    # neighbours of a solid square sit on its diagonals: d1 = u + v, d2 = u - v, with u, v the board's two local axis
    # vectors (px per square). u = (d1 + d2) / 2, v = (d1 - d2) / 2.
    P = sq[:, :2]
    D = np.sqrt(((P[:, None] - P[None]) ** 2).sum(-1))
    np.fill_diagonal(D, 1e9)
    short, long_ = [], []
    for i in range(len(P)):
        nb = np.argsort(D[i])[:4]
        nb = nb[D[i, nb] < 1.6 * D[i, nb[0]]]
        best = None
        for x in range(len(nb)):
            for y in range(x + 1, len(nb)):
                d1, d2 = P[nb[x]] - P[i], P[nb[y]] - P[i]
                c = abs(np.dot(d1, d2)) / (np.linalg.norm(d1) * np.linalg.norm(d2))
                if c < 0.5 and (best is None or c < best[0]):           # two different diagonals (not opposite)
                    best = (c, d1, d2)
        if best is None:
            continue
        _, d1, d2 = best
        if np.dot(d1, d2) < 0:
            d2 = -d2
        u, v = np.linalg.norm(d1 + d2) / 2, np.linalg.norm(d1 - d2) / 2
        if min(u, v) > 0:
            short.append(min(u, v))
            long_.append(max(u, v))
    if len(short) < 6:
        return res
    short, long_ = np.array(short), np.array(long_)
    return _finish(res, gfull, bcfg, sq, short, long_, sq_mm, ratio, x0, y0)


def _finish(res, g, bcfg, sq, short, long_, sq_mm, ratio, x0, y0):
    q = lambda x, pc: float(np.percentile(x, pc))                        # 5th / 95th: robust to one bad blob
    res.update(n_pitch=len(short),
               k_short=(q(short, 5) / sq_mm, q(short, 50) / sq_mm, q(short, 95) / sq_mm),
               k_long=(q(long_, 5) / sq_mm, q(long_, 95) / sq_mm),
               marker_short_px=(q(short, 5) * ratio, q(short, 50) * ratio, q(short, 95) * ratio),
               centre=(sq[:, :2].mean(0) + (x0, y0)).round().tolist())
    d = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, bcfg["dictionary"])),
                                cc.detector_params())
    cs, ids, _ = d.detectMarkers(g)
    res["decoded"] = 0 if ids is None else len(ids)
    res["decoded_short_px"] = sorted(round(min(np.linalg.norm(q[0][i] - q[0][(i + 1) % 4]) for i in range(4)), 1)
                                     for q in cs) if ids is not None else []
    res["n_markers"] = len(cv2.aruco.CharucoBoard((bcfg["squares_x"], bcfg["squares_y"]), 1, 0.5,
                                                  d.getDictionary()).getIds())
    det = cc.detect(g, cc.make_board(bcfg))
    res["charuco_corners"] = 0 if det is None else len(det["ids"])
    return res


def judge(px, lim):
    tgt = lim["design_px"] * lim["buffer"]
    if px < lim["fail_below_px"]:
        return "FAIL (OpenCV rejects it)"
    if px < lim["design_px"]:
        return "NO (below the 95 % limit)"
    if px < tgt:
        return "OK, buffer < x%.1f" % lim["buffer"]
    return "OK with buffer"


def report(r, lim):
    if "k_short" not in r:
        print(f"board not found ({r['blobs']} square blobs of {r['expected']}): is the 9x12 board in view?")
        return
    full = "whole board" if r["blobs"] >= r["expected"] - 2 else "PART of the board"
    print(f"9x12 board: measured from {r['source']}; {r['blobs']}/{r['expected']} solid squares ({full}), "
          f"centre at px {r['centre']}")
    print(f"  px per mm, short (foreshortened) direction, from square pitch ({r['n_pitch']} squares; 5th / 50th / 95th "
          f"percentile): {r['k_short'][0]:.3f} / {r['k_short'][1]:.3f} / {r['k_short'][2]:.3f}   <- limits decoding")
    print(f"  px per mm, long side: {r['k_long'][0]:.3f} .. {r['k_long'][1]:.3f}")
    m = r["marker_short_px"]
    print(f"  this board's markers, short side (5th / 50th / 95th): {m[0]:.1f} / {m[1]:.1f} / {m[2]:.1f} px; decoded "
          f"{r['decoded']}/{r['n_markers']} markers (their short sides {[round(float(x), 1) for x in r['decoded_short_px'][:12]]} px), "
          f"{r['charuco_corners']} ChArUco corners")
    tgt = lim["design_px"] * lim["buffer"]
    print(f"\n  limits (marker short side): fail < {lim['fail_below_px']:.1f} px, lower limit {lim['design_px']:.0f} px, "
          f"target {tgt:.0f} px (= lower limit x {lim['buffer']} buffer)")
    print(f"  marker size needed in this footprint: >= {tgt / r['k_short'][0]:.0f} mm (target, at its smallest scale), "
          f">= {lim['design_px'] / r['k_short'][0]:.0f} mm (lower limit), >= {lim['fail_below_px'] / r['k_short'][0]:.0f} mm "
          "(fail)")
    print("  presets with their markers in this footprint (valid only inside it; measure again where a bigger board's"
          " far edge will be):")
    for f in sorted((HERE / "boards").glob("charuco_*.json")):
        if f.name.endswith(".measured.json"):
            continue
        c = json.loads(f.read_text())
        lo, md = r["k_short"][0] * c["nominal_marker_mm"], r["k_short"][1] * c["nominal_marker_mm"]   # 5th pct, median
        print(f"    {f.stem:20s} marker {c['nominal_marker_mm']:5.1f} mm: smallest {lo:5.1f} px {judge(lo, lim):34s} "
              f"median {md:5.1f} px {judge(md, lim)}")


def report_sweep(allrows, bcfg, a):
    """allrows: (short px, decoded) of markers fully in view in STILL frames. Bins of 2 px; lower limit = start of the
    first bin from which every bin with >= 30 markers decodes >= 95 %."""
    if not allrows:
        print("no still frame with the board placed (>= 3 markers decoded)")
        return
    s = np.array(allrows, float)
    print(f"\nREAL decode rate per marker (fully in view, board still < {a.still:.0f} px/s), {bcfg['dictionary']}, "
          f"{len(s)} marker observations:")
    bins = []
    for lo in range(int(s[:, 0].min()) // 2 * 2, int(s[:, 0].max()) + 2, 2):
        m = (s[:, 0] >= lo) & (s[:, 0] < lo + 2)
        if m.any():
            bins.append((lo, s[m, 1].mean(), int(m.sum())))
            print(f"  {lo:3d}-{lo + 2:<3d} px: {s[m, 1].mean():6.1%} decoded  ({m.sum()} markers)")
    good = [b for b in bins if b[2] >= 30]
    lim = next((b[0] for k, b in enumerate(good) if all(c[1] >= 0.95 for c in good[k:])), None)
    if lim is None:
        print("no size from which every bin (>= 30 markers) decodes >= 95 %")
        return
    print(f"lower limit (>= 95 % from here up): {lim} px for {bcfg['dictionary']}")
    if bcfg["dictionary"].startswith("DICT_5X5"):
        print(f"  for DICT_4X4: {lim * 6 / 7:.1f} px IF decoding scales with px per cell (4x4 marker = 6 cells, 5x5 = 7): "
              "an assumption, check on the printed 4x4 board")


def per_marker(gray, bcfg, board=None, margin=8):
    """Every marker of the board that lies FULLY inside the image: (id, short side px, decoded?), plus the corner
    positions (for motion). The board's place comes from a homography fitted to the decoded marker corners and ChArUco
    corners (>= 3 markers needed); markers outside the image are not counted. None if the board cannot be placed."""
    board = board or cc.make_board(bcfg)
    det = cv2.aruco.ArucoDetector(board.getDictionary(), cc.detector_params())   # same decoder as the pipeline
    cs, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return None
    obj_all, bids = board.getObjPoints(), [int(i) for i in board.getIds().ravel()]
    idx = {b: k for k, b in enumerate(bids)}
    dec = {int(i): c.reshape(4, 2) for c, i in zip(cs, ids.ravel()) if int(i) in idx}
    if len(dec) < 3:
        return None
    src = np.concatenate([np.asarray(obj_all[idx[i]])[:, :2] for i in dec])
    dst = np.concatenate(list(dec.values()))
    H, _ = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
    if H is None:
        return None
    h, w = gray.shape[:2]
    rows = []
    for b in bids:
        q = cv2.perspectiveTransform(np.asarray(obj_all[idx[b]])[:, :2].reshape(-1, 1, 2).astype(np.float64), H).reshape(4, 2)
        if q[:, 0].min() < margin or q[:, 1].min() < margin or q[:, 0].max() > w - margin or q[:, 1].max() > h - margin:
            continue
        short = min(np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4))
        rows.append((b, float(short), b in dec))
    pts = {i: c.mean(0) for i, c in dec.items()}
    return {"rows": rows, "pts": pts}


def sheet_detect(gray, dic, ids_want):
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dic)), cc.detector_params())
    cs, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for c, i in zip(cs, ids.ravel()) if int(i) in ids_want}


def sheet_layout(dec, side_mm=38.0):
    """Marker corners in sheet mm, from ONE close frame where every marker decoded: the reference marker (lowest id)
    defines the plane (its 4 corners = a side_mm square), the others are mapped through that homography."""
    ref = min(dec)
    sq = np.array([[0, 0], [side_mm, 0], [side_mm, side_mm], [0, side_mm]], float)
    H, _ = cv2.findHomography(dec[ref].astype(float), sq)
    return {i: cv2.perspectiveTransform(c.reshape(-1, 1, 2).astype(float), H).reshape(4, 2) for i, c in dec.items()}


def per_marker_sheet(gray, dic, layout, margin=8):
    """Like per_marker() for a loose sheet of markers with a known layout: needs >= 2 decoded markers."""
    dec = sheet_detect(gray, dic, set(layout))
    if len(dec) < 2:
        return None
    src = np.concatenate([layout[i] for i in dec])
    dst = np.concatenate([dec[i] for i in dec])
    H, _ = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
    if H is None:
        return None
    h, w = gray.shape[:2]
    rows = []
    for i, c in layout.items():
        q = cv2.perspectiveTransform(c.reshape(-1, 1, 2), H).reshape(4, 2)
        if q[:, 0].min() < margin or q[:, 1].min() < margin or q[:, 0].max() > w - margin or q[:, 1].max() > h - margin:
            continue
        rows.append((i, float(min(np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4))), i in dec))
    return {"rows": rows, "pts": {i: c.mean(0) for i, c in dec.items()}}


def guided(cam, bcfg, a):
    """On-screen guided sweep: for each target marker size the window says COME CLOSER / STEP BACK / HOLD STILL and
    collects a.need still frames, then moves to the next size by itself. q = stop, s = skip this size."""
    targets = [48, 42, 36, 32, 28, 24, 20, 17]
    board = cc.make_board(bcfg)
    sheet = None
    if a.sheet:                                  # e.g. DICT_4X4_50:20-25 = loose markers on one sheet
        dic, rng = a.sheet.split(":")
        lo_id, hi_id = (int(x) for x in rng.split("-"))
        sheet = {"dic": dic, "ids": set(range(lo_id, hi_id + 1)), "layout": None}
    n_total = len(sheet["ids"]) if sheet else len(board.getIds())
    out = cc.DATA / "board_scale"
    out.mkdir(parents=True, exist_ok=True)
    csv = out / f"guided_{a.cam}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    frames = csv.with_suffix("")
    frames.mkdir(exist_ok=True)
    f = open(csv, "w")
    f.write("step,target_px,frame,t_s,marker_id,short_px,decoded\n")
    flog = open(csv.with_name(csv.stem + "_log.csv"), "w")             # every frame: what the screen said and why
    flog.write("t_s,step,target_px,size_px,markers_in_view,speed_px_s,message\n")
    last_screen = -9.0
    win = "GUIDED SWEEP  (q = stop, s = skip this step)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1440, 900)
    allrows, prev, n, t0, quit_ = [], None, 0, time.time(), False
    bar = cc.progress(len(targets), "guided")
    if sheet:                                    # step 0: learn the sheet layout (every marker decoded, held still)
        lay, still_n, prevc = [], 0, None
        while len(lay) < 5 and not quit_:
            img = cam.read()
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            dec = sheet_detect(g, sheet["dic"], sheet["ids"])
            ctr = np.mean([c.mean(0) for c in dec.values()], axis=0) if dec else None
            still = ctr is not None and prevc is not None and np.linalg.norm(ctr - prevc) < 3
            prevc = ctr
            if len(dec) == len(sheet["ids"]) and still:
                lay.append(sheet_layout(dec, a.sheet_mm))
            msg = (f"LAYOUT: hold the sheet CLOSE and still, all {len(sheet['ids'])} markers must be read "
                   f"({len(dec)} now, {len(lay)}/5)")
            v = cv2.resize(img, None, fx=0.5, fy=0.5)
            cv2.rectangle(v, (0, 0), (v.shape[1], 110), (0, 0, 0), -1)
            cv2.putText(v, "STEP 0: learn the sheet", (15, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3)
            cv2.putText(v, msg, (15, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            for c in dec.values():
                cv2.polylines(v, [(c / 2).astype(int)], True, (0, 220, 0), 2)
            cv2.imshow(win, v)
            if os.environ.get("BOARD_SCALE_DUMP"):
                cv2.imwrite(os.environ["BOARD_SCALE_DUMP"], v)
            if (cv2.waitKey(1) & 0xFF) == ord("q") or (a.max_s and time.time() - t0 > a.max_s):
                quit_ = True
        if lay:
            sheet["layout"] = {i: np.mean([L[i] for L in lay], axis=0) for i in lay[0]}
            json.dump({str(i): c.tolist() for i, c in sheet["layout"].items()}, open(frames / "sheet_layout_mm.json", "w"))
    for k, tgt in enumerate(targets):
        got = 0
        while got < a.need and not quit_:
            img = cam.read()
            t = time.time() - t0
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            if sheet:
                pm = per_marker_sheet(g, sheet["dic"], sheet["layout"])
                r = {}
                size = None
                if pm is not None and pm["rows"]:
                    size = float(np.median([x[1] for x in pm["rows"]]))
                    r["centre"] = np.mean(list(pm["pts"].values()), axis=0).tolist()
                n_in = len(pm["rows"]) if pm is not None else 0
                pts = pm["pts"] if pm is not None else None
                whole = n_in >= a.min_in_view
                speed = None
                if pts is not None and prev is not None:
                    common = set(pts) & set(prev[1])
                    if common:
                        speed = float(np.median([np.linalg.norm(pts[i] - prev[1][i]) for i in common])) / max(t - prev[0], 1e-3)
                prev = (t, pts) if pts is not None else None
            else:
                r = measure(g, bcfg)
                size = r["marker_short_px"][1] if "k_short" in r else None
                pm = per_marker(g, bcfg, board)                    # independent of measure(): works when it fails
                # in view: markers FULLY inside the picture (board placed from its decoded markers); without >= 3 decoded
                # markers only a whole-board blob count can tell (all 54 then count, at the measured size)
                if pm is not None and pm["rows"]:
                    size = float(np.median([x[1] for x in pm["rows"]]))
                    n_in = len(pm["rows"])
                    if "centre" not in r:
                        r["centre"] = np.mean([x for x in pm["pts"].values()], axis=0).tolist()
                elif size is not None and r["source"].startswith("square blobs") and r["blobs"] >= r["expected"] - 2:
                    n_in = r["n_markers"]
                else:
                    n_in = 0
                whole = n_in >= a.min_in_view
                pts = pm["pts"] if pm is not None else ({"c": np.array(r["centre"])} if size is not None else None)
                speed = None
                if pts is not None and prev is not None:
                    common = set(pts) & set(prev[1])
                    if common:
                        speed = float(np.median([np.linalg.norm(pts[i] - prev[1][i]) for i in common])) / max(t - prev[0], 1e-3)
                prev = (t, pts) if pts is not None else None
            if size is None:
                msg, col = ("SHEET NOT FOUND - hold it facing the camera (>= 2 markers must be read)" if sheet else
                            "BOARD NOT FOUND - hold the whole board facing the camera"), (0, 0, 255)
            elif size > tgt * 1.15:
                msg, col = "STEP BACK  (farther from the camera)", (0, 165, 255)
            elif size < tgt * 0.85:
                msg, col = "COME CLOSER  (towards the camera)", (0, 165, 255)
            elif not whole:
                msg, col = (f"ONLY {n_in} MARKERS FULLY IN VIEW (need {a.min_in_view}) - centre the board in the picture",
                            (0, 0, 255))
            elif speed is None or speed > a.still:
                msg, col = ("HOLD STILL" + ("" if speed is None else f"  (moving {speed:.0f} px/s, need < {a.still:.0f})"),
                            (0, 255, 255))
            else:
                if pm is not None:
                    rows = pm["rows"]
                else:                                   # < 3 decoded: whole board in view, all 54 at this size
                    nd = r["decoded"]
                    rows = [(-1, size, j < nd) for j in range(r["n_markers"])]
                n += 1
                cv2.imwrite(str(frames / f"s{k + 1}_f{n:04d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
                for mid, sp, d in rows:
                    f.write(f"{k + 1},{tgt},{n},{t:.2f},{mid},{sp:.2f},{int(d)}\n")
                    allrows.append((sp, d))
                got += 1
                msg, col = f"GOOD - KEEP HOLDING  {got}/{a.need}", (0, 220, 0)
            v = cv2.resize(img, None, fx=0.5, fy=0.5)
            cv2.rectangle(v, (0, 0), (v.shape[1], 150), (0, 0, 0), -1)
            cv2.putText(v, f"STEP {k + 1}/{len(targets)}: markers {tgt} px", (15, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.3,
                        (255, 255, 255), 3)
            cv2.putText(v, msg, (15, 100), cv2.FONT_HERSHEY_SIMPLEX, 1.05, col, 3)
            cv2.putText(v, f"markers fully in view: {n_in}/{n_total}", (v.shape[1] - 330, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (255, 255, 255), 2)
            # gauge: 10..70 px, target band green, current size white line
            gx0, gx1, gy = 15, v.shape[1] - 15, 128
            px = lambda m: int(gx0 + (min(max(m, 10), 70) - 10) / 60 * (gx1 - gx0))
            cv2.line(v, (gx0, gy), (gx1, gy), (90, 90, 90), 8)
            cv2.line(v, (px(tgt * 0.85), gy), (px(tgt * 1.15), gy), (0, 200, 0), 14)
            if size is not None:
                cv2.line(v, (px(size), gy - 16), (px(size), gy + 16), (255, 255, 255), 4)
                cv2.putText(v, f"now {size:.0f} px", (min(px(size) + 8, gx1 - 140), gy - 4), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 255, 255), 2)
                cx, cy = (int(c / 2) for c in r["centre"])
                cv2.circle(v, (cx, cy), 12, col, 3)
            flog.write(f"{t:.2f},{k + 1},{tgt},{'' if size is None else round(size, 1)},{n_in},"
                       f"{'' if speed is None else round(speed, 1)},{msg.split('  ')[0]}\n")
            if t - last_screen >= 2:
                last_screen = t
                cv2.imwrite(str(frames / f"screen_t{t:06.1f}.jpg"), v)
            cv2.imshow(win, v)
            if os.environ.get("BOARD_SCALE_DUMP"):                 # test: save what the operator sees
                cv2.imwrite(os.environ["BOARD_SCALE_DUMP"], v)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or (a.max_s and time.time() - t0 > a.max_s):
                quit_ = True
            elif key == ord("s"):
                break
        bar.done = k + 1
        bar.set_note(f"step {k + 1}: {got} frames")
        if quit_:
            break
    bar.close()
    f.close()
    flog.close()
    cv2.destroyAllWindows()
    print(f"per-marker samples: {csv}; per-frame log: {csv.stem}_log.csv; frames + screens: {frames}")
    report_sweep(allrows, dict(bcfg, dictionary=sheet["dic"]) if sheet else bcfg, a)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", choices=cc.CAMS)
    ap.add_argument("--image")
    ap.add_argument("--roi", help="x,y,w,h (eye pixels): search the board only there")
    ap.add_argument("--sweep", type=float, default=0, help="seconds of live sampling (move the board near -> far)")
    ap.add_argument("--guided", action="store_true", help="on-screen guided sweep (COME CLOSER / STEP BACK / HOLD)")
    ap.add_argument("--max-s", type=float, default=0, help="guided: stop after this many seconds (0 = no limit)")
    ap.add_argument("--sheet", help="guided with a loose marker sheet instead of a board, e.g. DICT_4X4_50:20-25")
    ap.add_argument("--sheet-mm", type=float, default=38.0, help="marker side on the sheet (layout scale only)")
    ap.add_argument("--preset", help="board preset in boards/ (default charuco_9x12_30mm)")
    ap.add_argument("--min-in-view", type=int, default=None, help="guided: markers fully in the picture to count a frame")
    ap.add_argument("--need", type=int, default=8, help="guided: still frames per step")
    ap.add_argument("--exposure", type=float, default=0, help="manual exposure (camera units, e.g. 140); 0 = auto")
    ap.add_argument("--still", type=float, default=60.0, help="frames where the board moves < this px/s (60 px/s x 14 ms exposure = 0.85 px blur)")
    ap.add_argument("--no-show", dest="show", action="store_false", help="sweep without a window")
    ap.add_argument("--fail-below-px", type=float, default=LIM["fail_below_px"])
    ap.add_argument("--design-px", type=float, default=LIM["design_px"])
    ap.add_argument("--buffer", type=float, default=LIM["buffer"])
    a = ap.parse_args()
    roi = tuple(int(v) for v in a.roi.split(",")) if a.roi else None
    lim = {"fail_below_px": a.fail_below_px, "design_px": a.design_px, "buffer": a.buffer}
    name = a.preset or "charuco_9x12_30mm"
    p = json.loads((HERE / "boards" / f"{name}.json").read_text())
    bcfg = cc.load_board_cfg(require_measured=False)
    if bcfg.get("preset", "charuco_9x12_30mm") != name:
        bcfg = dict(p, square_length_m=p["nominal_square_mm"] / 1000, marker_length_m=p["nominal_marker_mm"] / 1000)
        print(f"board: preset {name} at its printed size ({p['squares_x']}x{p['squares_y']}, {p['dictionary']})")
    if a.min_in_view is None:
        a.min_in_view = 4 if a.sheet else max(6, int(0.4 * len(cc.make_board(bcfg).getIds())))
    if a.image:
        img = cv2.imread(a.image)
        ann = Path(a.image).with_name(Path(a.image).stem + "_scale.jpg")
        report(measure(img, bcfg, roi, ann), lim)
        print(f"  squares used (red circles): {ann}")
        return
    if not a.cam:
        ap.error("--cam or --image")
    cal = cc.load_calib()
    cam = cc.Cam(cal["cameras"][a.cam]["device"], cal["cameras"][a.cam]["stream"])
    if a.exposure:
        # manual exposure (V4L2: auto_exposure 1 = manual, 0 = auto); auto clips the white board (17 % at 255 on
        # 2026-12-04), which washes out single black cells. Set back to auto in `finally`.
        cam.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        cam.cap.set(cv2.CAP_PROP_EXPOSURE, a.exposure)
        print(f"manual exposure {cam.cap.get(cv2.CAP_PROP_EXPOSURE):.0f} (auto again when done)")
    try:
        time.sleep(1.0)
        if a.guided:
            guided(cam, bcfg, a)
            return
        if not a.sweep:
            img = cam.read()
            out = cc.DATA / "board_scale"
            out.mkdir(parents=True, exist_ok=True)
            fn = out / f"{a.cam}_{time.strftime('%H%M%S')}.png"
            cv2.imwrite(str(fn), img)
            print(f"frame: {fn}")
            ann = fn.with_name(fn.stem + "_scale.jpg")
            report(measure(img, bcfg, roi, ann), lim)
            print(f"  squares used (red circles): {ann}")
            return
        bar = cc.progress(int(a.sweep), "sweep")
        out = cc.DATA / "board_scale"
        out.mkdir(parents=True, exist_ok=True)
        csv = out / f"sweep_{a.cam}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        frames = csv.with_suffix("")
        frames.mkdir(exist_ok=True)
        f = open(csv, "w")
        f.write("frame,t_s,speed_px_s,marker_id,short_px,decoded\n")
        board = cc.make_board(bcfg)
        allrows, t0, win, prev, n = [], time.time(), "board_scale sweep (q = stop)", None, 0
        while time.time() - t0 < a.sweep:
            img = cam.read()
            t = time.time() - t0
            n += 1
            cv2.imwrite(str(frames / f"f{n:04d}_t{t:05.1f}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            r = per_marker(g, bcfg, board)
            speed = None
            if r is not None and prev is not None:
                common = set(r["pts"]) & set(prev[1])
                if len(common) >= 3:
                    speed = float(np.median([np.linalg.norm(r["pts"][i] - prev[1][i]) for i in common])) / (t - prev[0])
            prev = (t, r["pts"]) if r is not None else None
            txt, col = "board not found (needs >= 3 markers decoded)", (0, 0, 255)
            if r is not None:
                for mid, sp, d in r["rows"]:
                    f.write(f"{n},{t:.2f},{'' if speed is None else round(speed, 1)},{mid},{sp:.2f},{int(d)}\n")
                    if speed is not None and speed < a.still:
                        allrows.append((sp, d))
                med = np.median([x[1] for x in r["rows"]]) if r["rows"] else 0
                nd = sum(x[2] for x in r["rows"])
                still = speed is not None and speed < a.still
                txt = f"marker ~{med:.0f} px, {nd}/{len(r['rows'])} in view decoded" + ("" if still else "  HOLD STILL")
                col = (0, 200, 0) if still else (0, 165, 255)
            if a.show:
                v = cv2.resize(img, None, fx=0.5, fy=0.5)
                cv2.putText(v, txt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 0), 6)
                cv2.putText(v, txt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.1, col, 2)
                cv2.putText(v, f"{a.sweep - t:.0f} s left", (20, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                cv2.imshow(win, v)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            bar.done = min(int(t), int(a.sweep))
            bar.set_note(f"{len(allrows)} still markers")
        bar.close()
        f.close()
        if a.show:
            cv2.destroyAllWindows()
        print(f"per-marker samples: {csv}; every frame: {frames}")
        report_sweep(allrows, bcfg, a)
    finally:
        if a.exposure:
            cam.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0)
        cam.close()


if __name__ == "__main__":
    main()
