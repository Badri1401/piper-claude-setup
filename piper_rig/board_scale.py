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

Limits (px, short side of a marker, 1920-wide eye): FAIL < 14.4 (OpenCV rejects it outright), lower limit 18 (95 %
decode), target 27 = lower limit x 1.5 buffer, applied to the WORST (5th percentile) marker. Scale accuracy: worst 4 %
in 27 synthetic cases (selftest). See piper_rig/CAMERAS.md, "Board size". Replace 18 by the --sweep result.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import calib_core as cc  # noqa: E402

# Marker short side, px (1920x1200 eye). fail: OpenCV's default minMarkerPerimeterRate 0.03 rejects any marker with a
# perimeter < 0.03 x 1920 = 57.6 px (side 14.4 px), however sharp. design (lower limit): 18 px, where >= 95 % of
# DICT_4X4 markers decode (simulated: blur 1 px, noise, JPEG q80); real external frame 2026-12-04: 0 of 54 decoded at
# <= ~12-16 px. Replace with this camera's --sweep result. target = design x buffer = 27 px at the WORST marker.
LIM = {"fail_below_px": 14.4, "design_px": 18.0, "buffer": 1.5}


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
        res["blobs"] = res["expected"]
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
                                cv2.aruco.DetectorParameters())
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", choices=cc.CAMS)
    ap.add_argument("--image")
    ap.add_argument("--roi", help="x,y,w,h (eye pixels): search the board only there")
    ap.add_argument("--sweep", type=float, default=0, help="seconds of live sampling (move the board near -> far)")
    ap.add_argument("--fail-below-px", type=float, default=LIM["fail_below_px"])
    ap.add_argument("--design-px", type=float, default=LIM["design_px"])
    ap.add_argument("--buffer", type=float, default=LIM["buffer"])
    a = ap.parse_args()
    roi = tuple(int(v) for v in a.roi.split(",")) if a.roi else None
    lim = {"fail_below_px": a.fail_below_px, "design_px": a.design_px, "buffer": a.buffer}
    p = json.loads((HERE / "boards" / "charuco_9x12_30mm.json").read_text())
    bcfg = cc.load_board_cfg(require_measured=False)
    if bcfg.get("preset", "charuco_9x12_30mm") != "charuco_9x12_30mm":
        bcfg = dict(p, square_length_m=p["nominal_square_mm"] / 1000, marker_length_m=p["nominal_marker_mm"] / 1000)
        print("note: the active board is not the 9x12; using the 9x12 preset at its printed size")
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
    try:
        time.sleep(1.0)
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
        samples, t0 = [], time.time()
        while time.time() - t0 < a.sweep:
            r = measure(cam.read(), bcfg, roi)
            if "k_short" in r and r["blobs"] >= r["expected"] - 2:       # whole board in view only
                samples.append((r["marker_short_px"][1], r["decoded"] / r["n_markers"]))
            bar.done = int(time.time() - t0)
            bar.set_note(f"{len(samples)} samples" + (f", last {samples[-1][0]:.1f} px {samples[-1][1]:.0%}" if samples else ""))
            time.sleep(0.3)
        bar.close()
        if not samples:
            print("no frame with the whole 9x12 board in view")
            return
        s = np.array(samples)
        print(f"\nREAL decode rate of the {bcfg['dictionary']} markers vs marker short side ({len(s)} frames):")
        for lo in range(int(s[:, 0].min()) // 2 * 2, int(s[:, 0].max()) + 2, 2):
            m = (s[:, 0] >= lo) & (s[:, 0] < lo + 2)
            if m.any():
                print(f"  {lo:3d}-{lo + 2:<3d} px: {s[m, 1].mean():5.0%} decoded  ({m.sum()} frames)")
        full = s[s[:, 1] >= 0.95, 0]
        if len(full):
            print(f"smallest size with >= 95 % decoded: {full.min():.1f} px  -> use it as --design-px (buffer x{a.buffer} on top)")
    finally:
        cam.close()


if __name__ == "__main__":
    main()
