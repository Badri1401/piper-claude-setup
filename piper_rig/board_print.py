"""Make a print file (PDF, exact millimetres) of a ChArUco board preset, and switch the active board.

  python piper_rig/board_print.py charuco_5x7_110mm            # -> piper_rig/boards/charuco_5x7_110mm_A1.pdf (+ .png)
  python piper_rig/board_print.py charuco_5x7_110mm --use      # make it the active board (piper_rig/board.json)

Why the big board: the external camera is very wide-angle. On the table it saw the 9x12 / 30 mm board only ~150 px wide,
markers ~11 px (about 1.6 px per marker cell): 0 corners, and no detector setting helps (piper_rig/CAMERAS.md).
Simulation (blur + noise + JPEG) of this rig: markers need ~27-30 px; the 5x7 / 110 mm board gives ~46 px there.

The PDF page is the paper size; the board is drawn at its exact size in mm (print at 100 % / "actual size", never
"fit to page"). After printing, measure ALL squares along the short side and the board thickness, then
  python piper_rig/board_check.py --set-measured --squares-mm <mm> --thickness-mm <mm>
"""
import argparse
import json
import shutil
import zlib
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
BOARDS = HERE / "boards"
PAPER_MM = {"A0": (841, 1189), "A1": (594, 841), "A2": (420, 594), "A3": (297, 420), "A4": (210, 297)}


def board_image(cfg, px_per_square):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["dictionary"]))
    b = cv2.aruco.CharucoBoard((cfg["squares_x"], cfg["squares_y"]), cfg["nominal_square_mm"] / 1000,
                               cfg["nominal_marker_mm"] / 1000, d)
    b.setLegacyPattern(bool(cfg.get("legacy_pattern", False)))
    return b.generateImage((cfg["squares_x"] * px_per_square, cfg["squares_y"] * px_per_square), marginSize=0)


def text_image(lines, w_px, h_px):
    img = np.full((h_px, w_px), 255, np.uint8)
    y, step = int(h_px * 0.32), int(h_px * 0.36)
    for ln in lines:
        scale = 1.0
        while cv2.getTextSize(ln, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0] < w_px * 0.95 and scale < 8:
            scale += 0.1
        scale = min(scale, h_px / 70.0)
        cv2.putText(img, ln, (int(w_px * 0.01), y), cv2.FONT_HERSHEY_SIMPLEX, scale, 0, max(2, int(scale * 2)),
                    cv2.LINE_AA)
        y += step
    return img


def write_pdf(path, page_mm, items):
    """Minimal PDF: one page of page_mm (w, h); items = [(gray uint8 image, x_mm, y_mm_from_top, w_mm, h_mm)]."""
    pt = 72 / 25.4
    W, H = page_mm[0] * pt, page_mm[1] * pt
    objs, content = [], []
    for k, (img, x, y, w, h) in enumerate(items):
        data = zlib.compress(np.ascontiguousarray(img).tobytes(), 9)
        objs.append(((f"<< /Type /XObject /Subtype /Image /Width {img.shape[1]} /Height {img.shape[0]} "
                     f"/ColorSpace /DeviceGray /BitsPerComponent 8 /Filter /FlateDecode /Interpolate false "
                     f"/Length {len(data)} >>").encode(), data))
        content.append(f"q {w * pt:.4f} 0 0 {h * pt:.4f} {x * pt:.4f} {H - (y + h) * pt:.4f} cm /Im{k} Do Q")
    cs = "\n".join(content).encode()
    n_img = len(items)
    # object numbers: 1 catalog, 2 pages, 3 page, 4 contents, 5.. images
    xobj = " ".join(f"/Im{k} {5 + k} 0 R" for k in range(n_img))
    body = [b"<< /Type /Catalog /Pages 2 0 R >>",
            b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
            (f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W:.4f} {H:.4f}] /Contents 4 0 R "
             f"/Resources << /XObject << {xobj} >> >> >>").encode(),
            (f"<< /Length {len(cs)} >>").encode() + b"\nstream\n" + cs + b"\nendstream"]
    for d, data in objs:
        body.append(d + b"\nstream\n" + data + b"\nendstream")
    out, offs = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n"), []
    for i, ob in enumerate(body, 1):
        offs.append(len(out))
        out += f"{i} 0 obj\n".encode() + ob + b"\nendobj\n"
    xref = len(out)
    out += f"xref\n0 {len(body) + 1}\n0000000000 65535 f \n".encode()
    out += "".join(f"{o:010d} 00000 n \n" for o in offs).encode()
    out += f"trailer\n<< /Size {len(body) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode()
    Path(path).write_bytes(bytes(out))


def make(name):
    cfg = json.loads((BOARDS / f"{name}.json").read_text())
    pw, ph = PAPER_MM[cfg["paper"]]
    bw, bh = cfg["squares_x"] * cfg["nominal_square_mm"], cfg["squares_y"] * cfg["nominal_square_mm"]
    if bw > pw - 10 or bh > ph - 30:
        raise SystemExit(f"{bw}x{bh} mm board does not fit {cfg['paper']} ({pw}x{ph} mm) with margins")
    px_sq = int(round(cfg["nominal_square_mm"] * 12))             # 12 px/mm = 305 dpi
    img = board_image(cfg, px_sq)
    x0, y0 = (pw - bw) / 2, 10.0
    label_h = min(ph - bh - y0 - 5, 40.0)
    lines = [f"ChArUco {cfg['squares_x']}x{cfg['squares_y']}  square {cfg['nominal_square_mm']} mm  marker "
             f"{cfg['nominal_marker_mm']} mm  {cfg['dictionary']}  legacy={cfg.get('legacy_pattern', False)}  "
             f"({name}, piper_rig/boards)",
             f"PRINT AT 100% / ACTUAL SIZE.  CHECK: {cfg['squares_x']} squares = {bw:.1f} mm.  Mount flat and rigid, matte."]
    lab = text_image(lines, int(bw * 12), int(label_h * 12))
    pdf = BOARDS / f"{name}_{cfg['paper']}.pdf"
    write_pdf(pdf, (pw, ph), [(img, x0, y0, bw, bh), (lab, x0, y0 + bh + 2, bw, label_h)])
    png = BOARDS / f"{name}_board_only_{px_sq}px_per_square.png"
    cv2.imwrite(str(png), img)
    print(f"{pdf}  ({cfg['paper']} {pw}x{ph} mm page, board {bw}x{bh} mm, {px_sq / cfg['nominal_square_mm'] * 25.4:.0f} dpi)")
    v = verify_pdf(pdf, cfg)
    if v is None:
        print("  (pdftoppm not installed: PDF not checked)")
    else:
        ok = v["corners"] == v["of"] and v["square_mm"] is not None and abs(v["square_mm"] - cfg["nominal_square_mm"]) < 0.5
        print(f"  checked by rendering the PDF: {v['corners']}/{v['of']} corners, square "
              f"{v['square_mm'] if v['square_mm'] is None else round(v['square_mm'], 2)} mm (render 0.25 mm/px) "
              f"(nominal {cfg['nominal_square_mm']})  {'PASS' if ok else 'FAIL'}")
        if not ok:
            raise SystemExit(1)
    print(f"{png}  (board only; if a print shop needs an image, scale it so {cfg['squares_x']} squares = {bw:.1f} mm)")
    return pdf


def use(name):
    """Make preset <name> the active board.json. The active board's measurement (ruler, thickness) is kept in
    boards/<its preset>.measured.json and restored when that preset is made active again."""
    dst = HERE / "board.json"
    if dst.exists():
        old = json.loads(dst.read_text())
        if old.get("measured") and old.get("preset"):
            (BOARDS / f"{old['preset']}.measured.json").write_text(json.dumps(old, indent=1) + "\n")
            print(f"kept the measurement of {old['preset']} in boards/{old['preset']}.measured.json")
        elif old.get("measured"):
            (BOARDS / "unnamed.measured.json").write_text(json.dumps(old, indent=1) + "\n")
            print("kept the old (unnamed) measured board in boards/unnamed.measured.json")
    saved = BOARDS / f"{name}.measured.json"
    if saved.exists():
        cfg = json.loads(saved.read_text())
        print(f"restored the earlier measurement of {name} (square {cfg['square_length_m'] * 1000:.3f} mm, "
              f"thickness {cfg.get('thickness_mm')} mm)")
    else:
        cfg = json.loads((BOARDS / f"{name}.json").read_text())
        cfg.update(square_length_m=cfg["nominal_square_mm"] / 1000, marker_length_m=cfg["nominal_marker_mm"] / 1000,
                   measured=False, squares_mm=None, thickness_mm=None)
        print(f"{name}: not measured yet: board_check.py --set-measured --squares-mm <all {cfg['squares_x']} squares> "
              f"--thickness-mm <mm>")
    cfg["preset"] = name
    dst.write_text(json.dumps(cfg, indent=1) + "\n")
    print(f"active board: {name} -> {dst}")
    print("A session keeps its board (sessions/<s>/board.json): use a NEW --session for captures with this board.")


def verify_pdf(pdf, cfg, dpi=100):
    """Render the PDF (pdftoppm) and check it: every corner detected, the square size in mm. None if no pdftoppm."""
    import shutil as _sh
    import subprocess
    import tempfile
    if not _sh.which("pdftoppm"):
        return None
    tmp = Path(tempfile.mkdtemp())
    subprocess.run(["pdftoppm", "-r", str(dpi), "-gray", str(pdf), str(tmp / "p")], check=True)
    img = cv2.imread(str(next(tmp.glob("p*.pgm"))), 0)
    _sh.rmtree(tmp)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["dictionary"]))
    b = cv2.aruco.CharucoBoard((cfg["squares_x"], cfg["squares_y"]), cfg["nominal_square_mm"] / 1000,
                               cfg["nominal_marker_mm"] / 1000, d)
    b.setLegacyPattern(bool(cfg.get("legacy_pattern", False)))
    corners, ids, _, _ = cv2.aruco.CharucoDetector(b).detectBoard(img)
    n = 0 if ids is None else len(ids)
    nmax = (cfg["squares_x"] - 1) * (cfg["squares_y"] - 1)
    sq_mm = None
    if n == nmax:
        p = dict(zip(ids.ravel().tolist(), corners.reshape(-1, 2)))
        nx = cfg["squares_x"] - 1                       # corners per row
        span = np.linalg.norm(p[nx - 1] - p[0]) * 25.4 / dpi
        sq_mm = span / (nx - 1)
    return {"corners": n, "of": nmax, "square_mm": sq_mm}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", help="a preset in piper_rig/boards/<name>.json")
    ap.add_argument("--use", action="store_true", help="make it the active board.json (no print file)")
    a = ap.parse_args()
    use(a.name) if a.use else make(a.name)
