"""Which picture size does each camera REALLY send in each advertised mode? Cameras only (no arm). ~2 min.

  python piper_rig/cam_modes.py                              # every /dev/v4l/by-path/*-video-index0
  python piper_rig/cam_modes.py --formats H264 --sizes 3840x1200 /dev/v4l/by-path/<...>-video-index0

Why: the SC233HGS units accept 3840x1200 in the USB (UVC) negotiation, V4L2 then reports 3840x1200, but the stream holds
3840x1080 (H.264 SPS: coded 3840x1088, crop 8 rows). The size V4L2/OpenCV report is NOT evidence. This tool reads the
size from inside the stream: JPEG SOF header (MJPEG), H.264 SPS (with cropping), and for every compressed format also a
real decode of the frames (FFmpeg, CPU, here only for the check). One decoded frame per mode is saved to
~/piper_rig_data/cam_modes/ so the field of view of the modes can be compared (crop or scale?).
See piper_rig/CAMERAS.md.
"""
import argparse
import glob
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")
import cv2  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = Path(os.environ.get("PIPER_RIG_DATA", "~/piper_rig_data")).expanduser() / "cam_modes"


# ------------------------------------------------------------------------------------- size from inside the stream
def jpeg_size(buf):
    """(width, height) from the first SOFn marker of a JPEG, or None."""
    i, n = 2, len(buf)
    if buf[:2] != b"\xff\xd8":
        return None
    while i + 9 < n:
        if buf[i] != 0xFF:
            i += 1
            continue
        m = buf[i + 1]
        if m in (0xD8, 0x01) or 0xD0 <= m <= 0xD7 or m == 0xFF:
            i += 2 if m != 0xFF else 1
            continue
        seg = int.from_bytes(buf[i + 2:i + 4], "big")
        if 0xC0 <= m <= 0xCF and m not in (0xC4, 0xC8, 0xCC):
            return int.from_bytes(buf[i + 7:i + 9], "big"), int.from_bytes(buf[i + 5:i + 7], "big")
        i += 2 + seg
    return None


class _Bits:
    def __init__(self, b):
        self.b, self.p = b, 0

    def u(self, n):
        v = 0
        for _ in range(n):
            v = (v << 1) | ((self.b[self.p >> 3] >> (7 - (self.p & 7))) & 1)
            self.p += 1
        return v

    def ue(self):
        z = 0
        while self.u(1) == 0:
            z += 1
        return (1 << z) - 1 + self.u(z)

    def se(self):
        k = self.ue()
        return (k + 1) // 2 if k & 1 else -(k // 2)


def _rbsp(nal):
    out, zeros = bytearray(), 0
    for x in nal:
        if zeros >= 2 and x == 3:
            zeros = 0
            continue
        out.append(x)
        zeros = zeros + 1 if x == 0 else 0
    return bytes(out)


def h264_sps_size(sps_nal):
    """Picture size from an H.264 SPS NAL (header byte included): dict coded / crop / width / height / profile."""
    r = _Bits(_rbsp(sps_nal[1:]))
    profile = r.u(8)
    r.u(8)
    r.u(8)
    r.ue()
    chroma = 1
    if profile in (100, 110, 122, 244, 44, 83, 86, 118, 128, 138, 139, 134, 135):
        chroma = r.ue()
        if chroma == 3:
            r.u(1)
        r.ue(); r.ue(); r.u(1)
        if r.u(1):                                   # seq_scaling_matrix_present
            for i in range(8 if chroma != 3 else 12):
                if r.u(1):
                    last = nxt = 8
                    for _ in range(16 if i < 6 else 64):
                        if nxt:
                            nxt = (last + r.se() + 256) % 256
                        last = nxt or last
    r.ue()                                           # log2_max_frame_num
    poc = r.ue()
    if poc == 0:
        r.ue()
    elif poc == 1:
        r.u(1); r.se(); r.se()
        for _ in range(r.ue()):
            r.se()
    r.ue(); r.u(1)
    wmb, hmu = r.ue() + 1, r.ue() + 1
    frame_mbs_only = r.u(1)
    if not frame_mbs_only:
        r.u(1)
    r.u(1)
    crop = [0, 0, 0, 0]
    if r.u(1):
        crop = [r.ue() for _ in range(4)]
    cw = 1 if chroma in (0, 3) else 2
    ch = (2 if chroma == 1 else 1) * (2 - frame_mbs_only)
    cw_, ch_ = wmb * 16, hmu * 16 * (2 - frame_mbs_only)
    return {"profile": profile, "coded": (cw_, ch_), "crop_lrtb": crop,
            "width": cw_ - cw * (crop[0] + crop[1]), "height": ch_ - ch * (crop[2] + crop[3])}


def h264_size(buf):
    """Picture size from the first SPS in an Annex-B buffer, or None."""
    i = 0
    while True:
        i = buf.find(b"\x00\x00\x01", i)
        if i < 0 or i + 4 >= len(buf):
            return None
        if buf[i + 3] & 0x1F == 7:
            j = buf.find(b"\x00\x00\x01", i + 3)
            return h264_sps_size(buf[i + 3:j if j > 0 else len(buf)])
        i += 3


# ------------------------------------------------------------------------------------------------------ probing
def probe(dev, fourcc, w, h, secs, tag):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    if not cap.isOpened():
        return {"error": "cannot open"}
    f = int(cap.get(cv2.CAP_PROP_FOURCC))
    res = {"v4l2": "".join(chr((f >> 8 * k) & 0xFF) for k in range(4)) +
           f" {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}"}
    bufs, t_first, t_last, t0 = [], None, None, time.time()
    while time.time() - t0 < secs + 3:
        ok, fr = cap.read()
        if not ok or fr is None:
            if time.time() - t0 > 5 and not bufs:
                break
            continue
        if not (fr.ndim == 1 or fr.shape[0] == 1):
            res["error"] = f"driver decoded the frame itself ({fr.shape})"
            break
        t = time.time()
        t_first, t_last = t_first or t, t
        bufs.append(fr.tobytes())
        if t - t_first >= secs:
            break
    cap.release()
    if not bufs:
        res.setdefault("error", "no frames")
        return res
    if len(bufs) > 1 and t_last > t_first:
        res["fps"] = round((len(bufs) - 1) / (t_last - t_first), 1)
    got = res["v4l2"][:4]
    if got != fourcc:
        res["error"] = f"asked {fourcc}, V4L2 gave {got}"
    hdr = None
    if got == "MJPG":
        s = jpeg_size(bufs[-1])
        hdr = f"{s[0]}x{s[1]} (JPEG SOF)" if s else "no SOF"
    elif got == "H264":
        s = next((x for x in map(h264_size, bufs) if x), None)
        hdr = (f"{s['width']}x{s['height']} (SPS coded {s['coded'][0]}x{s['coded'][1]} crop {s['crop_lrtb']})"
               if s else "no SPS seen")
    res["header"] = hdr
    OUT.mkdir(parents=True, exist_ok=True)
    img = None
    if got == "MJPG":
        import numpy as np
        img = cv2.imdecode(np.frombuffer(bufs[-1], np.uint8), cv2.IMREAD_COLOR)
        n_dec = 1 if img is not None else 0
    else:
        tmp = OUT / f"_probe.{ 'hevc' if got == 'HEVC' else 'h264'}"
        tmp.write_bytes(b"".join(bufs))
        c = cv2.VideoCapture(str(tmp), cv2.CAP_FFMPEG)
        n_dec = 0
        while True:
            ok, fr = c.read()
            if not ok:
                break
            n_dec, img = n_dec + 1, fr
        c.release()
        tmp.unlink()
    res["decoded"] = f"{img.shape[1]}x{img.shape[0]} ({n_dec}/{len(bufs)} frames)" if img is not None else \
        f"nothing decoded (0/{len(bufs)} frames)"
    if img is not None:
        fn = OUT / f"{tag}_{got}_{w}x{h}.jpg"
        cv2.imwrite(str(fn), cv2.resize(img, (1536, round(img.shape[0] * 1536 / img.shape[1]))))
        res["real_h"] = img.shape[0]
        res["real"] = f"{img.shape[1]}x{img.shape[0]}"
    return res


def main():
    sys.path.insert(0, str(HERE.parent))
    from progress import Progress
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--formats", default="MJPG,H264,HEVC")
    ap.add_argument("--sizes", default="3840x1200,3840x1080,3200x1200",
                    help="the sizes the ORB units advertise (lsusb -v: wWidth/wHeight)")
    ap.add_argument("--secs", type=float, default=2.0)
    ap.add_argument("devices", nargs="*")
    a = ap.parse_args()
    devs = a.devices or sorted(glob.glob("/dev/v4l/by-path/*-video-index0"))
    fmts = a.formats.split(",")
    sizes = [tuple(map(int, s.lower().split("x"))) for s in a.sizes.split(",")]
    jobs = [(d, f, s) for d in devs for f in fmts for s in sizes]
    prog = Progress(len(jobs), "cam_modes")
    rows = []
    for d, f, (w, h) in jobs:
        port = d.split("usb-0:")[-1].split(":")[0] if "usb-0:" in d else os.path.basename(d)
        name = open(f"/sys/class/video4linux/{os.path.basename(os.path.realpath(d))}/name").read().strip() \
            if os.path.exists(os.path.realpath(d)) else "?"
        prog.set_note(f"{port} {f} {w}x{h}")
        r = probe(d, f, w, h, a.secs, f"port{port}")
        rows.append((port, name, f, w, h, r))
        prog.step()
    prog.close()
    print(f"\n{'port':5s} {'camera':28s} {'asked':16s} {'V4L2 says':16s} {'real (decoded)':16s} fps   stream header")
    for port, name, f, w, h, r in rows:
        if r.get("error") and "real" not in r:
            print(f"{port:5s} {name[:28]:28s} {f} {w}x{h:<10} ERROR {r['error']}")
            continue
        flag = "" if r.get("real") == f"{w}x{h}" else "   <- NOT what was asked"
        print(f"{port:5s} {name[:28]:28s} {f} {w}x{h:<10} {r.get('v4l2', ''):16s} {r.get('real', '-'):16s} "
              f"{r.get('fps', 0):4.1f}  {r.get('header') or '-'}{flag}" + (f"  [{r['error']}]" if r.get("error") else ""))
    print("\nper camera, tallest real picture:")
    for port in dict.fromkeys(p for p, *_ in rows):
        best = max((r.get("real_h", 0), f, w, h) for p, _, f, w, h, r in rows if p == port)
        print(f"  {port}: {best[0]} rows" + (f" (asked {best[1]} {best[2]}x{best[3]})" if best[0] else " (nothing decoded)"))
    print(f"one decoded frame per mode: {OUT}/")


if __name__ == "__main__":
    main()
