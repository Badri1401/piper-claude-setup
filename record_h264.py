"""Record the cameras' own H.264 streams to disk, NOT decoded on the Jetson (decode later, e.g. on a cloud GPU).

  .venv/bin/python record_h264.py --secs 10                    # three roles from ~/piper_rig_data/calibration.json
  .venv/bin/python record_h264.py                              # until Ctrl-C
  .venv/bin/python record_h264.py --verify runs/rec/<time>     # offline: decode the files with FFmpeg (CPU), count frames

Per camera, in runs/rec/<time>/ (or --out):
  <role>.h264  Annex-B byte stream exactly as the camera sent it (one access unit per V4L2 buffer)
  <role>.csv   frame, wall_time_s (time.time at read), v4l2_ts_ms (driver buffer timestamp), bytes, nal_types
  meta.json    devices, requested and granted format, summary
Later: ffmpeg -framerate 30 -i left_wrist.h264 -c copy left_wrist.mp4   (or decode; use the csv for real timestamps)

Cameras only; no arm is touched. A camera can stream one format at a time: close calibration windows first.
Frames before the camera's first IDR (key) frame cannot be decoded: they are skipped, so every file starts with an
IDR (the camera sends one every 30 frames, so the first second after start is lost). The csv lists only written frames.
The size V4L2 reports can be wrong: the SC233HGS units say 3840x1200 but encode 3840x1080. The summary prints the real
size from the stream's SPS; --verify decodes and prints it too. See piper_rig/CAMERAS.md.
"""
import argparse
import datetime
import glob
import json
import os
import sys
import threading
import time

os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")   # quiet FFmpeg in --verify
import cv2  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "piper_rig"))
from progress import Progress  # noqa: E402
from cam_modes import h264_size  # noqa: E402

CALIB = os.path.expanduser(os.environ.get("PIPER_RIG_CALIB", "~/piper_rig_data/calibration.json"))
ROLES = ("external", "left_wrist", "right_wrist")


def nal_types(buf):
    """NAL unit types in an Annex-B buffer (7 SPS, 8 PPS, 5 IDR, 1 non-IDR slice, 6 SEI, 9 AUD)."""
    out, i, n = [], 0, len(buf)
    while True:
        i = buf.find(b"\x00\x00\x01", i)
        if i < 0 or i + 3 >= n:
            return out
        out.append(buf[i + 3] & 0x1F)
        i += 3


def default_devices(want):
    """role -> (device, UVC mode to ask for). The mode comes from calibration.json stream.request when that stream is the
    wanted size: the SC233HGS units must be asked 3840x1080 to send 3840x1200 (piper_rig/CAMERAS.md)."""
    if os.path.exists(CALIB):
        cams = json.load(open(CALIB)).get("cameras", {})
        devs = {}
        for r in ROLES:
            c = cams.get(r, {})
            if not c.get("device"):
                continue
            st = c.get("stream", {})
            req = tuple(st["request"]) if st.get("request") and (st.get("width"), st.get("height")) == want else want
            devs[r] = (c["device"], req)
        if devs:
            return devs
    return {os.path.basename(d).split("usb-0:")[-1].split(":")[0]: (d, want)
            for d in sorted(glob.glob("/dev/v4l/by-path/*-video-index0"))}


class Rec:
    def __init__(self, role, dev, out, req, fps):
        w, h = req
        self.role, self.dev, self.req = role, dev, req
        self.n, self.bytes, self.skipped, self.idr, self.err, self.real = 0, 0, 0, 0, None, None
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"H264"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)  # hand back the raw buffer, do not decode
        fcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.granted = {"fourcc": "".join(chr((fcc >> 8 * k) & 0xFF) for k in range(4)),
                        "width": int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                        "height": int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                        "fps": self.cap.get(cv2.CAP_PROP_FPS)}
        if not self.cap.isOpened():
            self.err = "cannot open (busy? wrong node?)"
        elif self.granted["fourcc"] != "H264":
            self.err = f"camera/driver gave {self.granted['fourcc']}, not H264"
        elif (self.granted["width"], self.granted["height"]) != (w, h):
            self.err = f"V4L2 set {self.granted['width']}x{self.granted['height']}, not the mode asked {w}x{h}"
        if self.err:
            self.cap.release()
            return
        self.f = open(os.path.join(out, f"{role}.h264"), "wb")
        self.csv = open(os.path.join(out, f"{role}.csv"), "w")
        self.csv.write("frame,wall_time_s,v4l2_ts_ms,bytes,nal_types\n")
        self.stop = threading.Event()
        self.t_first = self.t_last = None
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def loop(self):
        bad = 0
        while not self.stop.is_set():
            ok, fr = self.cap.read()
            t = time.time()
            if not ok or fr is None:
                bad += 1
                if bad > 150:
                    self.err = "no data for ~5 s"
                    return
                continue
            bad = 0
            if not (fr.ndim == 1 or fr.shape[0] == 1):
                self.err = f"driver returned a decoded {fr.shape} frame, not raw H.264"
                return
            b = fr.tobytes()
            nt = nal_types(b)
            if 7 in nt and self.real is None:
                sz = h264_size(b)
                self.real = sz and f"{sz['width']}x{sz['height']}"
            if 5 in nt:
                self.idr += 1
            elif self.idr == 0:          # not decodable without a preceding IDR: do not write it
                self.skipped += 1
                continue
            self.f.write(b)
            self.csv.write(f"{self.n},{t:.6f},{self.cap.get(cv2.CAP_PROP_POS_MSEC):.3f},{len(b)},"
                           f"{' '.join(map(str, nt))}\n")
            self.t_first = self.t_first or t
            self.t_last = t
            self.n += 1
            self.bytes += len(b)

    def fps(self):
        if self.n < 2 or not self.t_last or self.t_last <= self.t_first:
            return 0.0
        return (self.n - 1) / (self.t_last - self.t_first)

    def close(self):
        if self.err and not hasattr(self, "f"):
            return
        self.stop.set()
        self.th.join(timeout=3)
        self.cap.release()
        self.f.close()
        self.csv.close()


def record(a):
    w, h = map(int, a.size.lower().split("x"))
    devs = ({r: (d, (w, h)) for r, d in (x.split("=", 1) for x in a.cam)} if a.cam else default_devices((w, h)))
    out = a.out or os.path.join(HERE, "runs", "rec", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    print(f"recording H.264 {w}x{h} @ {a.fps} from {len(devs)} cameras -> {out}" +
          (f" for {a.secs:.0f} s" if a.secs else " until Ctrl-C"))
    for r, (d, req) in devs.items():
        if req != (w, h):
            print(f"  {r}: asking mode {req[0]}x{req[1]} (this unit sends {w}x{h} in it; calibration.json stream.request)")
    recs = [Rec(r, d, out, req, a.fps) for r, (d, req) in devs.items()]
    for r in recs:
        if r.err:
            print(f"  {r.role}: NOT recording: {r.err}  ({r.dev})")
    prog = Progress(int(a.secs) if a.secs else 0, "rec")
    t0 = time.time()
    try:
        while not a.secs or time.time() - t0 < a.secs:
            time.sleep(1.0)
            el = time.time() - t0
            prog.done = int(el)
            prog.set_note("  ".join(f"{r.role} {r.fps():4.1f}fps {r.bytes / max(el, 1e-3) / 1e6:4.1f}MB/s"
                                    if not r.err else f"{r.role} ERR" for r in recs))
            if all(r.err for r in recs):
                break
    except KeyboardInterrupt:
        pass
    for r in recs:
        r.close()
        if not r.err and r.real and r.real != f"{w}x{h}":
            r.err = f"the stream is {r.real}, not {w}x{h} (run piper_rig/cam_probe.py --assign again)"
    prog.close()
    el = time.time() - t0
    summ = {}
    print("\nsummary")
    for r in recs:
        s = {"device": r.dev, "asked_mode": list(r.req), "granted": r.granted, "error": r.err, "frames": r.n, "fps": round(r.fps(), 2),
             "MB_per_s": round(r.bytes / el / 1e6, 2), "KB_per_frame": round(r.bytes / max(r.n, 1) / 1024, 1),
             "idr_frames": r.idr, "skipped_before_first_idr": r.skipped,
             "real_size_from_sps": r.real}
        summ[r.role] = s
        print(f"  {r.role:11s} " + (f"ERROR {r.err} | " if r.err else "") +
              f"real {r.real or '?'}  {r.n} frames  {s['fps']:5.1f} fps  {s['MB_per_s']:5.2f} MB/s  {s['KB_per_frame']:6.1f} KB/frame  "
              f"IDR {r.idr}, {r.skipped} skipped before the first")
    tot = sum(s["MB_per_s"] for s in summ.values())
    print(f"  total {tot:.2f} MB/s on the shared USB 2.0 link (practical max ~35-40 MB/s)")
    json.dump({"requested": {"codec": "H264", "width": w, "height": h, "fps": a.fps}, "seconds": round(el, 2),
               "cameras": summ, "started": datetime.datetime.fromtimestamp(t0).isoformat()},
              open(os.path.join(out, "meta.json"), "w"), indent=1)
    print(f"files in {out}")
    ok = all(not s["error"] and s["fps"] >= a.min_fps for s in summ.values())
    print("PASS" if ok else f"FAIL: every camera must record without error at >= {a.min_fps} fps")
    return 0 if ok else 1


def verify(folder):
    """Decode each .h264 with OpenCV's FFmpeg on the CPU (offline check only) and compare with the csv."""
    bad = 0
    for path in sorted(glob.glob(os.path.join(folder, "*.h264"))):
        role = os.path.basename(path)[:-5]
        rows = sum(1 for _ in open(path[:-5] + ".csv")) - 1
        cap = cv2.VideoCapture(path, cv2.CAP_FFMPEG)
        n, size = 0, None
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            n, size = n + 1, size or f"{fr.shape[1]}x{fr.shape[0]}"
        cap.release()
        ok = n > 0 and n >= rows - 1   # every written frame decodes (the last may be cut by the stop)
        bad += not ok
        print(f"  {role:11s} decoded {n} frames of {rows} written, real size {size}  {'PASS' if ok else 'FAIL'}")
    return 1 if bad else 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--secs", type=float, default=0, help="stop after this many seconds (default: Ctrl-C)")
    ap.add_argument("--size", default="3840x1200")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--min-fps", type=float, default=29.0, help="PASS limit per camera")
    ap.add_argument("--cam", nargs="*", metavar="ROLE=DEVICE", help="default: the roles in calibration.json")
    ap.add_argument("--out")
    ap.add_argument("--verify", metavar="FOLDER", help="decode a finished recording offline and count frames")
    a = ap.parse_args()
    sys.exit(verify(a.verify) if a.verify else record(a))
