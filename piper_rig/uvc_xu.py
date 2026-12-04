"""READ-ONLY dump of the vendor extension unit of the ORB cameras (every selector: length, info, cur/def/min/max/res).

  python piper_rig/uvc_xu.py                    # every /dev/v4l/by-path/*-video-index0
  python piper_rig/uvc_xu.py /dev/video0

The units carry an extension unit (unit 10) with the GUID of the standard UVC 1.1 H.264 XU
(A29E7641-DE04-47E3-8B2B-F4341AFF003B), but its controls are NOT that standard: selector 1 is 4 bytes (the standard
VIDEO_CONFIG_PROBE is 46), 9 selectors on the SC233HGS units, 11 on the ar0234, some 60-byte command buffers ("RC",
"IM" headers). Undocumented: this tool never writes to them. Measured 2026-12-04, see piper_rig/CAMERAS.md.
The 1200-row picture of the SC233HGS units does not need this: ask UVC mode 3840x1080 (cam_probe.py --assign).
Linux ioctl UVCIOC_CTRL_QUERY (uvcvideo); the user must be in group video.
"""
import ctypes
import fcntl
import glob
import os
import struct
import sys

UNIT = 10
GET_CUR, GET_MIN, GET_MAX, GET_RES, GET_LEN, GET_INFO, GET_DEF = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87


class XuQuery(ctypes.Structure):          # struct uvc_xu_control_query, linux/uvcvideo.h
    _fields_ = [("unit", ctypes.c_uint8), ("selector", ctypes.c_uint8), ("query", ctypes.c_uint8),
                ("size", ctypes.c_uint16), ("data", ctypes.POINTER(ctypes.c_uint8))]


def _iowr(typ, nr, size):
    return (3 << 30) | (size << 16) | (ord(typ) << 8) | nr


UVCIOC_CTRL_QUERY = _iowr("u", 0x21, ctypes.sizeof(XuQuery))


def xu_get(fd, selector, query, size, unit=UNIT):
    """One GET request (query must be a GET_*: this module never sends SET_CUR)."""
    assert query & 0x80, "read-only tool: GET requests only"
    buf = (ctypes.c_uint8 * max(size, 1))()
    q = XuQuery(unit, selector, query, size, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)))
    fcntl.ioctl(fd, UVCIOC_CTRL_QUERY, q)
    return bytes(buf[:size])


def dump(dev):
    name = open(f"/sys/class/video4linux/{os.path.basename(os.path.realpath(dev))}/name").read().strip()
    print(f"\n{dev} -> {os.path.realpath(dev)}  {name}")
    fd = os.open(dev, os.O_RDWR)
    try:
        for sel in range(1, 17):
            try:
                n = struct.unpack("<H", xu_get(fd, sel, GET_LEN, 2))[0]
            except OSError as e:
                print(f"  sel {sel:2d}: no control ({e.strerror})")
                continue
            parts = []
            for q, nm in ((GET_INFO, "info"), (GET_CUR, "cur"), (GET_DEF, "def"), (GET_MIN, "min"), (GET_MAX, "max"),
                          (GET_RES, "res")):
                try:
                    parts.append(f"{nm} {xu_get(fd, sel, q, 1 if q == GET_INFO else n).hex()}")
                except OSError as e:
                    parts.append(f"{nm} err{e.errno}")
            print(f"  sel {sel:2d}: len {n:3d} | " + " | ".join(parts))
    finally:
        os.close(fd)


if __name__ == "__main__":
    for d in sys.argv[1:] or sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
        dump(d)
