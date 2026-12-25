"""Writer for the exact recorder envelope + CDR layout that fusion/lidar/capture.py parses."""
import struct
import numpy as np
RECORD = struct.Struct("<QqI")
POINT = np.dtype([("xyz", "<f4", (3,)), ("intensity", "<f4"), ("ring", "<u2"), ("time", "<f4")])

def _pad4(b):
    return b + b"\0" * ((-len(b)) % 4)

def cloud_payload(stamp_ns, pts):
    n = len(pts)
    h = b"\x00\x01\x00\x00" + struct.pack("<iI", stamp_ns // 10**9, stamp_ns % 10**9)
    h += struct.pack("<I", 12) + b"livox_frame\0"
    h += struct.pack("<III", 1, n, 6)
    for name, off, kind in ((b"x", 0, 7), (b"y", 4, 7), (b"z", 8, 7), (b"intensity", 12, 7), (b"ring", 16, 4), (b"time", 18, 7)):
        nm = name + b"\0"
        h += struct.pack("<I", len(nm)) + _pad4(nm) + struct.pack("<IB3xI", off, kind, 1)
    h += b"\0" + b"\0" * 3 + struct.pack("<II", 22, 22 * n) + struct.pack("<I", 22 * n)
    assert len(h) == 192, len(h)
    return h + pts.tobytes() + b"\x01"

def imu_payload(stamp_ns, gyro, acc):
    h = b"\x00\x01\x00\x00" + struct.pack("<iI", stamp_ns // 10**9, stamp_ns % 10**9)
    h += struct.pack("<I", 12) + b"livox_frame\0"
    h += struct.pack("<4d", 0, 0, 0, 1) + struct.pack("<9d", *([0.0] * 9))
    h += struct.pack("<3d", *gyro) + struct.pack("<9d", *([0.0] * 9))
    h += struct.pack("<3d", *acc) + struct.pack("<9d", *([0.0] * 9))
    assert len(h) == 324, len(h)
    return h

class Writer:
    def __init__(self, folder):
        import pathlib
        folder = pathlib.Path(folder); folder.mkdir(parents=True, exist_ok=True)
        self.c = (folder / "cloud.cdrbin").open("wb"); self.i = (folder / "imu.cdrbin").open("wb")
    def cloud(self, stamp_ns, xyz, intensity, ring, t_ns):
        p = np.zeros(len(xyz), POINT); p["xyz"] = xyz; p["intensity"] = intensity; p["ring"] = ring; p["time"] = t_ns
        b = cloud_payload(int(stamp_ns), p); self.c.write(RECORD.pack(int(stamp_ns), int(stamp_ns), len(b))); self.c.write(b)
    def imu(self, stamp_ns, gyro, acc):
        b = imu_payload(int(stamp_ns), gyro, acc); self.i.write(RECORD.pack(int(stamp_ns), int(stamp_ns), len(b))); self.i.write(b)
    def close(self):
        self.c.close(); self.i.close()
