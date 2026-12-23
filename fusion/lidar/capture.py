"""Read only the local G1 capture envelopes and compensate intra-scan motion."""

from pathlib import Path
import struct
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation

RECORD = struct.Struct("<QqI")
GRAV = np.array([0.0, 0.0, 9.80665])
POINT = np.dtype([("xyz", "<f4", (3,)), ("intensity", "<f4"), ("ring", "<u2"), ("time", "<f4")])


def stamps_and_packets(path, cloud, tails):
    """The 20-byte recorder envelope is followed by one little-endian DDS sample."""
    size = path.stat().st_size
    with path.open("rb") as f:
        while f.tell() < size:
            offset = f.tell()
            header = f.read(RECORD.size)
            if len(header) != RECORD.size:
                tails[path.name] = dict(offset=offset, expected_header=20, received_header=len(header))
                break
            _, _, n = RECORD.unpack(header)
            if f.tell() + n > size:
                # A transfer may end part way through the last payload. Do not invent points.
                tails[path.name] = dict(
                    offset=offset, expected_payload=n, received_payload=size - f.tell()
                )
                break
            # Index headers without reading the entire 2 GB scan stream into memory.
            packet = f.read(min(n, 192) if cloud else n)
            if packet[:2] != b"\x00\x01" or packet[16:28] != b"livox_frame\0":
                raise ValueError(f"{path.name} 仅支持小端 livox_frame CDR，字节 {offset}")
            sec, ns = struct.unpack_from("<iI", packet, 4)
            yield offset + RECORD.size, n, sec * 1_000_000_000 + ns, packet
            f.seek(offset + RECORD.size + n)


def cloud_layout(p, n):
    height, width, count = struct.unpack_from("<III", p, 28)
    step, row, total = struct.unpack_from("<III", p, 180)
    if (
        step != 22
        or total != height * row
        or total != height * width * step
        or n < 192 + total
        or count != 6
        or p[176]
    ):
        raise ValueError("点云需要 22 字节的小端 XYZ/intensity/ring/time 布局")
    # Fixed offsets are meaningful only for this firmware's field definitions.
    for j, field, offset, kind in (
        (40, b"x", 0, 7),
        (60, b"y", 4, 7),
        (80, b"z", 8, 7),
        (100, b"intensity", 12, 7),
        (128, b"ring", 16, 4),
        (152, b"time", 18, 7),
    ):
        length = struct.unpack_from("<I", p, j)[0]
        k = j + 4 + ((length + 3) // 4) * 4
        if p[j + 4 : j + 4 + length] != field + b"\0" or struct.unpack_from("<IB3xI", p, k) != (
            offset,
            kind,
            1,
        ):
            raise ValueError(f"雷达字段 {field.decode()} 偏移或类型不一致")
    return height * width


def cloud_index(folder, tails):
    records = stamps_and_packets(Path(folder) / "cloud.cdrbin", True, tails)
    return np.asarray(
        [(stamp, pos + 192, cloud_layout(p, n)) for pos, n, stamp, p in records], dtype="i8"
    )


def imu_samples(folder, tails):
    stamps = []
    samples = []
    for pos, n, stamp, p in stamps_and_packets(Path(folder) / "imu.cdrbin", False, tails):
        if n != 324:
            raise ValueError(f"IMU 消息应为 324 字节，实际为 {n}，字节 {pos}")
        stamps.append(stamp)
        samples.append(struct.unpack_from("<3d", p, 132) + struct.unpack_from("<3d", p, 228))
    return np.asarray(stamps, dtype="i8"), np.asarray(samples, dtype="f8")


def align_up(up):
    z = up / np.linalg.norm(up)
    x = np.cross([0, 1, 0], z)
    x /= np.linalg.norm(x)
    return np.array([x, np.cross(z, x), z])


def sampling(t):
    gaps = np.diff(t)
    return dict(
        count=len(t),
        duration_s=float(t[-1] - t[0]),
        median_dt_ms=float(np.median(gaps) * 1e3),
        max_dt_ms=float(np.max(gaps) * 1e3),
        gaps_over_1_5_median=int(np.sum(gaps > 1.5 * np.median(gaps))),
    )


class Flight:
    def __init__(self, folder, stationary_s, imu_delay_ms):
        tails = {}
        self.index = cloud_index(folder, tails)
        ns, imu = imu_samples(folder, tails)
        if len(self.index) < 2 or len(ns) < 2:
            raise ValueError("扫描与 IMU 必须各有多个完整记录")
        if np.any(np.diff(ns) <= 0) or np.any(np.diff(self.index[:, 0]) <= 0):
            raise ValueError("扫描与 IMU 各自的消息头时间必须单调递增")
        self.t0 = int(self.index[0, 0])
        self.ts = (self.index[:, 0] - self.t0) * 1e-9
        self.centers = self.ts + 0.05
        self.stationary_s = stationary_s
        t = (ns - self.t0) * 1e-9 - imu_delay_ms * 0.001
        stationary = (t >= 0) & (t < stationary_s)
        if stationary.sum() < 2 or stationary_s >= self.ts[-1]:
            raise ValueError("静止窗口需包含 IMU 样本，且在移动扫描结束前结束")
        if t[0] > stationary_s or t[-1] < self.centers[-1]:
            raise ValueError("IMU 时间没有覆盖移动扫描段，请查帧时间及偏移")
        gyro = imu[:, :3]
        acc = imu[:, 3:]
        self.bias = gyro[stationary].mean(0)
        initial = acc[stationary].mean(0)
        self.first_R = align_up(initial)
        self.info = dict(
            truncated_tail=tails,
            cloud=sampling(self.ts),
            imu=sampling(t),
            header0_ns=self.t0,
            raw_points=int(self.index[:, 2].sum()),
            stationary_imu_count=int(stationary.sum()),
            imu_start_rel_s=float(t[0]),
            imu_stop_rel_s=float(t[-1]),
            stationary_gyro_bias_rad_s=self.bias.tolist(),
            stationary_acc_mean_g=initial.tolist(),
            stationary_gyro_std_rad_s=gyro[stationary].std(0).tolist(),
            stationary_acc_std_g=acc[stationary].std(0).tolist(),
        )
        dr = Rotation.from_rotvec(
            np.diff(t)[:, None] * (0.5 * (gyro[:-1] + gyro[1:]) - self.bias)
        ).as_matrix()
        r = np.zeros((len(t), 3, 3))
        r[0] = self.first_R
        for i in range(1, len(t)):
            r[i] = r[i - 1] @ dr[i - 1]
        self.rt = t
        self.rr = r
        a = np.einsum("nij,nj->ni", r, acc) * (9.80665 / np.linalg.norm(initial))
        v = cumulative_trapezoid(a, t, axis=0, initial=0)
        p = cumulative_trapezoid(v, t, axis=0, initial=0)
        self.tr = CubicHermiteSpline(t, p, v)
        self.rot = self.at(self.centers)
        self.vel = self.tr(self.centers, 1)
        self.loc = self.tr(self.centers)
        self.cloud = (Path(folder) / "cloud.cdrbin").open("rb")

    def close(self):
        self.cloud.close()

    def at(self, t):
        j = np.searchsorted(self.rt, t).clip(1, len(self.rt) - 1)
        v = np.clip((t - self.rt[j - 1]) / (self.rt[j] - self.rt[j - 1]), 0, 1)
        return self.rr[j - 1] + v[..., None, None] * (self.rr[j] - self.rr[j - 1])

    def frame(self, i):
        _, start, n = self.index[i]
        self.cloud.seek(int(start))
        return np.frombuffer(self.cloud.read(int(n) * POINT.itemsize), dtype=POINT, count=int(n))

    def preintegrate(self, i, j, R):
        dt = self.centers[j] - self.centers[i]
        F = R @ self.rot[i].T
        dr = F @ self.rot[j]
        dv = F @ (self.vel[j] - self.vel[i]) - GRAV * dt
        dp = F @ (self.loc[j] - self.loc[i] - self.vel[i] * dt) - GRAV * (dt * dt * 0.5)
        return dr, dv, dp

    def compensate(self, i, packet, R):
        tau = packet["time"].astype("d") * 1e-9 - 0.05
        t = self.centers[i] + tau
        F = self.rot[i].T
        rel = F @ self.at(t)
        shift = (self.tr(t) - self.loc[i] - tau[:, None] * self.vel[i]) @ F.T
        shift -= (0.5 * tau**2)[:, None] * (R.T @ GRAV)
        return np.einsum("nij,nj->ni", rel, packet["xyz"]) + shift, tau
