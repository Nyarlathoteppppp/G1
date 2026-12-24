"""Read-only survey of the robot's DDS interfaces, printed as a Markdown report.

    python -I -m realtime.g1_adapter.probe --iface eth0 --seconds 30 --out probe.md

Creates readers only, no writer and no RPC. A topic is subscribed only after discovery has shown that the robot
publishes it with the expected type.
"""
from __future__ import annotations

import argparse
import threading
import time
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import dds
from . import messages as M
from .dds_source import SourceConfig

NOMINAL_ACCEL_G = np.array([-0.051, 0.0, -0.999])      # standing still, upside-down sensor, official URDF


def _type(name: str) -> str:
    return name.replace("::", ".")


@dataclass
class Endpoint:
    topic: str
    type_name: str
    reliability: str
    durability: str
    history: str


def discover(participant: dds.Participant, seconds: float) -> list[Endpoint]:
    """Writers of other participants, from the DDS built-in topics."""
    from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication

    reader = BuiltinDataReader(participant.dp, BuiltinTopicDcpsPublication)
    found, end = {}, time.monotonic() + seconds
    while time.monotonic() < end:
        for s in reader.take(N=100):
            if not hasattr(s, "topic_name") or s.participant_key == participant.dp.guid:
                continue
            qos = [str(p).removeprefix("Policy.") for p in s.qos]
            pick = [next((q.split(".")[1].split("(")[0] for q in qos if q.startswith(k + ".")), "?") for k in ("Reliability", "Durability", "History")]
            found[str(s.key)] = Endpoint(s.topic_name, _type(s.type_name), *pick)
        time.sleep(0.05)
    return sorted(found.values(), key=lambda e: e.topic)


@dataclass
class Recording:
    """Everything needed for the statistics of one topic; payloads are decoded once and not kept."""
    arrival: list = field(default_factory=list)
    stamp: list = field(default_factory=list)
    stamp_arrival: list = field(default_factory=list)       # arrival of the messages in `stamp`, bad ones are missing
    size: int = 0
    bad: int = 0
    error: str = ""
    values: dict = field(default_factory=lambda: defaultdict(list))


class Survey:
    def __init__(self):
        self.data: dict[str, Recording] = defaultdict(Recording)

    def handler(self, topic: str):
        rec, decode = self.data[topic], {dds.IMU: self._imu, dds.CLOUD: self._cloud, dds.LOW_STATE: self._low, "rt/lowstate": self._low,
                                         dds.SPORT_STATE: self._sport, dds.BATTERY: self._battery}[topic]

        def on(data: bytes, arrival: float) -> None:
            rec.arrival.append(arrival)
            rec.size += len(data)
            try:
                decode(rec, data)
                if len(rec.stamp) > len(rec.stamp_arrival):
                    rec.stamp_arrival.append(arrival)
            except M.BadMessage as e:
                rec.bad += 1
                rec.error = str(e)
        return on

    @staticmethod
    def _imu(r: Recording, data: bytes) -> None:
        stamp, v, frame = M.decode_imu(data, 1.0)
        r.stamp.append(stamp)
        r.values["v"].append(v)
        r.values["frame"] = [frame]

    @staticmethod
    def _cloud(r: Recording, data: bytes) -> None:
        c = M.Cdr(data)
        c.stamp(), c.get("I", 2)
        fields = [(c.text(), c.get("I"), c.get("B"), c.get("I")) for _ in range(min(c.get("I"), 64))]
        c.get("B")
        r.values["fields"], r.values["step"] = [fields], [c.get("I")]
        cloud = M.decode_cloud(data)
        r.stamp.append(cloud.t0)
        r.values["frame"] = [cloud.frame_id]
        distance = np.linalg.norm(cloud.xyz, axis=1)
        r.values["scan"].append((cloud.t_end - cloud.t0, cloud.total, cloud.dropped, float(np.mean(distance < 0.3)), float(cloud.xyz[:, 2].mean())))

    @staticmethod
    def _low(r: Recording, data: bytes) -> None:
        s = M.decode_low_state(data)
        r.stamp.append(s.tick * 1e-3)
        r.values["mode_machine"] = [s.mode_machine]
        r.values["q"].append(s.q)
        r.values["errors"] = [s.motor_errors]
        r.values["accel"].append(s.accel)
        r.values["remote"].append(any(s.remote))

    @staticmethod
    def _sport(r: Recording, data: bytes) -> None:
        s = M.decode_sport_state(data)
        r.values["fsm"].append((s.fsm_id, s.fsm_mode))

    @staticmethod
    def _battery(r: Recording, data: bytes) -> None:
        r.values["soc"].append(M.decode_battery(data))


def timing(r: Recording) -> dict:
    """Rate, jitter, gaps and the lag arrival - stamp. Lag is relative, the sensor clock is arbitrary."""
    a = np.array(r.arrival)
    if len(a) < 3:
        return {}
    dt = np.diff(a)
    out = {"n": len(a), "rate": (len(a) - 1) / (a[-1] - a[0]), "kbyte_s": r.size / (a[-1] - a[0]) / 1e3,
           "dt": np.percentile(dt, [50, 95, 99, 100]) * 1e3}
    s, sa = np.array(r.stamp), np.array(r.stamp_arrival)
    if len(s) >= 3:
        ds = np.diff(s)
        period = np.median(ds)
        out["stamp_period"] = period * 1e3
        out["backwards"] = int((ds < 0).sum())
        out["lost"] = int(np.maximum(0, np.round(ds[(ds > 0) & (ds < 5)] / period) - 1).sum()) if period > 0 else 0
        lag = sa - s
        out["lag"] = np.percentile(lag - lag.min(), [50, 95, 99, 100]) * 1e3
        out["offset"] = float(lag.min())
        k, span = len(sa) // 3, sa[-1] - sa[0]      # shortest lag of the first and the last third, queueing cancels
        out["drift_ppm"] = float((lag[-k:].min() - lag[:k].min()) / (span * 2 / 3) * 1e6) if span > 10 else None
    return out


def report(found: list[Endpoint], survey: Survey, seconds: float, version: str, domain: int, iface: str) -> str:
    fmt = lambda v: " / ".join(f"{x:.2f}" for x in v)
    o = ["# G1 接口核实报告", "", f"- 时间：{time.strftime('%Y-%m-%d %H:%M:%S')}；cyclonedds {version}；domain {domain}；网卡 {iface}；测量 {seconds:.0f} s",
         "- 本工具只创建订阅端，没有发布任何话题，也没有调用 RPC。", ""]
    if domain != 0:
        o += ["**注意：domain 不是 0，这是仿真或测试环境，不是真机数据。**", ""]
    expected = {k: _type(v.__idl_typename__) for k, v in dds.types().items()}
    o += ["## 1. 发现的发布端", "", "| 话题 | 类型 | Reliability | Durability | History | 与适配层订阅端匹配 |", "| --- | --- | --- | --- | --- | --- |"]
    for e in found:
        want = expected.get(e.topic)
        # A best-effort, volatile reader matches every offered reliability and durability, only the type can differ.
        ok = "未使用" if want is None else "是" if want == e.type_name else f"否，期望 {want}"
        o.append(f"| `{e.topic}` | {e.type_name} | {e.reliability} | {e.durability} | {e.history} | {ok} |")
    names = {e.topic for e in found}
    missing = [t for t in (dds.IMU, dds.CLOUD, dds.LOW_STATE, dds.SPORT_STATE, dds.BATTERY) if t not in names]
    o += ["", f"缺少的话题：{', '.join(f'`{t}`' for t in missing) if missing else '无'}", "", "## 2. 频率与时间戳", "",
          "到达间隔与滞后为 P50 / P95 / P99 / 最大，单位 ms。滞后 = 到达时间 − 时间戳，减去其最小值。", "",
          "| 话题 | 条数 | Hz | kB/s | 到达间隔 | 时间戳周期 ms | 丢失 | 倒退 | 滞后 | 坏消息 |", "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    stats = {k: timing(r) for k, r in survey.data.items()}
    for k, t in stats.items():
        r = survey.data[k]
        if not t:
            o.append(f"| `{k}` | {len(r.arrival)} | — | — | — | — | — | — | — | {r.bad} {r.error} |")
            continue
        extra = (f"{t['stamp_period']:.2f} | {t['lost']} | {t['backwards']} | {fmt(t['lag'])}" if "lag" in t else "无时间戳 | — | — | —")
        o.append(f"| `{k}` | {t['n']} | {t['rate']:.2f} | {t['kbyte_s']:.0f} | {fmt(t['dt'])} | {extra} | {r.bad} {r.error} |")
    o += ["", "## 3. 时钟", ""]
    host = time.time() - time.monotonic()
    for k in (dds.IMU, dds.CLOUD):
        t = stats.get(k)
        if t and "offset" in t:
            delta = t["offset"] + host
            o.append(f"- `{k}`：时间戳比本机系统时间早 {delta:.4f} s（含最短传输延迟"
                     f"{'和一帧累积时间' if k == dds.CLOUD else ''}）；{'与系统时间同源或已同步' if abs(delta) < 0.5 else '不是本机系统时间'}"
                     f"；相对漂移 {'样本太短' if t['drift_ppm'] is None else format(t['drift_ppm'], '.0f') + ' ppm'}")
    i, c = survey.data.get(dds.IMU), survey.data.get(dds.CLOUD)
    if i and c and len(i.stamp) > 10 and c.values.get("scan"):
        spans = np.array([s[0] for s in c.values["scan"]])
        skew = (np.array(c.stamp_arrival) - np.array(c.stamp) - spans).min() - (np.array(i.stamp_arrival) - np.array(i.stamp)).min()
        o.append(f"- 雷达与 IMU 的最短滞后之差：{skew * 1e3:.1f} ms → {'可视为同一时钟' if abs(skew) < SourceConfig.max_stream_skew else '**不是同一时钟，适配层会拒绝运动**'}")
    o += ["", "## 4. 内容", ""]
    if c and c.values.get("fields"):
        s = np.array(c.values["scan"])
        o.append(f"- 点云：frame `{c.values['frame'][0]}`，point_step {c.values['step'][0]}，字段 "
                 + ", ".join(f"{n}@{off} 类型{k}×{cnt}" for n, off, k, cnt in c.values["fields"][0]))
        o.append(f"- 每帧 {np.median(s[:, 1]):.0f} 点，剔除 {100 * s[:, 2].sum() / s[:, 1].sum():.2f}%，时长 {np.median(s[:, 0]) * 1e3:.1f} ms，"
                 f"0.3 m 以内的点 {100 * s[:, 3].mean():.2f}%（自身遮挡参考）")
    if i and i.values.get("v"):
        v = np.array(i.values["v"])
        a, still = v[:, 3:].mean(0), v[:, :3].std(0).max() < 0.02
        norm = np.linalg.norm(a)
        unit = "g" if 0.8 < norm < 1.2 else "m/s²，**与假设不符**" if 8 < norm < 12 else "**无法判断**"
        angle = np.degrees(np.arccos(np.clip(a @ NOMINAL_ACCEL_G / norm, -1, 1)))
        o.append(f"- 雷达 IMU：平均加速度 {np.round(a, 3).tolist()}，模长 {norm:.3f} → 单位 {unit}；与倒装名义方向相差 {angle:.1f}°"
                 f"（{'静止' if still else '机器人在动，角度仅供参考'}）；陀螺均值 {np.round(v[:, :3].mean(0), 4).tolist()} rad/s")
    for k in (dds.LOW_STATE, "rt/lowstate"):
        r = survey.data.get(k)
        if r and r.values.get("q"):
            q = np.array(r.values["q"])
            used = np.flatnonzero(np.abs(q).max(0) > 0)
            o.append(f"- `{k}`：mode_machine = {r.values['mode_machine'][0]}；29 个关节中 {len(used)} 个读数非零；motorstate 非零的关节 {r.values['errors'][0]}；"
                     f"骨盆 IMU 加速度模长 {np.linalg.norm(np.mean(r.values['accel'], 0)):.2f}；遥控器在线比例 {100 * np.mean(r.values['remote']):.0f}%")
    r = survey.data.get(dds.SPORT_STATE)
    if r and r.values.get("fsm"):
        o.append(f"- fsm_id / fsm_mode 出现过：{sorted(set(r.values['fsm']))}")
    r = survey.data.get(dds.BATTERY)
    if r and r.values.get("soc"):
        o.append(f"- 电量 {r.values['soc'][-1]:.0f}%")
    o += ["", "## 5. 本工具不能回答的问题", "",
          "duration 到期后的行为、遥控器与 SDK 的优先级、L2+B 的反应时间、速度上下限都会让机器人动或失去支撑，按 `docs/realtime/g1-adapter.md` 第 7 节在授权后人工测试。", ""]
    return "\n".join(o)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--domain", type=int, default=0)
    p.add_argument("--iface", default="eth0")
    p.add_argument("--mock", action="store_true", help="domain 1 on lo unless --domain is given")
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--discovery", type=float, default=3.0)
    p.add_argument("--out", type=Path)
    a = p.parse_args(argv)
    if a.mock:
        a.domain, a.iface = a.domain or 1, "lo"
    participant = dds.Participant(a.domain, a.iface)
    found = discover(participant, a.discovery)
    survey, types = Survey(), dds.types()
    wanted = {dds.IMU: 64, dds.CLOUD: 4, dds.LOW_STATE: 16, "rt/lowstate": 64, dds.SPORT_STATE: 16, dds.BATTERY: 4}
    readers = [dds.RawReader(participant, t, survey.handler(t), depth) for t, depth in wanted.items()
               if any(e.topic == t and e.type_name == _type(types[t].__idl_typename__) for e in found)]
    for r in readers:
        r.start()
    threading.Event().wait(a.seconds)
    for r in readers:
        r.close()
    text = report(found, survey, a.seconds, participant.version, a.domain, a.iface)
    if a.out:
        a.out.write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
