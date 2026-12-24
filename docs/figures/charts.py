"""Draws the charts and the overview of the README as SVG, in Chinese and English, for light and dark pages.

    python docs/figures/charts.py            # writes docs/images/realtime/*.svg

Only the standard library is needed. The numbers come from docs/figures/data/*.csv, whose first lines name the source.
"""
from __future__ import annotations

import csv
from html import escape
from pathlib import Path

HERE = Path(__file__).parent
OUT = HERE.parent / "images" / "realtime"
FONT = "-apple-system,BlinkMacSystemFont,'Segoe UI','Noto Sans','PingFang SC','Hiragino Sans GB','Microsoft YaHei','Noto Sans CJK SC',Helvetica,Arial,sans-serif"
THEMES = {
    "light": dict(ink="#1f2328", soft="#59636e", grid="#e3e8ed", axis="#c4ccd4", rest="#7d8894", accent="#00907f", wash="#e3f3f0", camera="#cf5c17", warm="#fbeee5", page="#ffffff", panel="#f6f8fa"),
    "dark": dict(ink="#f0f6fc", soft="#9198a1", grid="#262c36", axis="#3d444d", rest="#656c76", accent="#2bb5a3", wash="#12302f", camera="#e07a3c", warm="#33231a", page="#0d1117", panel="#151b23"),
}


class Svg:
    def __init__(self, width: int, height: int, title: str, theme: dict, top: int = 0):
        self.w, self.h, self.title, self.c, self.top, self.items = width, height, title, theme, top, []

    def add(self, tag: str, text: str | None = None, **a) -> None:
        keys = " ".join(f'{k.rstrip("_").replace("_", "-")}="{escape(str(v))}"' for k, v in a.items() if v is not None)
        self.items.append(f"<{tag} {keys}/>" if text is None else f"<{tag} {keys}>{escape(text)}</{tag}>")

    def text(self, x: float, y: float, s: str, size: float = 14, color: str = "ink", anchor: str = "start", weight: int | None = None, figures: bool = False) -> None:
        self.add("text", s, x=round(x, 1), y=round(y, 1), font_size=size, fill=self.c[color], text_anchor=None if anchor == "start" else anchor, font_weight=weight,
                 style="font-variant-numeric:tabular-nums" if figures else None)

    def line(self, x0: float, y0: float, x1: float, y1: float, color: str = "grid", width: float = 1, dash: str | None = None, arrow: bool = False) -> None:
        self.add("line", x1=round(x0, 1), y1=round(y0, 1), x2=round(x1, 1), y2=round(y1, 1), stroke=self.c[color], stroke_width=width, stroke_dasharray=dash, stroke_linecap="butt" if arrow else "round",
                 marker_end=f"url(#{color})" if arrow else None)

    def path(self, d: str, color: str, width: float = 1.5, dash: str | None = None, arrow: bool = False) -> None:
        self.add("path", d=d, fill="none", stroke=self.c[color], stroke_width=width, stroke_dasharray=dash, stroke_linejoin="round", marker_end=f"url(#{color})" if arrow else None)

    def dot(self, x: float, y: float, color: str, r: float = 6) -> None:
        self.add("circle", cx=round(x, 1), cy=round(y, 1), r=r, fill=self.c[color], stroke=self.c["page"], stroke_width=2)

    def box(self, x: float, y: float, w: float, h: float, fill: str, stroke: str | None = None, r: float = 6, dash: str | None = None, width: float = 1) -> None:
        self.add("rect", x=x, y=y, width=w, height=h, rx=r, fill=self.c.get(fill, fill), stroke=None if stroke is None else self.c[stroke], stroke_width=None if stroke is None else width, stroke_dasharray=dash)

    def write(self, path: Path) -> None:
        heads = "".join(f'<marker id="{k}" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto"><path d="M0.5 0.8 7 4 0.5 7.2z" fill="{self.c[k]}"/></marker>' for k in ("soft", "accent", "camera"))
        path.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-2 {self.top} {self.w + 4} {self.h - self.top}" width="{self.w + 4}" height="{self.h - self.top}" role="img" aria-label="{escape(self.title)}" font-family="{FONT}">'
                        f"<title>{escape(self.title)}</title><defs>{heads}</defs>\n" + "\n".join(self.items) + "\n</svg>\n", encoding="utf-8")


def table(name: str) -> list[dict]:
    with open(HERE / "data" / f"{name}.csv", encoding="utf-8") as f:
        return list(csv.DictReader(line for line in f if not line.startswith("#")))


def dropout(c: dict, zh: bool) -> Svg:
    """Before and after for every length of the hole."""
    rows = table("dropout")
    s = Svg(840, 252, "传感器断流后恢复定位的次数，早先的版本与现在" if zh else "Positions recovered after a sensor dropout, by an earlier version and now", c)
    x0, x1, y0, step = 150, 760, 62, 40
    x = lambda v: x0 + (x1 - x0) * v / 68
    s.dot(x0 + 6, 20, "rest"); s.text(x0 + 20, 25, "早先的版本" if zh else "Earlier version", color="soft")
    k = x0 + (120 if zh else 140)
    s.dot(k, 20, "accent"); s.text(k + 14, 25, "现在" if zh else "Now", color="soft")
    for v in (0, 20, 40, 60, 68):
        s.line(x(v), y0 - 18, x(v), y0 + 3 * step + 18, "axis" if v == 0 else "grid")
        s.text(x(v), y0 + 3 * step + 38, str(v), 13, "soft", "middle", figures=True)
    s.text(x1, y0 + 3 * step + 60, "恢复定位的次数，共 68 次" if zh else "Positions recovered, out of 68", 13, "soft", "end")
    for i, r in enumerate(rows):
        y, a, b = y0 + i * step, int(r["recovered_before"]), int(r["recovered_now"])
        s.text(x0 - 16, y + 5, f"断 {r['hole_s']} 秒" if zh else f"{r['hole_s']} s without data", anchor="end")
        s.line(x(a), y, x(b), y, "axis", 2)
        s.dot(x(a), y, "rest"); s.dot(x(b), y, "accent", 7)
        s.text(x(a) - 12, y + 5, str(a), 14, "soft", "end")
        s.text(x(b) + 15, y + 5, str(b), 15, "ink", weight=600)
    return s


def latency(c: dict, zh: bool) -> Svg:
    """Median as a bar, the tail as a line; the total is the subject, the stages are context."""
    names = {"odometry": ("雷达惯性里程计", "LiDAR-inertial odometry"), "local_plan": ("局部规划，每次", "Local planner, per cycle"), "local_map": ("局部地图更新", "Local map update"),
             "scan_to_map": ("一帧扫完到地图可用", "End of scan to usable map"), "observation_age": ("一帧扫完到得出指令", "End of scan to command")}
    rows = table("latency")
    s = Svg(840, 300, "各环节延迟的中位数、P95、P99 与最大值" if zh else "Median, P95, P99 and maximum latency of every stage", c)
    x0, x1, y0, step = 190, 590, 58, 42
    x = lambda v: x0 + (x1 - x0) * v / 200
    cols = [(646, "P50"), (700, "P95"), (754, "P99"), (816, "最大" if zh else "Max")]
    for k, n in cols:
        s.text(k, 26, n, 13, "soft", "end")
    s.box(x0, 15, 22, 10, "rest", r=2); s.text(x0 + 30, 25, "中位数" if zh else "Median", 13, "soft")
    k = x0 + (92 if zh else 98)
    s.line(k, 20, k + 34, 20, "rest", 2); s.line(k + 22, 14, k + 22, 26, "rest", 2); s.dot(k + 36, 20, "rest", 4)
    s.text(k + 48, 25, "P95 刻度，圆点是最大值" if zh else "Tick at P95, dot at the maximum", 13, "soft")
    for v in (0, 50, 100, 150, 200):
        s.line(x(v), y0 - 14, x(v), y0 + 4 * step + 18, "axis" if v == 0 else "grid")
        s.text(x(v), y0 + 4 * step + 38, str(v), 13, "soft", "middle", figures=True)
    s.text(x1, y0 + 4 * step + 60, "毫秒" if zh else "Milliseconds", 13, "soft", "end")
    for i, r in enumerate(rows):
        y, total = y0 + i * step, r["stage"] == "observation_age"
        v = [float(r[f"{n}_ms"]) for n in ("p50", "p95", "p99", "max")]
        color = "accent" if total else "rest"
        s.text(x0 - 14, y + 5, names[r["stage"]][not zh], 14, "ink", "end", 600 if total else None)
        w = x(v[0]) - x0
        s.add("path", d=f"M{x0} {y - 8}h{max(w - 4, 0):.1f}a4 4 0 0 1 4 4v8a4 4 0 0 1 -4 4h-{max(w - 4, 0):.1f}z", fill=c[color])
        s.line(x(v[0]), y, x(v[3]), y, color, 2)
        s.line(x(v[1]), y - 6, x(v[1]), y + 6, color, 2)
        s.dot(x(v[3]), y, color, 5)
        for (k, _), n in zip(cols, v):
            s.text(k, y + 5, f"{n:g}" if n < 10 else f"{n:.0f}", 14, "ink", "end", 600 if total else None, True)
    return s


def model_delay(c: dict, zh: bool) -> Svg:
    """One line is the subject, the other uses of the same prediction are context."""
    names = {"hint": ("只作参考，怎么走由雷达决定", "Only a hint, the LiDAR planner decides"), "reanchor": ("从拍照时的位置照着走", "Followed from where the photo was taken"),
             "arrival": ("从机器人现在的位置照着走", "Followed from where the robot is now"), "hold": ("换成一条速度指令，用到下个答案", "One speed command until the next answer"), "reanchor_stop": ("从拍照时的位置照着走，不可信就停", "From the photo, or stop if implausible")}
    rows = {r["usage"]: [int(r[k]) for k in ("delay_0.2s", "delay_0.7s", "delay_1.2s")] for r in table("model_delay")}
    s = Svg(840, 316, "模型答案晚到时，五种用法各有多少次无接触到达" if zh else "Arrivals without contact for five ways to use a late answer", c)
    x0, x1, y0, y1 = 64, 500, 26, 250
    x = lambda t: x0 + 26 + (x1 - x0 - 26) * (t - 0.2)
    y = lambda v: y1 - (y1 - y0) * v / 10
    for v in (0, 5, 10):
        s.line(x0, y(v), x1, y(v), "axis" if v == 0 else "grid")
        s.text(x0 - 12, y(v) + 5, str(v), 13, "soft", "end", figures=True)
    for t in (0.2, 0.7, 1.2):
        s.text(x(t), y1 + 24, f"{t} 秒" if zh else f"{t} s", 13, "soft", "middle")
    s.text(x0, y1 + 50, "横轴是答案晚到多久，纵轴是 10 次里无接触到达的次数" if zh else "Horizontal: how late the answer arrives. Vertical: arrivals without contact, out of 10", 13, "soft")
    label = {"hint": 0, "reanchor": 0, "arrival": 0, "hold": -28, "reanchor_stop": -4}
    dash = {"reanchor": None, "arrival": "8 5", "hold": "2 4", "reanchor_stop": "10 4 2 4", "hint": None}      # they cross, so colour alone would not do
    for u in ("hold", "arrival", "reanchor_stop", "reanchor", "hint"):
        p, main = [(x(t), y(v)) for t, v in zip((0.2, 0.7, 1.2), rows[u])], u == "hint"
        s.path("M" + "L".join(f"{a:.1f} {b:.1f}" for a, b in p), "accent" if main else "rest", 3.5 if main else 2, dash[u])
        for a, b in p:
            s.dot(a, b, "accent" if main else "rest", 6 if main else 4.5)
        k = p[-1][1] + label[u]
        s.path(f"M{x1 + 14} {k:.1f}h26", "accent" if main else "rest", 3.5 if main else 2, dash[u])
        s.text(x1 + 48, k + 5, names[u][not zh], 14, "ink" if main else "soft", weight=600 if main else None)
    return s


def overview(c: dict, zh: bool) -> Svg:
    """Processes and what flows between them."""
    t = lambda a, b: a if zh else b
    s = Svg(840, 452, t("系统结构：定位与避障、建图、适配层三个进程，以及可选的远程模型", "Structure: a process for localisation and avoidance, one for mapping, the adapter, and optional remote models"), c, 30)

    def node(x: float, y: float, w: float, lines: tuple, note: str = "", fill: str = "page", stroke: str = "axis", h: float = 62) -> None:
        s.box(x, y, w, h, fill, stroke)
        n = len(lines) + bool(note)
        for i, a in enumerate(lines):
            s.text(x + w / 2, y + h / 2 + 5 + (i - (n - 1) / 2) * 18, a, 13.5, anchor="middle")
        if note:
            s.text(x + w / 2, y + h / 2 + 5 + (n - 1) / 2 * 18, note, 12.5, "soft", "middle")

    # Frames of the processes
    s.box(196, 34, 424, 132, "wash", "accent", 10)
    s.text(212, 58, t("定位与避障", "Localisation and avoidance"), 15, weight=600)
    s.text(604, 58, t("建图或模型卡住也照常工作", "runs on if mapping stalls"), 12.5, "soft", "end")
    s.box(196, 260, 424, 132, "panel", "axis", 10)
    s.text(212, 284, t("建图", "Mapping"), 15, weight=600)
    s.text(604, 284, t("崩溃后重启，可从存盘恢复", "restarts, can reload its saved map"), 12.5, "soft", "end")
    # Sensors
    for y, a, b in ((40, t("MID-360 雷达", "MID-360 LiDAR"), "10 Hz"), (88, t("内置 IMU", "Built-in IMU"), "200 Hz"), (136, t("双腿关节", "Leg joints"), t("腿部里程计", "leg odometry"))):
        s.box(0, y, 138, 40, "page", "axis")
        s.text(12, y + 17, a, 13.5); s.text(12, y + 33, b, 12, "soft")
        s.line(138, y + 20, 160, y + 20, "soft", 1.5)
    s.path("M160 60V156", "soft", 1.5); s.line(160, 104, 194, 104, "soft", 1.5, arrow=True)
    s.box(0, 308, 138, 40, "warm", "camera")
    s.text(12, 325, t("彩色相机", "Colour camera"), 13.5); s.text(12, 341, t("自动检查标定", "calibration checked"), 12, "soft")
    s.line(138, 328, 194, 328, "camera", 1.5, arrow=True)
    # Fast half
    w, y = 91, 78
    for i, (lines, note) in enumerate(((t(("雷达惯性", "里程计"), ("LiDAR-IMU", "odometry")), "2.5 ms"), (t(("滚动", "局部地图"), ("Rolling", "local map")), "18 ms"),
                                       (t(("局部规划",), ("Local", "planner")), "10 Hz"), (t(("安全检查",), ("Safety", "check")), "50 Hz"))):
        x = 212 + i * (w + 9.6)
        node(x, y, w, lines, note, h=72)
    # Slow half
    for x, lines, note in ((212, t(("彩色体素图",), ("Coloured map",)), t("擦掉走开的人", "clears what moved")), (346, t(("认出旧地方",), ("Recognises", "old places")), t("地图随之修正", "corrects the map")),
                           (480, t(("路线、探索", "按名字找东西"), ("Routes, exploring,", "finding by name")), "")):
        node(x, 304, 124, lines, note, h=72)
    s.path("M300 166V258", "soft", 1.5, arrow=True)
    s.text(310, 205, t("去畸变的雷达帧", "Undistorted scans"), 13, "soft"); s.text(310, 223, t("与位姿", "with poses"), 13, "soft")
    s.path("M542 260V168", "soft", 1.5, arrow=True)
    s.text(532, 205, t("路线", "Route,"), 13, "soft", "end"); s.text(532, 223, t("5 秒没更新就停", "stop if 5 s old"), 13, "soft", "end")
    # Robot side
    s.box(672, 34, 168, 132, "wash", "accent", 10)
    s.text(688, 58, t("适配层", "Adapter"), 15, weight=600)
    for i, a in enumerate(t(("唯一能发指令的进程", "默认只检查，不下发", "指令过期就改发零速", "急停或接管后锁住"), ("only this one can send", "checks only by default", "stops on old commands", "locks after an E-stop"))):
        s.text(688, 84 + i * 21, a, 12.5, "soft")
    s.line(620, 104, 670, 104, "accent", 2, arrow=True)
    s.path("M756 166V206", "soft", 1.5, "5 4", arrow=True)
    s.text(756, 226, t("G1 运动服务", "G1 locomotion service"), 13.5, anchor="middle")
    s.text(756, 244, t("待实机验证", "not tried on a robot yet"), 12.5, "soft", "middle")
    # Remote models
    s.box(672, 282, 168, 110, "page", "axis", 10, "5 4")
    s.text(688, 306, t("可选：远程 GPU", "Optional: remote GPU"), 13.5, weight=600)
    for i, a in enumerate(t(("OWLv2 物体检测器", "LingBot 局部规划器", "断网、超时不影响行走"), ("OWLv2 detector", "LingBot local planner", "walking does not wait"))):
        s.text(688, 330 + i * 20, a, 12.5, "soft")
    s.line(672, 338, 622, 338, "soft", 1.5, "5 4", True)
    s.text(0, 430, t("虚线是可选的远程模型，和发给 G1 的最后一步。整套系统还没有在真机上运行过。", "Dashed: optional remote models, and the last step to the G1. None of this has run on a real robot yet."), 12.5, "soft")
    return s


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for name, draw in (("dropout", dropout), ("latency", latency), ("model-delay", model_delay), ("overview", overview)):
        for theme, c in THEMES.items():
            for lang in ("zh", "en"):
                draw(c, lang == "zh").write(OUT / f"{name}.{lang}.{theme}.svg")


if __name__ == "__main__":
    main()
