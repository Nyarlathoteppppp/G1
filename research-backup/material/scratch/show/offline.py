import re, subprocess
from pathlib import Path
def move(src, dst, pairs):
    s = subprocess.run(["git", "show", f"HEAD:{src}"], capture_output=True, text=True, check=True).stdout
    def fix(m):
        t = m.group(2)
        if re.match(r"(https?:|#|mailto:)", t): return m.group(0)
        if t in ("README.md", "README.en.md"): return m.group(0).replace(t, {"README.md": "offline-fusion.md", "README.en.md": "offline-fusion.en.md"}[t])
        return f"{m.group(1)}({t[5:] if t.startswith('docs/') else '../' + t})"
    s = re.sub(r"(\])\(([^)\s]+)\)", fix, s)
    for a, b in pairs:
        assert s.count(a) == 1, (s.count(a), a)
        s = s.replace(a, b)
    Path(dst).write_text(s, encoding="utf-8")
def check(dst):
    n, s = 0, Path(dst).read_text(encoding="utf-8")
    for t in re.findall(r"\]\(([^)\s]+)\)", s):
        if not re.match(r"(https?:|#)", t):
            n += 1; assert (Path(dst).parent / t.split("#")[0]).exists(), t
    print(dst, n, "links fine")
move("README.md", "docs/offline-fusion.md", [
    ("中文 | [English](offline-fusion.en.md) |", "中文 | [English](offline-fusion.en.md) | [项目首页](../README.md) |"),
    ("# LingBot-Map 2.0 × 宇树 G1 雷达建图\n", "# 手机视频对齐 G1 雷达地图（离线流程）\n\nLingBot-Map 2.0 × 宇树 G1 雷达建图。这是项目最早的部分，流程照常可用。机器人边走边建图、自主导航见[项目首页](../README.md)。\n"),
])
move("README.en.md", "docs/offline-fusion.en.md", [
    ("[中文](offline-fusion.md) | English |", "[中文](offline-fusion.md) | English | [Project home](../README.en.md) |"),
    ("# LingBot-Map 2.0 × Unitree G1 LiDAR\n", "# Phone video aligned to a G1 LiDAR map (offline workflow)\n\nLingBot-Map 2.0 × Unitree G1 LiDAR. This is the first part of the project, and the workflow still works as described. For mapping while walking and autonomous navigation see the [project home](../README.en.md).\n"),
])
check("docs/offline-fusion.md"); check("docs/offline-fusion.en.md")
