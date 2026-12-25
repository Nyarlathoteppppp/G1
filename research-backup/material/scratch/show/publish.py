"""Makes the documents readable outside of the research branch: absolute links to the notes and logs that stay there, no local paths, no internal words."""
import re, sys
from pathlib import Path
root = Path(sys.argv[1]); B = "https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/"
files = [root / n for n in ("ARCHITECTURE.md", "BENCHMARKS.md", "SYSTEM_AUDIT.md")] + sorted((root / "docs/realtime").glob("*.md")) + sorted((root / "docs").glob("*.md")) + [root / "realtime/README.md"]
INTERNAL = r"(?:CLAUDE|NEXT_STEPS|STATUS|research-log|RESEARCH_IDEAS)\.md"
once = {
    "SYSTEM_AUDIT.md": [
        ("（只更新了各项的解决情况，审查本身是 12-23 做的）。对应任务书第一节，交付物 1。", "（只更新了各项的解决情况，审查本身是 12-23 做的）。"),
        ("## 3. 任务书九条已知情况核实", "## 3. 九条已知情况的核实"), ("| # | 任务书说法 | 核实 |", "| # | 原来的说法 | 核实 |"),
        ("cd /home/user/G1/fusion\n", "cd fusion\n"),
        ("""审查实验的脚本在会话临时目录，**不在仓库里，容器回收后会丢失**：

| 内容 | 位置 |
| --- | --- |
| 雷达审查、合成数据生成、GrandTour 转换 | `/home/user/work/audit/scripts/`，日志在同级 `logs/` |
| 退化原型；对 `37803c5` 的独立检查 | `/home/user/work/audit/proto/`；`/home/user/work/audit/wt3/` |
| 配准、着色、规划审查 | `/tmp/claude-0/s/952302915169/scratchpad/audit-fusion-nav/scripts/` |

运行方法分别见两份笔记的“复现”一节。""", "审查实验的临时脚本没有入库。每个实验的数据、参数和做法写在上面两份明细里，编号为 E1–E37。"),
    ],
    "docs/realtime/lingbot-analysis.md": [("更新：2026-12-23。对应任务书第二节、第四节，交付物 2。", "更新：2026-12-23。"), ("`loop/` = `close_loop_test/`，都在 `/home/user/robbyant/lingbot-navi/` 下。", "`loop/` = `close_loop_test/`，都在 lingbot-navi 仓库里。")],
    "docs/realtime/calibration.md": [("cd /home/user/G1 && export OMP_NUM_THREADS=1\n", "export OMP_NUM_THREADS=1      # 在仓库根目录运行\n")],
    "BENCHMARKS.md": [("用从没用过的起点重测列在 `NEXT_STEPS.md`。", "还没有用新起点重测。"), ("上表是改之前量的，正式重测见 `NEXT_STEPS.md`）", "上表是改之前量的）")],
}
for f in files:
    s = old = f.read_text(encoding="utf-8"); name = str(f.relative_to(root))
    for a, b in once.get(name, []):
        if b not in s:
            assert s.count(a) == 1, (name, s.count(a), a[:60]); s = s.replace(a, b)
    s = re.sub(r"\]\((?:\.\./)*(?:docs/realtime/)?(notes/[\w.-]+\.md)(#[^)]*)?\)", lambda m: f"]({B}docs/realtime/{m[1]}{m[2] or ''})", s)      # links
    s = re.sub(r"\[(?:\.\./)*(" + INTERNAL + r")\]\((?:\.\./)*" + INTERNAL + r"\)", lambda m: f"[{m[1]}]({B}{m[1]})", s)
    s = re.sub(r"(?<!\[)`(?:docs/realtime/)?(notes/([\w-]+)\.md)`", lambda m: f"[{m[2]}]({B}docs/realtime/{m[1]})", s)                         # plain mentions
    s = re.sub(r"(?<!\[)`(" + INTERNAL + r")`", lambda m: f"[{m[1]}]({B}{m[1]})", s)
    if s != old:
        f.write_text(s, encoding="utf-8"); print(name, sum(a != b for a, b in zip(old.split("\n"), s.split("\n"))), "lines")
