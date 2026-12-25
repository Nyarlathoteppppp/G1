# 科研备份快照 2026-12-25

研究暂停时的备份，**不是正式软件版本**。全部结果来自仿真、公开数据集和本机 CPU，没有任何真机实验。

- 怎么恢复研究：[RESUME.md](../RESUME.md)
- 备份了什么、没备份什么：[BACKUP_MANIFEST.md](../BACKUP_MANIFEST.md)，逐项列表在 [NOT_IN_BACKUP.tsv](NOT_IN_BACKUP.tsv)
- 核对完整性：在本目录运行 `sha256sum -c SHA256SUMS --quiet`，没有输出就是完整

这个分支只用来存档，不要合并，不要在上面开发。`material/` 里的脚本保留了旧机器的绝对路径，重跑前要改。
