# 已归档试验的核验与精简证据

使用 Python 3.10 或更新版本，仅需标准库。核验现有证据时不写文件。以下命令假定 ledger 与 evidence 同处于当前目录。

```bash
python3 -B ledger/run.py --verify evidence
```

在包含原始顺序 1 至 20 结果目录的机器上，可用新目录重建证据。输出目录必须未创建。

```bash
python3 -B ledger/run.py outputs evidence-rebuilt
python3 -B ledger/run.py --verify evidence-rebuilt
```

pins.tsv 固定各步原始目录名、SHA256SUMS 和原始 ZIP 的摘要。生成时逐项核查原始目录和已有的 ZIP。如果没有 ZIP，steps.csv 的 archive_verified 为 0。归档包和目录的检查分开，目录中另有文件也会报错。证据提取按原始字节复制文本，运输时须保留换行与 BOM。

| 文件 | 用途 |
|---|---|
| steps.csv | 20 步原始位置、哈希、运行概要和非零退出码 |
| catalog.csv | 精简版中实际收录的原文件、原始路径和 SHA-256 |
| junit.csv、exits.csv | 按套件及入口索引结果。重复构建与子集会重叠 |
| failures.csv | 历史失败、未运行、交叉算法观察、性能排查和已更正的探针。多处可能指向同一问题，请勿将行数作独立失败数 |
| step19/features/ | 原冻结 540 格、16 项跨模块、16 项细化检查和证据编号，未用后续结果覆盖 |
| step20/checked/assessment/ | 修正分配探针后的统计。初次失败和后续复验均保留 |
| summary.json | 固定输入、数值、历史、命名和性能数据的交叉核对结果 |

每个 stepNN 下的 SHA256SUMS 是**原完整目录**的清单。精简版未复制所有库、原始帧和生成日志，旧报告中的部分链接也需回到 steps.csv 中列出的原始目录查看。核对精简版使用 evidence 根目录清单或上面的 --verify 命令。

核对成功只表示记录内容及其相互关系可重复。回放未启动物理求解器。逐帧全量复算结果取自顺序 20 的修正审核，精简版会重算保留的成对耗时、轨迹摘要、超差位置与各项判定。通过核验不会改变历史严格验收失败状态，也不会重新判定缺少输入的平台或未测组合。
