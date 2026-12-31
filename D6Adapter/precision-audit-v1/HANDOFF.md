# 双精度专项接手说明

首次结果 `/home/ai/wangky/physics/D6Adapter/results/d6-fp64-audit-01-03-20261219-1319`。工具位于 `D6Adapter/precision-audit-v1`。临时可执行文件位于 D6Adapter 的 build 同名目录。正式代码尚未接入精度策略。见 [报告](REPORT.md)。

## 离线复核

解压 audit.zip 后在解压根目录执行以下命令，目标目录必须尚未存在。使用 Python 3.12 标准库，保留原始字节和换行符，不启用 -O。

```bash
python3 -B precision-audit-v1/audit.py . verify-new
```

程序校验 SHA256SUMS，复算超限、阶段对应、内核中间量、积分记录及缓存干预，重新生成审计表并逐文件对比。退出 0 表示证据吻合。`original_strict_passed=false` 明确记录原版本仍存在差异。离线模式不启动物理求解。Windows 只复核档案，Linux 执行仿真。

## 4090 重跑

```bash
cd /home/ai/wangky/physics/D6Adapter
bash precision-audit-v1/replay.sh
```

完整复跑需要原项目、冻结的顺序 1 构建、PhysX SDK、顺序 19 至 21 构建和结果、退役后基线校验器及 GNU 编译工具。重跑在新的 build 与 results 目录进行，命令会打印新目录。先校验指纹，再按下表逐项调用。首次运行逐项执行，已核对正式工具与各项实跑文件哈希。整套串行脚本用于后续复跑，首次报告的日期、结果目录和统计针对本批。完整性检查耗时较长，请等最后一次原目录指纹比对结束。

| 文件 | 功能 |
|---|---|
| common.py、freeze.py | 固定路径和门槛，重放冻结输入、原版及两种精度，核对轨迹与种子 |
| trace.py | 对原仓、两个宿主 SI 源文件制作临时副本，重链独立可执行文件，采集输入、行和各次运算 |
| analytic.py | 有理数参考、浮点逐步舍入模拟、质量交换及单操作替换 |
| micro.py | 在临时副本运行四组质量，核对报告字段和内核实际用值 |
| stage.py | 验证两阶段位置快照、速度恢复、无同步与部分同步对照 |
| large.py | 原版、宿主、整体平移、末端定点及外部改位姿对照 |
| early.py | 在积分和缓存记录之间对速度及位置分别干预，重新对照种子与逐帧缓存准入 |
| audit.py、bundle.py | 离线判定与证据封装，包内不含原仓和构建二进制 |

## 表格约定

- `trace/*.ops.csv` 的 sweep 1 至 4 是位置迭代，5 是速度迭代。seq 和 row 从 0 开始。mulA、subA、mulB、raw 分别记录两端投影乘积及减去投影后的中间量。applied 是实际施加增量，storedDelta 是新旧累计冲量之差。二者各自保留。
- `stage/interventions.csv` 和 `stage/timeline.csv` 的 mask 表示诊断开关。1、2、4、8 对应上述四步，16 为候选累计值，32 为本组单轴行更新后的 X 速度增量。64 表示位置积分后 X 舍入，128 为最终 X 速度舍入，256 为积分用 X 速度舍入。512、1024 分别覆盖上一帧原版位置、速度，仅作强制同步对照。127 没有使用原版状态覆盖。负控制仅改变首个有效帧的 P2 有效行。
- `early/comparison.csv` 中 double 为宿主原始双精度，float 为宿主单精度。delta 仅舍入积分速度，add 仅在积分后、缓存写入前舍入世界 X，both 是两项一起。late 在步结束后从外部改 X。每个试验均与原版直接运行对照。种子一致仅指每帧候选、两阶段行数及非零种子计数一致。未据此宣称所有种子浮点值逐位相等。
- 首次 before.log 中两项已移动库找不到，原清单为顺序 20 的 release/original/install/lib。只在校验副本改为顺序 21 的 batch/install/lib。两个文件哈希均与旧指纹一致，见 pinned.log 和 freeze/*resolved.sha256。freeze.rc 和 large.rc 是前置检查未完成时的退出，正式记录为 freeze1 与 large1。micro1 使用相同的独占文件名，micro2 发现 4 项公开 RHS 与临时注入系数不同。micro3 分开记录报告值和内核值。原始退出状态保留。freeze/numeric.rc 为原数值程序预期失败的 1。
- 下一阶段应把缓存落点、是否沿用 FP32 系数与真实宿主精度分开设计。诊断补丁不用于安装。保留既有混用、双阶段、SDK 及性能实验的独立根目录，禁止用本次诊断替代修复后的完整验收。
