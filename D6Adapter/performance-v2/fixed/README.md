# 原版 D6 固定预算回放

本目录验证相同 4 次位置迭代、1 次速度迭代与 1/128 秒步长下的结果和成本。这里所有解算都使用 PGS。与 TGS 的等误差对照另见同级专项。

## 执行

在 4090 服务器的本目录上一级执行。W 和 R 为本次新建的构建、结果根目录，BASE_TREE 为上轮宿主构建树。两个宿主树下需要有 install，兄弟目录 original/install 提供对应原版独立后端。请使用未占用的结果目录并关闭来自环境的库覆盖。

```bash
unset LD_LIBRARY_PATH LD_PRELOAD
ulimit -c 0
bash fixed/build.sh "$W/fixed" "$W/tree" "$BASE_TREE"
taskset -c 2 python3 -B fixed/run.py "$R/fixed-smoke" "$W/fixed" --smoke
taskset -c 2 python3 -B fixed/run.py "$R/fixed" "$W/fixed"
```

新原版独立后端已安装 d6q/loads.h 时自动加入 batch 路径。若后端晚于本目录安装，追加一次 `bash fixed/build.sh "$W/fixed" "$W/tree" "$BASE_TREE" --batch` 后再分别启动测试。仅适用于同一台机器上的两个已建好、固定依赖的构建树。使用 CMakeLists 里的原版静态库和匹配的 D6 源码，未链接 PhysX SDK 求解器。

## 程序和输入

- direct 直接编译引用原仓 PgsBenchmark.cpp 的 Scene、collect 与 digest。独立主程序增加逐帧计时和采样。另跑的原始可执行文件 --check、--first-step-check 和 --run 负责无额外观测的上游验收。
- ipc 在独立进程中使用旧 D6XOriginalV2，每个活动刚体各提交一次力和力矩。batch 使用新独立后端，每帧按相同顺序批量提交。计时均包含施力和完整 step，读取和文件输出在计时外。
- base_float、new_float、base_double、new_double 经由对应构建树的 D6K、D6C、D6T 使用宿主双阶段 PGS。D6T 报告须有 6 行且位置和速度阶段迭代数为 4 和 1，宿主不得出现接触或 TGS 行。用双精度宿主时，外部原版构行与接口中的单精度量仍按浮点合同处理。
- oracle.csv 来自顺序 1 固定的原仓 96 格首轮记录。只读取配置、种子统计和最终校验值。其历史耗时不用于本轮比值。每格包含岛或链、8/32/128 关节、Legacy 或 ImprovedSlerp、质量缩放开关、plain/observe/warm/restart。索引从 0 开始。
- 全量做两轮。第二轮反向遍历配置，每格程序顺序按轮次和格号奇偶翻转。预选格 79 为 32 关节链、ImprovedSlerp、缩放开启、restart，在两轮基础上追加八轮，形成十对。smoke 只跑 9 格各 1 样本。
- 每个程序每格每轮一个新进程，正式每进程重建 5 次场景。每次 8 帧预热、32 帧计量。计时中位数取 5 次场景各自平均步时的中位数，P95 取 160 个计时帧的最邻近秩。峰值常驻内存分别记录进程和已回收子进程的 Linux ru_maxrss，不能相加作为同时峰值。

## 数据和判读

- frames.csv.gz 记录所有样本、所有帧的纳秒数、候选就绪数、位置/速度种子行数、非零种子行数、按原仓顺序投影为 float 的状态与冲量校验值。样本索引从 0 开始，帧从 1 开始。每帧校验值与种子统计须在同进程样本间重复。
- trials.csv 逐程序逐轮给出统计、状态哈希、误差和判定。每个进程首样本比较 40 帧全体刚体位置、姿态、线速度、角速度和双方阶段冲量。临时二进制轨迹用完即清理，保留 SHA-256、最大误差及首个超界帧。dx、dv、domega、dimpulse 为分量绝对误差最大值，dangle 为归一化四元数最小夹角，单位为弧度。first_off 为 0 表示未超界。
- 与 direct 对比的位置和姿态误差上限为 1e-5，线速度与角速度为 1e-4，两阶段冲量为 2e-5。逐帧种子计数和原仓计量帧总计单独验收。direct、ipc、batch 还必须复现历史最终校验值，宿主保留此项供诊断。plain 和 observe 的全轨迹 SHA-256 必须一致。
- paired.csv 为旧版和新版同格配对，时间比为旧耗时除以新耗时，大于 1 表示更快。只有均满足上述数值、种子和重复性要求，且前后全轨迹哈希与逐帧种子计数哈希相同的配对进入 summary.json 的有效速度统计。matrix 只用两轮，representative 用格 79 的所有轮次。summary.json 中 outside 单列未达到原版对照要求的格号。不可把超界格上的时间变化作为等精度收益。
- commands.jsonl 提供每个子进程的命令、耗时和诊断。inputs.sha256 固定本驱动及传入的动态库文件，运行前后校验。退出码 1 表示进程、断言、前后配对或只观察模式发生异常，退出码 3 表示有格子未达到原版对照要求。两者均需追查。
