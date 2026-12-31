# 顺序 19 · 原仓 SDK 函数测试与严格数值复测

所有入口都是独立验收程序，在原 D6 和 bullet_p 之外运行。平台为 Linux x86-64，原仓单精度 Bullet 与 PhysX Release。此处只验证固定原仓和 SDK 对照，外部接口与四条宿主路径由本批次其他专项核验。

## 复现

在 4090 的顺序 19 工程根目录运行。使用 Unix Makefiles，Python 3.9 以上。结果与编译目录必须新建。第一条测试命令保留 SDK 专项的 CTest 退出码，若 SDK 成功则返回另组 34 项退出码。即便测试失败，仍可继续采集诊断。

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
export CMAKE_GENERATOR='Unix Makefiles'
A=/home/ai/wangky/physics/D6Adapter
R=$(mktemp -d "$A/results/sdk19.XXXXXX")
W=$(mktemp -d "$A/build/sdk19.XXXXXX")
rc=0
bash sdk/run.sh "$R/sdk" "$W/sdk" || rc=$?
test -f "$R/sdk/results.xml"
python3 -B sdk/diagnose.py "$R/sdk" "$W/sdk"
cat "$R/sdk/summary.json"
exit "$rc"
```

仅做 SDK 套件结果汇总和选项检查可在 diagnose.py 命令最后增加 `--summary-only`。此项不会执行逐字段诊断，strict_passed 保持 false，不能据此签收严格数值结果。只运行准备层逐帧诊断可用 `python3 -B sdk/traces.py "$R/sdk" "$W/sdk"`。补充诊断会在指定结果目录写入同名报告，重跑时应选择新的完整批次。

## 证据与边界

- roster.tsv 由顺序 1 的 tests/result/declarations.tsv 和顺序 18 的 sdk.csv 生成。八列依次为注册名、目标、命令参数、源文件、SDK 源文件摘要、原仓分组、SDK 入选步骤和原脚本筛选。未使用的字段为短横线。191 名含 36 个普通、6 个无窗口、4 个依赖 Stage2 数据和 145 个 SDK 专用项。末两列仅用于分组，程序是否运行看实际日志。
- CMakeLists.txt 复用 history-v2 工程的 81 项原始输入及其 20 个目标，添加 42 个目标和 64 项输入。原始阈值和断言不变。PGSLatePreparation 和 PGSStoredImpulseOracle 需要三个行更新内核的符号，使用顺序 1 冻结的 linux_all SSE 版本及其匹配编译选项。其余 SDK 专项沿用顺序 18 的单精度归档。34 项同名独立程序在 shared.xml 与 shared.exit 单列，未计入 145 项。在 Linux 上独立构建，核对测试前后的 CTest 注册名、程序及命令参数、结果 XML、原始 stderr 中的 checks 和 failures。不是 Windows Checked 版本的实测证据。
- cases.csv 与 raw/ 保存 145 个命令的结果和原始输出。CTest 没有运行或没有有效检查次数的项目不能算通过。功能测试状态与严格数值门槛分别报告。原脚本 103 次 SDK 筛选包含本组 69 项和另组 34 个普通同名项，本组另有 76 项未被原脚本筛选。
- options.json 检查 A14。probe/CMakeLists.txt 提供原有的 Bullet 归档目标，在隔离目录配置真实 standalone 和模块入口，读取 CMakeCache.txt 和可用注册表。standalone 默认关闭 SDK，直接模块默认打开。SDK 关闭、示例开启、渲染关闭时应有 36 个普通注册名。SDK 打开时 Linux 应触发原版 MSVC 门禁，拒绝只代表平台限制生效。
- diagnostics.json 与 summary.json 将 A14、功能、H02、H03 分开。退出码 0 只表示采集或测试成功，严格通过还需读取 strict_passed。Windows 原始判定来自 Verify-D6Migration.ps1，连续状态与近奇异分量绝对界为 2e-5，重建界为 4e-6 × 绝对贡献和 + 1e-32。严格判定不叠加程序用于功能诊断的已测局部舍入项。

## 连续、近奇异与准备层

1. 原始 StoredImpulseOracle 在 native 和 production-stored-delta 下分别执行 768 个阶段组、128 条轨迹共 30,720 帧及 64 个生命周期组。按原程序 `--trajectory --case=N --trace` 逐条重放，独立重算每个状态和两阶段重建分量。*-traces.csv 逐配置保存首次超差、最大差、逐帧审计停止位置和原始输出摘要。*-strict.csv 及 *-reconstruction.csv 仅在有超差时生成。全套重建含阶段组、轨迹和生命周期，逐条重放只统计轨迹，两组总数分开看。模式内 first_strict 按配置号、帧号及原输出次序取首个超差，帧号从 0 开始。
2. near_scan 在构建区的独立副本给原版 strict 函数增加输出。每个有效 SDK 求解包括三轴运动、最终角速度、位置及符号对齐后的四元数，共 13 个分量。移除新增行后，原 stdout 行序和内容必须和原测试一致。首个超差配置另用未修改的程序按 `--case=N` 复跑。near-components.csv 保存所有分量。
3. 准备层沿用 PGSLatePreparationTest.cpp 中的实际 SDK shader、预处理、装配和 lateAudit。按历史 p154 描述，由 scan.cpp.in 在每一帧调用审计，直至首次速度超差或第 239 帧。连续 SDK 场景和只提供装配的 SDK 场景分离。额外的原版 Bullet 世界用于比对检查前后的物理状态、原始和准备行、映射权重及两阶段冲量。fields.cpp.in 在保留原逐字段相对界检查的同时输出方向异常，界为 2e-5 × |SDK 值| + 1e-32。
4. prepared-stops.csv 汇总 256 个停止位置，prepared-failures.csv 在发现方向字段超差时记录具体值及共同输入对照。历史 16 项为两种模式、配置 70 与 78、第 65 帧、第二关节、行 2 与 3、linear0.x 与 linear1.x。逐项集合匹配只说明复现同一组索引，不能证明是后续速度误差的唯一原因。p154 的历史独立程序未随原仓保留，此处是同一原仓审计函数的独立扩展复测。
5. 补充程序从原始目标的 compile_commands.json 和 link.txt 继承参数。生成文件仅写入本次构建目录。结果目录中的 *.patch、*.build.log、*.runs.json、*.out.gz 记录修改范围、命令、两次重放的进程退出码、摘要、stderr 及压缩后的原始输出。带失败的补充准备层程序仍保留退出码 1，不算原 145 个命令中的通过项。
