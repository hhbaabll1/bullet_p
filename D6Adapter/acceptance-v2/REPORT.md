# 顺序 19 交接 · 原版数值一致性和完整功能验收

2026-12-19 · 4090 · Linux x86-64

**验收已执行，未达到严格一致性。** 现有四种宿主组合可以继续使用。单、双精度已有路线、加载和回滚测试通过。本次新增的逐阶段数据揭示了双精度的连续差异，原仓自身也有数值和平台差异。严格判定返回 3。没有改生产代码、阈值、默认 ERP 或原测试断言，没有提交或推送 GitHub。

- 正式目录为 /home/ai/wangky/physics/D6Adapter/acceptance-v2，独立结果在 /home/ai/wangky/physics/D6Adapter/results/d6-external-v2-step19-20261219-0319。
- [使用说明与复验命令](acceptance-v2/README.md) ｜ [最终判定](gate.json) ｜ [本轮 60 项 × 5 入口](step19.csv) ｜ [完整 108 项 × 5 入口](features/acceptance.csv) ｜ [证据索引](features/evidence.csv)
- [191 名运行清单](registry191.csv) ｜ [16 项跨模块检查](features/integration.csv) ｜ [16 项细化检查](features/additional.csv) ｜ [开始前](before.log) ｜ [结束后](after.log)

## 1. 三层验收

| 层次 | 已核对内容 | 结果 |
|---|---|---|
| 构建 | 原仓直跑与外部驱动的 7,696 组输入，7,679 组接受、17 组拒绝。51,319 行中有零行和满容量边界，按样本检查短缓冲 | [1,129,018 项比较](tree/oracle.log)无差异。独立 SDK 每种精度另测 [238 组姿态、459 行、12,512 字段](numeric/rows.csv)，差异 0 |
| 后端准备 | 预处理、行变换和响应准备。61,432 份计划中有 384 个空计划，8 个只支持前向变换 | [现有样本](tree/corpus.log)差异 0。外仓历史严格审计的 [120 个字段超差](sdk/prepared-failures.csv)单列 |
| 求解 | 每场 32 帧、两个端点、步长 1/128 秒，12 个冻结场景和硬限位控制组，共 15,360 条状态，420 组轨迹判定 | [逐项值与首个超差帧](numeric/comparisons.csv)。双精度阶段 RHS 尚有偏差，见下文 |

两种精度的轨迹判定结果相同。位置、转角容差分别为 10⁻⁵ m、10⁻⁵ rad，线速度、角速度容差分别为 10⁻⁴ m/s、10⁻⁴ rad/s。

| 路线 | 对照 | 达标 |
|---|---|---:|
| 默认外部 SI | 内置 PGS、旧外部 SI 各自对照 | 各 12/12 |
| 默认外部 SI | SDK PGS、原仓 PGS 各自对照 | 各 9/12 |
| 高级 PGS | SDK PGS、原仓 PGS 各自对照 | 各 12/12 |
| 双阶段 PGS | SDK PGS、原仓 PGS 各自对照 | 各 12/12 |
| 外部 TGS | SDK TGS、内置 TGS 各自对照 | 各 12/12 |
| 外部 TGS | 原仓 PGS，跨算法观察 | 8/12 |

默认 SI 的 upper、lower、limit_pair 在第 5 帧超出阈值，保留了顺序 1 基线。控制组 ERP=1 仅作诊断。方式一和三 A 中，同一个动态体另有原生导向约束，ERP 0.125 和 0.375 分开实测。三种阶段策略共 [72 组、4,608 个状态](x06.csv)通过。最大位置误差 1.79×10⁻⁷ m，最大速度误差 5.96×10⁻⁸ m/s。这个正交受载场景只能隔离限位对 X 轴的影响。

**阶段冲量与 RHS**　每精度 448 行、2,688 字段。单精度逐项相同。双精度冲量与上下界达标，位置 RHS 超差 26 个、速度 RHS 超差 27 个，最大绝对差 5.742×10⁻⁶。原判定为 2×10⁻⁵ × |原版 RHS| + 10⁻³²。[原始记录](numeric/phase-deltas.csv)集中在 lock_x_pair 和 limit_pair，分别从第 2 和第 10 帧开始超差。前者第 2 帧速度 RHS 从 0 变为 5.96×10⁻⁸。以原版上一帧位置、速度重新对齐输入后，[1,152 个同步对照字段](numeric/sync/comparison.csv)全部达标。证据支持差异来自连续状态演进，尚未定位首个产生舍入差异的运算。保留连续判定。

## 2. 功能回归与使用边界

| 运行对象 | 结论 |
|---|---|
| [最新宿主端与外部接口](tree/ctest.log)、[ASan/UBSan](sanitized/ctest.log) | 各 148/148。插桩覆盖当轮编译单元，既有冻结库按原配置链接 |
| [独立原版后端](original/test.log) | 6/6，冷、热、重启、缩放四模式和反序另做直接对比 |
| [历史及应用](history/ctest.log) | 107/108，失败为 PhysXDomains-phases。此组含 SDK 81 项，与全量重叠 |
| [独立原仓及旧接口复测](evidence/replay/summary.json) | 42/42，旧接口按精度各 55/55，7 个旧数值输出逐字节一致。重新链接新宿主后各 55/55 |
| [宿主原有全量](evidence/confirmed/summary.json) | 单精度 1,992/1,996，双精度 1,996/1,996。D6 子集各 356/356。单精度三个树旋转和 no_avg 失败与基线同名 |
| [单精度](paths/float/complex/comparisons.csv)与[双精度](paths/double/complex/comparisons.csv)三路 | 每精度 33 场统一累计冲量检查无超差。扩展 12 场的 36 组对照中各 31 组通过。cx_twist 的全 TGS 对 SDK，cx_ccd_links 和 cx_ccd_stagger 的两条宿主路径对 SDK 超限。这是无外部 D6 的宿主基线 |

[带载探测](boundary/summary.csv)运行方式二和三 B，两精度及两种宿主算术设置。96 次运行均有非零法向和 D6 反力，三 B 还检查了原生 P2P 的反力。F06 切换各向异性方向、F07 开关滚动及缩放滚动方向、F08 切换显式和两种隐式陀螺标志时，64 组对照的线和角速度均无变化。另 8 组把 TGS 摩擦系数清零后均有明显变化。这一结论限于所测 PATCH 路线。不能把原生 Bullet 的这些开关作为 TGS 已具备对应 PGS 行为的证据。

[五入口矩阵](features/acceptance.csv)登记了 108 种能力在原版外部入口、一、二、三 A、三 B 下的 540 个组合。本轮明确指定顺序 19 的 300 个组合中，171 个受测通过、89 个部分覆盖、9 个存在差异、31 个不适用。完整矩阵的 F06～F08 属于补测，在这 300 项之外。部分覆盖的原因包括独立后端仅有原仓直跑证据、反例与拓扑未穷尽。X01 仍缺分别关闭两个构行来源的成对反证，X02 未穷尽发布安装，X13 未覆盖所有 CCD 中止和外部回调副作用。按子步保护不能推及整帧任意回滚。直接 link 仍走扩展 TGS。

## 3. 原版断言和严格数值

[Linux Release](sdk/cases.csv) 与 [Linux Checked](checked-sdk/cases.csv) 各 145 个 SDK 名称、30,613,791 条检查，分别通过 141 项和 142 项，失败断言 33 条和 4 条。另 34 个重复名称的非 SDK 依赖测试各 34/34，不重复计入 191 名。原版独立 42 项和 SDK 145 项覆盖 187 个不同名称，剩余 4 个需要 Stage2 资料。旧脚本要求 40 项而当前有 42 项。Windows Checked 的 103 个运行位置未执行。

- ImmediateState 和 VelocityOrigin 的 trajectory 试验均未复现原仓历史的连续误差基线。两种 SDK 和 [SSE 复验](sse-probe/results.csv)均保留失败。
- [ParameterNormalization](sdk/raw/PhysXPGSParameterNormalization.err) 的参数拒绝和回调在 Release 下失败 29 条，在 [Checked](checked-sdk/raw/PhysXPGSParameterNormalization.err) 下通过。两者都在 Linux 编译。
- 20 行相关硬限位的两种矩阵装配，标量版各回退一次，原断言要求两次。使用冻结 SSE 归档后各回退两次，原断言通过。[标量](history/evidence/domain/external.csv)和 [SSE](profile/domain/external.csv) 两种配置分别与自身原仓直跑的 1,606 条记录一致。这里的断言通过表示发生了指定的 PGS 回退，Newton 没有收敛。默认宿主和独立后端没有为此切换配置。

| 严格分量超差 | 历史记录 | 本轮 Linux Release 与 Checked |
|---|---:|---:|
| Native 速度 / 重建 | 672 / 114 | 924 / 120 |
| StoredImpulseDelta 速度 / 重建 | 576 / 0 | 846 / 0 |
| 近奇异运动 / 最终速度 / 位姿 | 128 / 0 / 896 | 标量 64 / 0 / 896，SSE 128 / 0 / 896 |
| 准备字段 | 16 | 120，包含历史 16 个索引 |

[连续对照](sdk/diagnostics.json)每种模式 128 条轨迹、30,720 帧。编号 0 的首个速度超差出现在第 73 帧，刚体 1 的 X 速度绝对差约 2.54×10⁻⁵。连续和近奇异按原 2×10⁻⁵ 阈值，重建按 4×10⁻⁶ × 贡献绝对值之和 + 10⁻³²。准备字段采用原相对界，诊断独立扩展原版 LatePreparation 函数，逐个配置检查到首个速度超差位置，并非原 p154 二进制重放。不同平台、内核与编译方法下的计数不能直接相减认定接口回归。

## 4. 尚未关闭的验收项

优先追踪双精度双刚体连续运动的首个分歧，再按同平台原始基线定位连续、近奇异与准备差异。对 TGS 的接触选项需另定映射或显式拒绝合同。HD1910 缺模型、参考姿态和控制输入，未运行整机行走及恢复。Windows Checked、交互窗口及跨平台误差仍待该环境复验。本次没有以通过数或耗时推断性能收益。
