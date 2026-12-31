# 顺序 15 交接记录

本轮覆盖原版独立栏 S04、S05、H02、H03。4090 目录为 /home/ai/wangky/physics/D6Adapter。新增实现位于 motion-v2，构建在 build/d6-motion-step15-20261221-01，证据在 results/d6-motion-step15-20261221-01。源码和独立库均保留在服务器。没有修改 D6、bullet_p、PhysX 或顺序 13、14 历史交付。没有提交或推送。

## 先确认对照对象

1. 调用原版 TwoPhasePGS 的路径为 D6O。Native 与 StoredImpulseDelta 均按原仓同编译配置对照。标量版本沿用顺序 14，新增 linux_all 匹配的 SSE4/FMA 版本。两个版本各自与对应的原版在受测帧上逐位一致。
2. 需要独立复现 CPU PhysX PGS 数值时，显式使用新入口 D6Y。它从外部 D6 原始描述符生成行，使用 SDK 的刚体准备、约束打包及积分，行迭代由新增外部模块执行。它没有调用 SDK 场景或用 SDK 的解替换输出。参考场景和 Immediate 求解函数只在独立测试程序中调用。该入口没有替换原有 D6O 或四种宿主路径。
3. 两种目标使用不同的积分和迭代规则。未改动的 TwoPhasePGS 与 PxScene 严格逐项比较仍有差异。原来的数值阈值、历史诊断文件、旧矩阵均保留。不能将 D6Y 的通过写作原始内核和默认 SDK 完全相同。

## 实现与原因

### 约束构建

- D6Y 沿用 src/prep.cpp 的默认值及逐字段映射、construction-v2 的 d6b::setter，原描述符只在本次构行前归一化一次。输入的刚体 COM 姿态保留已有符号，不把每帧的状态转成 Bullet 矩阵再转回。
- 构行直接编译 D6 原仓 PhysXJointPrep、PhysXHardPrep、PhysXLimitPrep、PhysXLinear3Prep、PhysXD6LockPrep、PhysXD6LimitPrep、PhysXD6DrivePrep，且沿用原预处理、响应检查和零行选择。原仓 PhysXLinear3Prep 用 PxMat33，SDK ExtD6Joint 和 prepareLockedAxes 用 PxMat33Padded。四元数构造基底时的运算顺序不同，微小分量可能越过相对误差界限。
- 只对 D6Y 的独立构建副本替换这一行，见 qual01/linear-basis.patch。两个 D6O 仍完整保留原构行版本。复现原来出错的每个模式、帧、关节、准备行、分量后，Native 的 64 个、Stored 的 56 个原始值全部复现，对齐路径中 120 项均与历史 SDK 值数值相同。

### 后端准备

- 从求解前的 COM 姿态、逆质量、主轴逆惯量、已有速度和世界力、力矩构造自由速度。先计算世界逆惯量和角加速度，乘 dt 后再加入当前角速度。独立存储自由速度、求解增量、位置速度和最终速度。
- 先在原始行副本上复用原版响应及退化检查，保持 FP32 的 FLT_EPSILON 门槛。非零误差、零导数的硬等式不能按已满足的零行省略。原始行只交给 SDK 打包一次，响应预检的行不再二次打包。
- SDK 打包使用 PxCreateJointConstraints。保存偏置/无偏常数、速度和冲量系数、界限和经过惯量平方根变换的角向量。D6YTrace 按调用方输入的关节顺序返回。动态之间优先的开关只改变求解遍历顺序。
- 原版标量编译对应 step01 的 d6 档案，SSE4.1/FMA 对应 linux_all 档案。只开 SSE 宏而继续链接标量 Bullet 会破坏二进制布局，不能混搭。早期交叉构建出现关节注册失败或测试进程异常。正确配对后两组均通过，simd.sha256 锁定四个 SIMD 档案。标量测试中只移除原仓测试用来查询 SSE 名称的两个不可链接分支，不修改求解表达式。

### 求解及状态写回

- D6Y 实现独立串行的刚体 PGS 行更新。位置阶段结束时冻结线速度增量及变换坐标中的角增量。速度阶段改用无偏常数，默认保留位置阶段的行冲量及增量。选择重启时仅重置行冲量和求解器增量，保留载荷、自由速度及积分快照。以限幅后的新冲量减去旧冲量，更新两个端点。
- 物理角速度需把 angularState 乘以 sqrtInvInertia 再加自由角速度。位置阶段结果用于 PxIntegrateSolverBodies，速度阶段结果用于下一帧。大角速度姿态由 SDK 积分，保留原版 D6O 内 Bullet 的角运动限制及积分行为。
- 本组 SDK 场景在两个关节时先迭代动态与动态的连接，再迭代固定与动态的连接。启用 dynamic_first 后按该规则稳定排序。验证中没有每帧拿参考位置覆盖连续轨迹。对于准备行和速度来源另做同输入对照。
- 重启的独立参考使用真实 PxD6Joint 着色器、SDK 打包和 PxSolveConstraints。先取得位置阶段快照，丢弃 API 要求的末次速度迭代和全部行冲量，再在已经去偏的行上从零做 100 次迭代。普通续算直接使用 SDK 100+100。参考的 100 次重启迭代按一次已去偏的位置扫描和 99 次速度扫描实现。两个参考均比较积分前的增量和积分后的速度、位置与四元数。这个重启参考属于单独构造的同语义对照。
- 与默认 PxScene 直接比较时，重启的线速度有 196 个、角速度有 26 个分量超过 2e-5。位置和四元数均未超差。该区别单独保留，不将重启改为续算来通过测试。

## 证据与判定

| 测项 | 结果 | 结果目录中的证据 |
| --- | --- | --- |
| 标量及 SIMD 的 D6O 原版对照 | 每个构建各含两种内核，每种 128 × 240 帧，1566720 个 FP32 字段逐位相同 | scalar03、simd02 下的 native55.log |
| 原版近奇异与失败重试 | 每个构建各 896 例，448 正常、320 微正响应、128 矛盾零响应，448 次拒绝后健康重试，127232 个检查字段相同 | 同目录 nearoriginal.log |
| D6Y 默认续算与原生 SDK 场景 | 30720 帧，599040 个状态字段没有数值差异，检查线速度、角速度、位置和符号对齐的四元数 | qual01/continuous.log |
| D6Y 两种阶段策略 | 每种 3317760 个准备字段零差异，552960 次贡献重建无超差，每种 46080 个刚体样本和同语义 Immediate 对照一致 | qual01/continuous.log |
| D6Y 原历史异常逐项回放 | Native 64/64，Stored 56/56，原始异常全部复现，对齐后全部消除 | qual01/replay.log |
| D6Y 近奇异 | 448 个正常样本及 448 次健康重试，与真实 SDK 的运动、最终速度、姿态和 18 个准备字段数值一致。错误时保留两个输出缓冲 | qual01/nearstrict.log |
| ASan 和 UBSan | 同矩阵复验通过。SDK 没有提供 Ext::D6Joint RTTI，测试程序关闭 vptr 检查，外部库保留地址及未定义行为检查。预编译 SDK 自身不重新插桩 | san03 |
| SDK 原版诊断 | Release、Checked 各通过 32514 项首帧检查和 224578 项早期速度检查。三套原始对照程序的轨迹和近奇异输出与历史逐字节匹配 | control01 |
| 新 SIMD D6O 生命周期等 | 6/6，另过顺序 14 参数 8926 项和批量载荷 16682 项 | simd/tests.xml、extra |
| 原有混用 | tree、public2 各 917 组配对与 605 个反例，帧和事件摘要都匹配 | four.log |
| 保留基线 | 修改前全检、修改后快检、顺序 14 只读复验通过 | before.log、after.log、prev.log |
| 独立交付 | 新目录解压、动态链接和运行 3/3 | package/consumer.xml |

原版对 SDK 的判据仍为连续状态绝对误差 2e-5、原受测准备方向 2e-5 乘参考绝对值加 1e-32、贡献重建 4e-6 乘各贡献绝对值和加 1e-32。本轮没有用局部舍入上界放宽判据。未经修改的 Native 全套复跑分别有 924 个连续超差、120 个贡献重建超差，Stored 为 846 和 0。原版近奇异绝对超差为运动 128、最终速度 0、姿态 896。两个 trajectory 程序在 Release 和 Checked 下各有一条历史计数断言失败，原断言要求 520/152，当前平台为 626/298。普通 near 测试返回 0 也不能说明这些严格差异消失。

## 新文件与使用

- 接口与运行代码为 motion.h、motion.cpp、motion.map，C11 示例见 demo.c。使用方法见 USAGE.md。
- 构建和外部消费使用 build.py、simd.sh、simd.sha256、package.sh、consumer.cmake。
- 独立验收使用 native55.cpp、nearoriginal.cpp、continuous.cpp、fixture.inc、nearstrict.cpp、replay.cpp、extra.sh、oracle.sh。run.sh 从新目录完整执行，gate.py 校验。SOURCE.sha256 固定本模块文件。
- 仅将 gate.py 指定的 scalar03、simd02、qual01、san03 等正式目录用于验收。较早的交叉编译、未对齐基底、反序与检测工具链接失败保留为诊断。完整清单在服务器的 SHA256SUMS，关键结果随本地副本交付。

在 4090 的 D6Adapter 下执行以下命令。普通验收返回 0。严格选项纳入保留的原仓对 SDK 直跑差异，预期返回 3。完整重建使用新标签，需保留原仓、已校验的两个档案版本和顺序 13、14、19 的相关输入。

```bash
R="$PWD/results/d6-motion-step15-20261221-01"
python3 -B motion-v2/gate.py "$R"
python3 -B motion-v2/gate.py "$R" --strict
bash motion-v2/run.sh
```

## 未覆盖范围

本次 H02、H03 的 SDK 数值结果只适用于独立 D6Y、刚体 D6 和受测 CPU FP32 场景。三种方式、四路宿主按旧协议回归，未把全部历史矩阵改为逐路 SDK 逐位承诺。新库不替代原有混合求解、接触、CCD、缓存、生命周期或多刚体实现。预处理部分压缩、MLCP 和微小缩放响应豁免受限，详见 USAGE.md。此处未测任意拓扑或跨平台性能。后续顺序 16 为 TGS 特殊接触和摩擦选项。
