# 双精度专项顺序 9 实施与验收报告

**双精度宿主中的原版兼容路径达到原定逐帧、阶段右端项和固定矩阵容差。保留双精度计算的两条路径仍有对原版 FP32 的差异。** 对照每一步连续运行得到的状态，不在帧间导入原版位置或速度。

交付位于 4090 的 `D6Adapter/integration-precision-v2`，结果标识为 `d6-fp64-step09-20261220-01`。接口和复测命令见 [HANDOFF.md](HANDOFF.md)。[gate.json](gate.json) 记录完整判定。审计区分 integration_contract、source32_accepted 以及三种策略的 all_original_tolerances。

## 1. 修改范围

| 层次 | 实现 |
| --- | --- |
| 构建约束 | 原始几何构行、行次序、参数、预处理和换基不变。沿用 D6J 的创建与精度选择。子步开始时从宿主取得上一步已提交的质心变换，采样关节两端的起始姿态 |
| 后端准备 | 沿用 D6W、D6H 的缓存与运动宽度判定。原生邻接在 SI 建立载荷前标记。选用 SOURCE32 的独占动态端以原版 FP32 顺序从已累积的力、力矩和当前逆惯量准备增量，复用显式、隐式世界和隐式刚体陀螺函数。宿主仍管理重力、阻尼、力的累积与清除 |
| 求解 | 复用位置、速度扫描和 Velocity Restart，保留位置运动速度和最终速度。交错世界维持原有效响应交换。D6 自身走 TGS 时仍由宿主 TGS 负责子步 |
| 连续积分 | 在双阶段位置速度生效后、最终速度恢复前，对独占 SOURCE32 动态端以原版 btTransformUtil::integrateTransform 计算三维质心和平移旋转。角速度阈值、小角展开、角运动限制、四元数左乘、归一化及旋转基生成均沿用原版实现。用宿主 proceedToTransform 一次提交，更新插值变换和世界逆惯量。其余刚体在宿主积分列表中处理，不重复推进 |
| 写回与连续性 | 在动作、后回调和关节缓存捕获前完成姿态提交，恢复速度阶段最终值。缓存签名区分新旧入口及两端宽度。D6V.read 暴露最后一次提交的实际状态。继续使用既有 D6L 保存恢复及受保护的子步回滚，旧归档格式保持不变 |

### 精度边界

D6V 采用显式调用。D6H.step、D6T.step 和宿主默认步进入口保留原有行为。独占 SOURCE32 策略只应用于有实际求解行和本次运动记录的动态端。相同刚体同时有高精度活动行、原生邻接约束时采用宿主宽度。接触和三方交错采用宿主积分。无关动态体、运动学目标、静态端和休眠对象继续按原有规则处理。原来严格双阶段对 CCD 等组合的限制仍在。

FP32 预测器单独编译，使用私有类型空间，以标量数组与双精度模块交换数据。生成时核验 D6 的 btTransformUtil.h 和 btRigidBody.cpp 两个固定源文件。源码安装不要求链接另一套公开 Bullet ABI。宿主的力累积、阻尼、公共惯量存储和下一帧的帧变换仍保留宿主约定。不能由本次验收推断任何三维业务场景都能与 FP32 逐位相同。

## 2. 原始数值标准下的结果

### 独立 D6 原版对照

每种配置实测 8 种模式、34 个用例、124 帧、356 行、8,396 个字段。原始数据见 [独立对照](worker9check/summary.json) 和 [日志](workercheck.log)。逐值相同以数值绝对差为零统计。

| 宿主和策略 | 顺序 8 相同 | 顺序 9 相同 | 超出原容差 |
| --- | ---: | ---: | ---: |
| float SOURCE32 | 8,396 | 8,396 | 0 |
| double SOURCE32 | 8,140 | 8,396 | 0 |
| double MIXED64 | 8,132 | 8,132 | 0 |
| double HOST64 | 7,936 | 7,936 | 0 |

原 double SOURCE32 的 256 个旋转基差异在这套对照中全部消除。每组位置和速度初始冲量各 356/356 相同。

### 连续场景与大规模预验

固定十二个场景，双阶段逐行 448 行、2,688 个字段。矩阵 96 组和压力 2 组均沿用历史输入与比较器。位置阈值 1e-5 m。阶段数据见 [逐字段对照](phase-comparison.csv)。

| 双精度宿主策略 | 位置 RHS 超差 | 速度 RHS 超差 | 位置与速度总冲量超差 | 通过组数 | 矩阵最大位置差 m | 256 关节位置差 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [SOURCE32](source32-grid/summary.json) | 0 | 0 | 0 | 96/96 | 4.76837e-7 | 2.32831e-9 |
| [MIXED64](mixed64-grid/summary.json) | 26 | 27 | 0 | 56/96 | 5.76985e-5 | 6.06624e-5 |
| [HOST64](host64-grid/summary.json) | 27 | 23 | 0 | 56/96 | 5.76985e-5 | 6.06624e-5 |

SOURCE32 位置和速度 RHS 各消除 22 个超差字段。原 limit_pair 超差已清零。2,678 个字段逐值相同，其余为 drive_twist_pair 的两类 RHS 各 5 个，最大绝对差 1.19209e-6，均通过原有逐字段容差。两阶段的累计冲量和上下界逐值相同。2,240 次行更新中 stored、storedDelta、applied 的差异均为零。其他中间运算仍可能有差异，见 [逐运算数据](source32/ops.json)。

SOURCE32 由 56/96 提升到 96/96，另有 1、256 两个压力项通过。三套策略每套覆盖 171,560 个关节帧，位置种子 689,130 个、速度种子 314,496 个，没有种子计数漂移。MIXED64、HOST64 的逐行阶段值及 98 条完整轨迹摘要与顺序 8 各自相同，其余差异主要集中在 limit_pair、lock_x_pair 与世界绝对位置。没有把双精度状态强制收窄成原版值。

### 用独立参考评估宿主精度

[512 步自由轴解析对照](evolution/evolution_double.csv) 采用质量 2、X 向锁定、Y 向重力和持续载荷、Z 向微小恒速，初始坐标为正负 2,048 m 和 512 m。步长 1/97 s。通过长双精度计算离散半隐式方法的闭式解。Y 方向参考为 y₀ + n h v₀ + n(n+1)h²a/2，Z 方向为 z₀ + n h v。每步验证两条 FP64 执行路径，SOURCE32 另按 FP32 的每次乘加顺序验证。

MIXED64 与 HOST64 对独立参考的最大 Y 位置差为 6.37e-13 m，最大 Z 位置差为 1.63e-11 m 以内，最大速度差低于 2.38e-13 m/s。SOURCE32 符合原版浮点演进，但在此坐标量级，微小 Z 运动每步被舍去，512 步后与解析参考相差约 0.005155 m。复现原版和高精度预测是两个独立指标。这个自由轴测试不能替代多关节系统的独立物理验证。

## 3. 功能与防回归证据

| 项目 | 实测结果 |
| --- | --- |
| 三维运动 | [单精度 163 帧](final/continuous/fp9motion_float.csv)，[双精度 489 帧](final/continuous/fp9motion_double.csv)。覆盖非二进制时间步、小角阈值、普通及高速旋转、转动惯量、持续力和力矩、阻尼及两种速度阶段模式 |
| 共享端 | 单精度 24 世界 72 步，双精度 48 世界 144 步。大坐标三轴、小增量、双 SOURCE32、两种注册顺序、原生 Point2Point 实际传力、无关刚体及运动学平台。见 [共享验证](final/continuous/fp9shared_double.csv) |
| 生命周期 | 两种宽度合计 72 条记录，12 次恢复，4 组批量与分步比较，4 次受保护子步回滚。含待施加载荷、禁用、休眠、唤醒、新旧入口切换、失败后重试。见 [状态验证](final/continuous/fp9state_double.csv) |
| 载荷 | [独立安装对照](loads.log) 覆盖无陀螺、显式、两种隐式陀螺与重力。两种宿主宽度的 SOURCE32 共比较 64 组输入的 1,152 个字段，差异为零 |
| 混合协议 | [补充场景](paired-routes/results.json) 16/16。原生传力、接触摩擦、分岛、运动学平台、三方交错种子、预算、回滚、精度切换均有运行记录 |
| 全量回归 | [常规](final/ctest.log) 184/184，[ASan 和 UBSan](checked/ctest.log) 184/184，六份新观测 CSV 跨构建相同。V1 每种宽度 55 项通过。旧接口 [196 条冻结轨迹](matrix/summary.json) 一致 |
| 安装 | [tree](continuous-tree.tests.log) 与 [public2](continuous-public2.tests.log) 各 93/93。SDK 为 Linux x86-64，完整源码构建需要固定依赖 |

首次保存恢复测试误把横向载荷造成的基底变化当作普通静态缓存命中，实际返回 D6_REUSE_BASIS_CHANGED。按运动基底使用条件开启 D6_REUSE_ALLOW_MOVING 后复测通过，没有修改拒绝逻辑。额外载荷和解析测试在主构建完成后单独链接同一安装，两条命令已纳入 replay.sh。交付审计核对这两条追加命令及全部实测源码散列。

## 4. 文件、边界与后续

- `host.h` 安装为 `include/d6v/host.h`。`extend9.py`、`advance32.cpp`、`CMakeLists.txt` 在独立构建树生成扩展。涉及 v1 的 state、world、advanced，v2 的 internal、core、host，以及隔离宿主的 btBackendPreparation、btSequentialImpulseConstraintSolver 和 btPhysXTgsDynamicsWorld。详见 [构建补丁](final/continuous/continuous.patch)。
- `fp9motion.cpp`、`fp9shared.cpp`、`fp9state.cpp`、`fp9layout.c` 为 SDK 示例和测试。`fp9loads.cpp`、`fp9evolution.cpp`、`loads9.py`、`evolution9.py` 为安装后的附加测试。场景对照使用 `compare9.py`、`experiments.py`、`grid.py`、`routes9.py`、`guard.inc`。
- `test.sh`、`client9.cmake`、`package9.py`、`audit9.py`、`replay.sh` 负责构建、复现及审计。[前检](before.log) 和 [后检](after.log) 已核对原 D6、bullet_p、既有构建配置和冻结依赖。无原仓修改、提交或推送。
- 本轮履行顺序 9 的连续状态合同。下一轮继续顺序 10 的关节链、独立岛和坐标平移对照。仍需区分原版舍入与真实约束误差。完整的四路专项、性能专项和全矩阵重审留在后续步骤。
