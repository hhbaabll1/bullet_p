# PhysX CPU TGS 源版基准与验收矩阵

> 2026-12-15 更新见[三板块复核顺序 13](native-complex.md)。原 33 场仍通过，复杂场景每精度每路另计 8,800 帧。25 项新增路由与行为检查均通过。两精度全 TGS 对原版各通过 9/12，严格报告退出值为 3。

> 2026-12-15 更新见[三板块复核顺序 12](native-import-sdf.md)。外部 SDF 导入的 85 项专项含 20 项独立原版对照。四套配置分别通过 1,968、1,722、1,563、169 项。两种精度各 33 份场景轨迹与顺序 9、10 的结果相同。

> 2026-12-15 更新见[三板块复核顺序 9、10](native-events-capacity.md)。四套配置分别通过 1,883、1,637、1,478、164 项。新增 142 项，单精度另扩大至所有原版报告对照。两精度各 33 个三路场景轨迹与顺序 7、8 相同。

> 2026-12-15 更新见[三板块复核顺序 7、8](native-forces-disable.md)。本轮新增 49 项项目用例、19 项 SDK 对照。四种配置分别通过 1,741、1,470、1,336、140 项。两个精度的 33 个三路场景均通过，轨迹与上轮相同。

> 2026-12-15 更新见[三板块复核顺序 5、6](native-mass-friction.md)。树关节摩擦的双精度累计误差降至 0.000060014，单、双精度均通过 33/33。已注册 link 支持步间修改质量、主惯量和局部质心。加速度与反力按独立累计的求解器速度增量读回。下文保留该阶段的历史结果。

> 2026-12-15 [最新三板块复核和执行顺序](native-reaudit.md)按 Sheet1 实际行号区分原生、复用、配置和源版未提供的功能。下方早期计划保留为历史记录。最新对照包含 89 项新增检查，跨精度树关节摩擦仍有一例未达到统一累计门槛。

> 2026-12-15 同场景三路复核见[顺序 17](native-three-path.md)。33 个场景共用输入，混合与全 TGS 的求解路由均已核验。按统一累计冲量阈值，单精度全 TGS 对原版通过 33/33，双精度通过 32/33，剩余树关节摩擦近静止段的差异。

> 2026-12-15 更新。参见[顺序 16 · Articulation 缓存与动力学查询](native-articulation-cache.md)。固定／浮动根的步边界状态、加速度、传入力、残差、矩阵、广义力、正逆动力学及浮动根质心动量已验收。90 个专项含 72 个 SDK 对照，覆盖独立 TGS 与同世界混用。

> 2026-12-15 更新。参见[缺项顺序 15](native-cpu-policy.md)。启用 CPU 策略后两个集成世界共用原生宽相接入、整岛合批、分区、外力时序、树接触次序和场景统计。148 项专项包括 29 个真实 PhysX CPU TGS 对照。下文关于宽相、岛和图分批的描述保留原阶段记录。

> 2026-12-15 更新。两个集成世界已按实际子步分发断裂、触发和接触报告。多轮 CCD、actor 对额外数据和 25 个 SDK 对照见[缺项顺序 14](native-report-timing.md)。下文保留各阶段验收时的记录。

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

> 2026-12-15 更新。原生 CPU 场景现支持 PCM 与非 PCM 两种狭相。创建选项、局部缓存失效及独立 SDK 对照见[缺项顺序 12](native-contact-legacy.md)。下文保留原阶段记录。

> 2026-12-14 更新。逐叶设置和过滤见[缺项顺序 10](shape-pair-lifecycle.md)，原生高度场、ConvexCore、Custom、SDF 网格与双路径验收见[缺项顺序 11](native-contact-geometry.md)。下文保留原阶段的验收记录。

本次基线于 2026-12-09 在 4090 的 `/home/ai/wangky/physics/bullet_p` 采集。参照为 `/home/ai/wangky/physics/PhysX` 的 PhysX 5.6.1，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。工作簿《约束分类_标红.xlsx》取 `Sheet1` 的 A2:C41，读取时的 SHA-256 为 `F80DA85AA82F344DDB27E3836F492BB03FFA83EF11A5809F715FFE24D12D9400`。表外义务来源为源版公开接口和实际 CPU 分派。 [类别清单](inventory/classification-matrix.md) · [参数合同](inventory/parameter-contracts.md) · [对象组合](inventory/object-matrix.md)

## 固定基线与协议

本轮独立结果位于 [4090 结果目录](/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-native-parity-20261209-pLJUYF)。`baseline/` 保存源版提交、工作区差异、静态库和目标源码 SHA-256、CMake／CTest 命令、原始日志、JUnit 和各组退出状态。构建目录同名，`before.tar` 保存普通关节相关源码、测试和接手文档的改前快照。基线为 Release 双精度，原生场景几何和三个 SDK oracle 开启，PhysX SDK Revolute 桥关闭。

| 证据组 | 修改前 | 关键验证 |
| --- | --- | --- |
| `ordinary` | 18/18 | 八类同链、与 Bullet 共享刚体、路由切换、反馈、断裂及归档。 |
| `articulation` | 47/47 | 树内五种关节与内部项、整树响应、两类腱和 Mimic，独立与混合入口。 |
| `contact` | 63/63 | 硬／柔法向、PATCH、扭转、扩展端点、原生场景构建和双路径场景。 |
| `sdk` | 51/51 | Articulation 和接触的固定输入与刚体独立场景对照。 |
| `operator` | 90/96 | 普通关节每帧同步两端刚体初态，关节相位各自演化。 |
| `rollout` | 94/96 | 普通关节仅共享初态，随后分别独立积分。 |
| `matched-rack` | 2/2 | 源版相位与顺序定位用诊断，单独保存。 |

普通关节 SDK 对照均为 120 帧、`dt=1/120 s`、8 次位置和 2 次速度迭代，保留测试源码既定判据。`P`、`V`、`Q` 和 `W` 分别为最大位置、速度、四元数差范数和角速度差，四元数取符号等价的最小差。记录逐帧反力、反力矩和累计线冲量差。

| 模式 | P | V | Q | W | 力或冲量 | 力矩 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 同输入单帧算子 | < 5e-6 m | < 0.001 m/s | < 5e-6 | < 0.002 rad/s | 最大反力差 < 0.05 N | < 0.01 N·m |
| 独立轨迹 | < 0.002 m | < 0.03 m/s | < 0.002 | < 0.03 rad/s | 累计线冲量差 < 0.01 N·s | < 0.2 N·m |

基线失败为独立轨迹 Distance `offset`、`damping`，以及同输入 Gear `hard`、`negative`、`wrap`、`d6_reference` 和 RackAndPinion `negative_ratio`、`offcenter`。诊断复用 SDK 相位或改变试验行顺序时，另用诊断组进行记录。 [项目对照源码](../../test/PhysXPrismaticConstraint/test_ordinary_joint_native.cpp)

## 按三阶段和两条路径验收

| 板块与能力 | 构建和准备 | 求解与回写证据 | 双路径基线 |
| --- | --- | --- | --- |
| 普通刚体八类，表 2–15 行 | `Ext*Joint.cpp` 对照类别帧、轴、限位、驱动、比例、相位。按 `DyConstraintSetup.cpp` 和 `DyTGSContactPrep.cpp` 核对排序、有效质量、bias 和限幅。 | `OrdinaryJointTgs_`、`OrdinaryJointNativeOperator_`、`OrdinaryJointNativeRollout_`。校验运行时路由、共享刚体、累计冲量、反馈和保存。 | 普通刚体端点已通过功能回归，严格数值差异按上述 8 例追踪。 |
| Articulation 树内，表 16–26、31–36 行 | `PxArticulationJointReducedCoordinate`、`DyFeatherstoneArticulation.cpp` 与 `DyFeatherstoneForwardDynamic.cpp`。检查固定／浮动根、帧和活动轴、armature、CFM、整树单位响应和内部约束准备。 | `PhysXArticulation(State|Tgs|Hybrid|Rotation|Internal|Couplings|Acceptance)_` 和对应 `Native_` 组。 | 独立 TGS 和同世界混合均有项目与 SDK 专项证据。 |
| 接触，表 38–40 行 | `PxShape`、`PxsMaterialCombiner`、`Gu` CPU PCM、`DyTGSContactPrep.cpp`。检查端点、材料与点流、法向及 PATCH 锚点、扭转行、刚体和树响应。 | `PhysXContact(Input|Scene|Hybrid|Acceptance)_`、`PhysX(HardContactTgs|PatchContactTgs|ExtendedContactTgs)_` 和 SDK 原生组。 | 已支持形状和响应均有混合和全合格对 TGS 证据。 |

**混合验收**要求同一世界同一步有 Bullet 行与迁入的 TGS 行，对共享端点核对速度交换和一次姿态推进。**全 TGS 验收**要求已选关节和接触都进入指定 TGS 后端，核对 Bullet 行数、接触回退、行数与写回。顺序 17 已用 `btPhysXArticulationDynamicsWorld` 在同一物理场景内验证普通关节、Articulation 和接触同时全 TGS，并对照混合与 SDK。覆盖及限制见[同场景验收](native-three-path.md)。

## 顺序 1 登记的历史待补项

| 缺项 | 构建 → 准备 → 求解的验收项目 | 源版参照 |
| --- | --- | --- |
| 表 27–30 行和表外的普通关节 link 端点及坐标引用 | 八类关节的 link–世界、link–刚体、同树闭环及跨树连接。Gear/Rack 的 Revolute／Unwrapped 与 Prismatic X 引用、稳定 ID 和相位恢复。用整树响应准备扩展 1D 行，核对同树交叉响应、跨树冲量和反力。 | `ExtJoint.h`、`ExtGearJoint.cpp`、`ExtRackAndPinionJoint.cpp`、`DyTGSContactPrep.cpp` |
| 三块同场调度 | 相同场景含普通关节、树内部行及接触，逐实例／逐对切换。检查共同时间步、位置和速度迭代次序、混合共享端点、全 TGS 的零 Bullet 活动行和零意外回退。 | `DyTGSDynamics.cpp`、`ScScene.cpp` |
| 通用约束、运行时操作与反馈 | connector／shader 行和参数更新，运行时换端点、断裂事件、引用失效和恢复。原生通用行同时贯通 Bullet 与 TGS 适配。 | `PxConstraint.h`、`PxConstraintDesc.h`、`PxSimulationEventCallback.h` |
| 刚体及树的运行状态 | 轴锁、零质量／主惯量、逐对象限速和迭代、运行时基座选项及逐 link 阻尼／限速／重力。验证各种激活状态、唤醒、恢复和反馈状态。 | `PxRigidBody.h`、`PxRigidDynamic.h`、`PxArticulationReducedCoordinate.h`、`DyTGSDynamics.cpp` |
| 树缓存与查询 | 步边界派生状态、加速度、残差、质量矩阵和稠密 Jacobian、广义力与逆动力学，分别对照固定和浮动根。 | `PxArticulationReducedCoordinate.h`、`DyFeatherstoneInverseDynamic.cpp` |
| 逐形状和几何构建 | 逐叶偏移／扭转／触发器、过滤和几何失效。专用高度场、ConvexCore、Custom、SDF 及允许的网格组合，记录点、法线、分离、逐面材料和 solver 响应。 | `PxShape.h`、`PxFiltering.h`、`GuPCMContact*HeightField.cpp`、`GuContactMeshMesh.cpp` |
| 非 PCM 和 sweep CCD | Legacy 接触分派及缓存策略。分别对照离散、投机、sweep、多次推进及线性 sweep 加角向投机组合，核对 TOI、CCD 摩擦／冲量和事件。 | `PxcNpBatch.cpp`、`PxRigidBody.h`、`PxSceneDesc.h`、源版 CCD 场景实现 |
| 过滤、报告与 CPU 场景策略 | 生命周期、重过滤、删除标记、前后速度和接触时刻姿态。对照宽相／岛与分区、求解次序、稳定化、外力时序、增强确定性、残差和分块数值。 | `PxFiltering.h`、`PxSimulationEventCallback.h`、`ScScene.cpp`、`DyTGSDynamics.cpp` |

分类中的 D6 配置、平面组合、通用多项式等式、双腱硬等式、腱干摩擦及载荷相关滚动摩擦按源版能力记录。原生 CPU 接触、树内项和普通关节全量验收沿用上表的实际对象和场景范围。

## 顺序 2 的实现与使用

| 层次 | 本轮变更 |
| --- | --- |
| 约束构建 | Distance 在源版算术模式使用浮点帧点、方向归一化和限位误差。Gear 和 RackAndPinion 通过 Revolute／D6 读取保留的输入四元数，按 `ExtJoint.h` 的浮点相对旋转和 twist 规则采样。两类传动仍各自累计相位。 |
| 后端准备 | 普通关节共用源版 float 算术入口，按 `DyTGSDynamics.cpp` 的四元数成基和对称张量变换生成平方根惯量。沿用公共 prepared row、预处理、质量缩放、冲量界、反馈和关节归档。 |
| 求解 | 保存平方根惯量空间的角速度、累计位移和相对四元数，在位置子步推进，按原版的行运算次序更新冲量。准备后先解动态刚体对，再解静态／运动学端点行。混合时从 Bullet 导入速度变化，发布 TGS 更新，共用刚体推进一次。 |

`btPhysXTgsDynamicsWorld` 默认沿用 Bullet 构建精度。需要按固定源版算术复现普通关节时，在步边界启用 `setTgsNativeFloatArithmetic(true)`。双精度 Bullet 构建也可选择该模式。混合时保持现有逐关节 `setConstraintBackend` 用法，全普通关节 TGS 时将参与关节均路由到 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`。

```cpp
world.setTgsNativeFloatArithmetic(true);
body.setCenterOfMassPose(position, quaternion);
world.setConstraintBackend(&joint, BT_CONSTRAINT_BACKEND_PHYSX_TGS);
```

`setCenterOfMassPose` 可用于导入初态或重放状态。它保留调用方的四元数分量供关节采样，Bullet 碰撞与惯量更新继续使用同一刚体的变换矩阵。现有 `setCenterOfMassTransform` 入口继续可用。`btRigidBody` 的内存布局发生变化，库与应用需一起重新编译。原生数学使用仓库内固定版本的内联头文件，已验证关闭场景几何和 SDK oracle 时可编译和执行。

### 修改文件

| 层次 | 文件 |
| --- | --- |
| 类型构建 | `src/BulletDynamics/ConstraintSolver/btDistanceConstraint.{h,cpp}`、`btPhysXCouplingConstraint.cpp`、`btPhysXRevoluteConstraint.{h,cpp}`、`btPhysXD6Constraint.{h,cpp}`、`btPhysXJointGeometry.h`、`btPhysXSphericalConstraint.cpp` |
| 刚体状态、准备和求解 | `src/BulletDynamics/Dynamics/btRigidBody.{h,cpp}`、`btPhysXTgsDynamicsWorld.{h,cpp}`、`btPhysXTgsNativeMath.h`、`src/BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h`、`src/BulletDynamics/CMakeLists.txt` |
| 专项测试 | `test/PhysXPrismaticConstraint/test_ordinary_joint_native.cpp`、`test_ordinary_joint_tgs.cpp`、`CMakeLists.txt` |
| 基准与接手 | `docs/physx-integration/native-cpu-tgs-validation.md`、`HANDOFF.md`、`inventory/ordinary-rigid-tgs-status.json` |

### 整改结果

按原协议与阈值重跑。逐帧同输入只将刚体姿态和速度传入生产入口，传动相位由两端实现各自更新。独立轨迹只共享场景初态。诊断组单列于 `diagnostics/` 和各次 `matched-rack` 日志。

| 原失败组 | 最大四元数差范数，改前 | 最大四元数差范数，改后 |
| --- | ---: | ---: |
| Distance `offset` | 4.39e-2 | 1.53e-7 |
| Distance `damping` | 4.59e-3 | 1.23e-7 |
| Gear 四例 | 1.72e-5 | 1.23e-7 |
| RackAndPinion 两例 | 2.52e-5 | 9.92e-8 |

在双精度构建的源版算术路径，两个 Distance 用例逐帧位置、线速度及角速度与 SDK 输出一致。Gear 四例的对照相位误差为 0。原始反馈、反力矩、累计线冲量差及逐帧输出保存在结果目录。 [八项定量日志](/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-native-parity-20261209-pLJUYF/validation-IoYTUP/double/closed-cases.log)

| 改后验证 | 结果 |
| --- | --- |
| 双精度普通关节及原接入回归 | 97/97，含八类同链原生算术与混合模式用例 |
| 双精度 Articulation、接触 | 47/47、63/63 |
| 双精度 Articulation 与接触 SDK 对照 | 51/51 |
| 双精度普通关节 SDK 同输入、独立轨迹 | 96/96、96/96 |
| 无 SDK 单精度普通关节及原接入回归 | 97/97 |
| 单精度普通关节 SDK 同输入、独立轨迹 | 96/96、96/96 |
| ASan／UBSan 普通关节和 Distance | 37/37 |

[完整结果、命令与 JUnit](/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-native-parity-20261209-pLJUYF/validation-IoYTUP)

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/ordinary-native-parity-20261209-pLJUYF/after-double
"$CTEST" --test-dir "$BUILD" --no-tests=error --output-on-failure -R '^OrdinaryJointNative(Operator|Rollout)_'
"$CTEST" --test-dir "$BUILD" --no-tests=error --output-on-failure -R '^OrdinaryJointTgs_eight_joint_world(_native_float)?$'
```

这次对齐限于现有普通刚体 CPU 1D TGS 和已测范围。Bullet 继续承载世界、宽相和岛管理，以及选择 Bullet 后端的行。项目采用标量和向量算术的组合，完整原版约束图分批、Articulation link 的扩展普通关节行、三板块统一调度仍按后续顺序接入。
