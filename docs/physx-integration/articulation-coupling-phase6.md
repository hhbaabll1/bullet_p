# Articulation 树内耦合与腱

顺序 6 接入 PhysX 5.6.1 的 CPU TGS 原生 Mimic、Fixed Tendon 与 Spatial Tendon。参照提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。三类共用现有整树因子、冻结的世界坐标响应与 TGS 子步。

## 约束构建

`btPhysXArticulationCouplings` 保存同一棵树内的三类描述，link 0 为基座。用 `tree.setCouplings(description)` 原子替换，空描述移除全部耦合。无效描述返回错误并保留前次配置。更改使正在准备的帧失效，步间更新可继续使用原 Bullet 端点绑定。

| 类别 | 参数与拓扑 |
|---|---|
| Mimic | 两个不同的活动入树轴，可跨分支、混合线轴与角轴，或引用同一球形关节的两个轴。关系为 `qA + ratio*qB + offset = 0`，`ratio` 可正可负且须非零。频率与阻尼比均为正时使用柔顺模式。 |
| Fixed Tendon | 节点 0 为反力根 link。其余成员须沿实际 articulation 的直接父子链连接，可分支。每个成员引用一个活动轴。`coefficient` 衡量长度、速度，`recipCoefficient` 独立缩放该成员冲量。任一系数可为零。全腱使用一个静止长度和一组上下界。 |
| Spatial Tendon | 节点 0 为路径根，每个其他节点引用同一树内的 link 和上游节点。路径可跨树分支，每个叶节点定义一个子腱及各自的静止长度和上下界。 |

两种腱的刚度、阻尼、长度偏移与限位刚度均由 `m_spring` 设置。长度可为有符号合成坐标。启用限位刚度时提供有效上下界。默认范围使用 PhysX 的未设置值。节点数组中父节点应出现在子节点之前。

空间腱附着点的 `m_offsetFrame` 默认为 `BT_CONSTRAINT_ACTOR_FRAME`，使用固定版本 `createAttachment` 的构造转换。源版的 COM 偏移为 `comLocalPose * offset`。`BT_CONSTRAINT_COM_FRAME` 直接保存 COM 局部偏移，对应固定版本 `setRelativeOffset` 实际写入的量。

## 后端准备

- Mimic 把 `[1, ratio]` 作为同一次广义试探冲量。投影整树速度响应得到 `J M⁻¹ Jᵀ`，包括同链、跨分支与浮动基座交叉项。硬约束使用 TGS 的位置偏置。柔顺约束按频率、阻尼比和有效惯量计算位置阶段 ERP 与 CFM。
- 固定腱复用内部关节轴和锚点 Jacobian。每支从第一根活动关节建立根端反力方向，成员读取自身关节坐标。父子 link 及 armature 参与响应。
- 空间腱从帧初几何冻结两端 Jacobian。根端取首段方向，叶端取末段方向与 COM 力臂。中间附着点贡献路径长度。源版以 0.001 为末段方向阈值，短于该值或重合时叶端方向为零。

两种腱共用隐式弹簧和长度限位系数。PhysX CPU TGS 使用原始单位冲量响应求这些系数，内部关节行仍使用阶段 5 的 link CFM 规则。

## 约束求解

每轮顺序为 Spatial Tendon、Fixed Tendon、Mimic，然后处理关节摩擦、驱动与限位。

- 空间腱用当前子步的 link 位姿更新每条根到叶路径。长度为根系数乘偏移，加各段距离乘该段子节点系数。每个叶节点依冻结行向根、叶两端施加冲量。
- 固定腱对全腱成员的长度误差、越界误差及速度按成员数取均值。根节点定位反力，活动成员分别计算冲量和施力系数。用一次整树响应提交该腱的所有成员冲量。根行投影速度的算法沿用固定版本 CPU 实现。
- Mimic 在位置阶段校正当前广义坐标误差。速度阶段只校正相对速度，硬式和柔顺式都使用纯速度行。两轴冲量保持原比例，随整树响应双向传播。

两种腱的累计冲量在帧初准备时重置。步边界归档保存耦合顺序、连接拓扑、逐轴和逐叶参数以及树状态。开启原生关节默认值的树使用 `BTPXART5`，兼容模式的带耦合树使用 `BTPXART4`。 [默认模式与兼容用法](articulation-native-acceptance.md)

## 清单覆盖

| 清单 ID | 对应专项 |
|---|---|
| `C-MIMIC-HARD` | 解析交叉响应、正负比例、同树跨分支及同球形关节不同轴的原版动态对照 |
| `C-MIMIC-SOFT` | 解析频率和阻尼比、速度阶段行为、浮动树原版对照 |
| `C-FIXED-LENGTH`、`C-FIXED-RESPONSE` | 分支合成长、带角轴和线轴的整树响应、两种独立系数及零值 |
| `C-FIXED-LIMIT` | 解析全腱上下界、独立长度弹簧与限位刚度、原版轨迹 |
| `C-SPATIAL-GEOMETRY`、`C-SPATIAL-FORCE` | 多叶路径、移动中间点、根叶受力与 COM 力臂、两条附着偏移入口 |
| `C-SPATIAL-LIMIT` | 逐叶静止长与上下界、带符号路径长度和重合末段 |

## 使用

示例假设 link 1 的 `X` 轴和 link 2 的 `TWIST` 轴活动。线角混合时，比例负责两种坐标的单位换算。

```cpp
btPhysXArticulationCouplings description = tree.getCouplings();
btPhysXArticulationMimicJoint mimic;
mimic.m_a = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_X);
mimic.m_b = btPhysXArticulationAxisRef(2, BT_CONSTRAINT_TWIST);
mimic.m_ratio = btScalar(-0.08);
description.m_mimicJoints.push_back(mimic);
const btConstraintStatus status = tree.setCouplings(description);
// Check status before stepping the tree.
```

固定腱和空间腱分别添加到 `description.m_fixedTendons` 与 `description.m_spatialTendons`。完整示例在 `test/PhysXArticulationState/test_physx_articulation_couplings.cpp` 和原版对照测试。

- 独立路径使用 `btPhysXArticulationTgs::step(tree, dt, input)` 或分阶段接口。
- 同世界混合使用 `btPhysXArticulationDynamicsWorld::addArticulation(tree, input)`。用 `getArticulationView(tree)` 取得外部 Bullet 行端点。Bullet 冲量回传后执行树内耦合。Bullet 的后续迭代再次改写这棵树的速度时，会再求解一次内部速度迭代。

## 源版差异与边界

PhysX 用递归传播和延迟冲量。当前实现对每组冲量复用整树因子，即时更新 link 与广义速度。较大树的计算开销待单独评估。参数、拓扑通过整份描述在步间替换，当前树使用既有激活与步进调度。混合中的碰撞、接触法向、接触摩擦和外部 Bullet 约束仍由 Bullet 负责。外部闭环约束、附加链接、PhysX 接触和车辆属于后续迁移。

固定版本代码见 [Mimic 响应](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyArticulationMimicJoint.cpp)、[隐式柔顺算子](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h)、[两种腱与内部调度](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp)、[腱 API 与偏移](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/physx/src/NpArticulationTendon.cpp)。

## 复现

打开 `BUILD_UNIT_TESTS` 后构建下列目标。原版对照另需 `BUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON`、`PHYSX_SOURCE_ROOT` 和对应 PhysX CPU-only release 库。

```bash
cmake --build "$BUILD_DIR" --target Test_PhysXArticulationCouplings Test_PhysXArticulationHybrid
ctest --test-dir "$BUILD_DIR" --output-on-failure -R '^PhysXArticulation(Couplings_|Hybrid_coupled_rows$)'
cmake --build "$ORACLE_BUILD_DIR" --target Test_PhysXArticulationStateNative
ctest --test-dir "$ORACLE_BUILD_DIR" --output-on-failure -R '^PhysXArticulationCouplingsNative_'
```

4090 v2 正式回归为双精度 136/136、单精度 39/39、ASan／UBSan 65/65、原版 PhysX 对照 29/29。 [执行命令、原始日志与轨迹误差](../../test/PhysXArticulationState/results/articulation-coupling-phase6-20261202-v2/report.md)
