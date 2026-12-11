# PhysX Revolute → Bullet：第 6 步

2026-11-18 更新：本页保留第6步 Bullet/MB 适配说明；当前 RB TGS、公共归档与 SDK 证据以 [ordinary-joints-tgs.md](../ordinary-joints-tgs.md) 为准。Revolute payload 新增可读旧 v1 的 v2 角状态，drive 行不参与 OUTPUT_FORCE/断裂反馈。

本实现参照 `/home/ai/wangky/physics/PhysX` 的提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，主要对应 `physx/source/physxextensions/src/ExtRevoluteJoint.cpp` 的 `RevoluteJointSolverPrep`、`ExtConstraintHelper.h` 的锁轴和角度限位行，以及 `physx/include/extensions/PxRevoluteJoint.h` 的参数语义。它新增可显式选择的 `PHYSX_REVOLUTE_CONSTRAINT_TYPE` 和 `MULTIBODY_CONSTRAINT_PHYSX_REVOLUTE`；原 Bullet `btHingeConstraint` / MultiBody 关节及默认求解流程保持原样。

## 完成范围

| 源类别/子规则 | Bullet 适配行为 |
|---|---|
| J-REV 基础铰链 | 两个关节帧的局部 X 是自由转轴。每步生成 3 条平移锁定和 2 条摆动锁定行；锚点偏离质心时构造相应线力矩。A/B 顺序决定有符号角度和驱动方向。无其他标志时只生成这 5 行。 |
| J-REV-LIMIT 硬限位 | `limitEnabled` 后，非等上下界生成 2 条单向角度行，分别约束下界和上界；仍在范围内时硬行保留，以响应下一步预测越界。越界且入射速度超过 `bounceThreshold` 时应用 `restitution`。等上下界时转为第 6 条锁转动等式行，并跳过驱动及普通限位行。 |
| J-REV-LIMIT 软限位 | `stiffness` 或 `damping` 非零时只在违反相应界限后生成柔顺行；采用 Bullet 求解行的弹簧/阻尼系数及 CFM。上下界要求在 `(-2π, 2π)`，允许相等。`extendedLimits` 用逐步展开的转角支持跨 ±π 的限位；调用者的仿真步间转角应小于 π 以避免周数歧义。 |
| J-REV-DRIVE 速度驱动 | `driveEnabled` 时多生成 1 条速度行。支持目标速度、非负上限、正的齿轮比，以及 `driveLimitsAreForces` 对力矩上限乘以步长的转换；默认该标志为 true，与 PhysX 约束默认值一致。驱动在角度已锁定时不生效。 |
| J-REV-FREESPIN 自由超速 | `freeSpin` 随驱动开启：正目标速度禁止反向制动冲量，负目标速度禁止相反方向的制动冲量；目标为 0 时仍可制动。 |
| 公共属性 | 启用、碰撞开关、唤醒、两端局部逆质量/逆惯量缩放、关节反馈、断裂阈值及修复；COM-local、actor-local、world 关节帧。`getAngle()` 返回最近一次行准备后的 B 相对 A 转角，`getVelocity()` 返回当前相对角速度的模，后者遵循 PhysX 源实现。 |
| 对象与求解 | 刚体/刚体、刚体/世界，以及 MultiBody 基座或连杆/世界、MultiBody/刚体、跨树和同树端点。刚体行交给 Bullet 顺序冲量求解器，MultiBody 行交给 Bullet 广义 Jacobian/惯量响应；同树保留交叉响应。 |
| 生命周期与保存 | `btPhysXRevoluteFactory` 通过稳定对象 ID 的描述图创建、更新、移除、按对象清理并维护碰撞忽略关系。专属 payload v1 含版本、断裂状态、5 个标志和 9 个参数；重新载入时由应用的 resolver 关联现有对象。 |

主要实现：[`btPhysXRevoluteConstraint.h`](../../../src/BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h)、[`btPhysXRevoluteConstraint.cpp`](../../../src/BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.cpp)、[`btPhysXMultiBodyRevoluteConstraint.cpp`](../../../src/BulletDynamics/Featherstone/btPhysXMultiBodyRevoluteConstraint.cpp)。专项测试：[`test_physx_revolute_constraint.cpp`](../../../test/PhysXRevoluteConstraint/test_physx_revolute_constraint.cpp)。

## 使用要点与边界

直接使用时先创建两个物体及关节帧，例如 `btPhysXRevoluteConstraint(worldFrame, bodyB, bodyBLocalFrame)`，配置 `btPhysXRevoluteParameters`，调用 `setParameters`，再调用 `world.addConstraint`。`worldFrame` 是 A 帧；此例中 B 沿世界 X 正向旋转产生正角度。若 A 是刚体而 B 是世界，角度及驱动符号相反。每步由类生成行，Bullet 求解器执行这些行；用户配置的是关节对象及规则，不直接拼装求解行。

MultiBody 使用 `btPhysXMultiBodyRevoluteConstraint`，或通过描述图及 factory 创建。factory 要求端点已在目标 world；MultiBody 基座/连杆需注册 collider，否则 Bullet 的 island 分派不会执行该约束。更新描述图时不能更换 ID 或端点；换端点应移除后重建。调用方应在销毁任一端点前移除约束。

`extendedLimits` 的跨周计数以每次准备求解行时观测到的姿态增量为准，不能从单帧四元数恢复丢失的整周；改变关节帧或此标志会重新初始化计数。旧 `.bullet` world importer 不认识新增类别的 payload，应使用第 3 步的描述图保存/恢复。这里只移植 Revolute 的分类、参数/行语义和 Bullet 必需支撑；PhysX PGS/TGS/GPU 求解器、原生序列化和逐步完全相同的数值轨迹不在此实现中。软限位的系数是 Bullet 适配，源参数语义一致，但有限迭代下不会保证与 PhysX 相同的响应数值。

构建和测试结果见[验证记录](validation.md)。
