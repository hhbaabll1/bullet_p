# PhysX Fixed → Bullet：第 5 步

本实现以 `/home/ai/wangky/physics/PhysX` 的提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb` 为参照，主要对应 `physx/source/physxextensions/src/ExtFixedJoint.cpp` 的 `FixedJointSolverPrep`、`ExtConstraintHelper.h` 的 `prepareLockedAxes`/`computeJacobianAxes`，以及关节公共属性。新增的是可显式选择的 `PHYSX_FIXED_CONSTRAINT_TYPE` / `MULTIBODY_CONSTRAINT_PHYSX_FIXED`；Bullet 原有 `btFixedConstraint` 和 `btMultiBodyFixedConstraint` 的调用及默认行为未改。

## 已实现的类别行为

| 内容 | Bullet 适配 |
|---|---|
| 固定规则 | 每步生成 3 条平移等式行和 3 条转动等式行，锁定两端局部关节帧的相对位置与姿态。平移轴取 A 帧方向；先选择最短的四元数代表，再按 PhysX 公式生成转动 Jacobian 轴；180° 奇异点使用同源的 epsilon 修正。Fixed 没有该类别专属的限位、驱动或弹簧参数。 |
| 端点 | 刚体/刚体、刚体/世界、刚体/静态或运动学端；MultiBody 基座或连杆/世界、MultiBody/刚体、两棵 MultiBody 之间、同一棵 MultiBody 的不同连杆。至少一端须有可运动的刚体语义。 |
| 坐标帧 | COM-local、actor-local、world；actor→COM 偏置由应用的 resolver 给出。支持偏心锚点产生线力矩。 |
| 公共属性 | 启用状态、碰撞开关、自动唤醒、每端局部逆质量/逆惯量缩放、输出力/力矩、线力/力矩断裂阈值、断裂后 `repair`。断裂力矩以关节锚点计算，反馈力矩以 COM 计算。 |
| Bullet 求解 | 刚体使用顺序冲量求解器的扩展行；MultiBody 使用 Bullet 广义 Jacobian/惯量响应和 MultiBody 求解器。混合端点有双向冲量；同树连接先合成广义响应，保留交叉项。仅移植 Fixed 的分类、行构造和必要适配，不接入 PhysX PGS/TGS 求解过程。 |
| 生命周期 | `btPhysXFixedFactory` 根据应用稳定 ID 解析现有对象，提供 `canCreate/create/update/remove/removeObject/find`；维护碰撞忽略状态。更新不能更换约束 ID 或两端对象，换端点应移除后重建。调用者必须在销毁端点前移除引用它的约束。 |
| 保存/恢复 | 使用第 3 步的分类描述图；Fixed payload v1 为版本字节和 broken 字节。公共图存两端稳定 ID、坐标帧和公共属性；载入后由应用 resolver 重新建立运行时对象。 |

主要文件是 [`btPhysXFixedConstraint.h`](../../../src/BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h)、[`btPhysXFixedConstraint.cpp`](../../../src/BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.cpp) 和 [`btPhysXMultiBodyFixedConstraint.cpp`](../../../src/BulletDynamics/Featherstone/btPhysXMultiBodyFixedConstraint.cpp)。测试在 [`test_physx_fixed_constraint.cpp`](../../../test/PhysXFixedConstraint/test_physx_fixed_constraint.cpp)。

## 使用与边界

直接创建刚体类时，调用者把约束加入 Bullet world 并管理其生命周期。使用描述图时，先为真实对象分配稳定 ID，提供 `btPhysXFixedResolver`，再由 factory 创建或恢复。MultiBody 端点必须在目标 `btMultiBodyDynamicsWorld` 中，且对应基座/连杆必须注册 `btMultiBodyLinkCollider`；这是当前 Bullet island 分派可实际执行这些行的条件，factory 会明确拒绝缺少 collider 的端点。普通刚体端点也须已加入 world。

`.bullet` 旧版 world importer 不识别新增 Fixed 类别的 payload，应使用公共描述图保存/恢复本扩展。数值求解、ERP、迭代数与 PhysX 不保证逐步相同；PhysX 专有 PGS/TGS、GPU 分派和原生序列化格式不属于本次类别移植。

已运行的构建和测试见 [验证记录](validation.md)。步骤 2 的清单是移植前冻结的范围基线，原有 `planned_not_run` 字段不代表本步骤当前状态。
