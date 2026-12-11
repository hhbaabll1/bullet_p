# 接触迁移顺序 6　两种刚体柔顺法向接触

PhysX 5.6.1 标量 CPU TGS 的力式和加速度式柔顺法向共用现有刚体接触块、子步状态和写回。固定点流可独立运行硬／柔法向，也可同时求解 PATCH 切向与扭转摩擦。`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 均支持逐对选择 Bullet 或迁入的 TGS。迁入库可关闭 SDK 构建和运行。

## 约束构建

复用 `btPhysXContactMaterial`，负 `m_restitution` 的绝对值是隐式弹簧刚度，`m_damping` 是阻尼。负值配合 `BT_PHYSX_CONTACT_ACCELERATION_SPRING` 启用加速度式，负值且该位为零时启用力式。非负 `m_restitution` 继续使用硬法向与回弹。力式刚度和阻尼的单位分别为力／长度与力／速度，加速度式单位分别为 `s⁻²` 和 `s⁻¹`。 [原版材料接口](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/include/PxMaterial.h#L77)

形状／面材料可通过 `btCombinePhysXContactMaterials` 得到有效接触材料，也可直接提供解析后的值。固定源版在硬／柔材料混合时取负 restitution 和较大阻尼。力式与加速度式柔顺材料配对时，采用加速度式材料的刚度和阻尼。两端 `restOffset` 仍相加作为 `restDistance`，上限解析和原点流索引仍由 `btBuildPhysXContactFrame` 处理。 [原版材料组合](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowlevel/software/include/PxsMaterialCombiner.h#L72) · [公共输入与材料合同](contact-input-phase1.md)

## 后端准备

沿用源版 patch 相关顺序。法线和有效 restitution、静摩擦、动摩擦参与分组。标量准备从当前代表点取刚度、阻尼和弹簧模式。同一 patch 中仅改变阻尼或加速度标志的点会共用代表点的系数。点的位置、分离量、目标速度和上限逐行保留。 [原版 patch 分组](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFrictionCorrelation.cpp#L56) · [原版标量接触准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L546)

设 `s = separation - restDistance`、`h = dt / positionIterations`，`R` 是法向单位冲量响应，含冻结质量、世界逆惯量和逐端点质量／惯量缩放。`invR` 在 `R > 0` 时等于 `1/R`，否则为零。`c` 使用材料阻尼，正间隙且 `-relativeVelocity <= s / dt` 时置零。预测采用准备时的原始端点速度和力臂，角速度和运动学速度参与，点流设定的目标速度在后续行求解中应用。 [原版阻尼判定与 TGS 系数](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyContactPrepShared.h#L237)

```text
K = -restitution
a = h * (c + h * K)

                         力式                    加速度式
分母                     1 + a * R               1 + a
速度乘子                 a / 分母                 a * invR / 分母
分离量偏置系数           -h * K * R / 分母        -h * K / 分母
```

柔顺 patch 使用源版标量浮点偏置上界 `FLT_MAX`，端点 `m_maxDepenetrationVelocity` 继续用于同一接触块中的硬法向 patch。两种柔顺模式共用行结构、响应计算和冲量写回。 [原版柔顺 patch 偏置上界](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L576)

## 求解与写回

每轮从初始分离量加累计线位移、角位移并扣减目标速度对应的位移，得到当前行分离量。位置轮使用有符号分离量，速度轮将分离量下界设为零并沿用行的速度乘子。分离量偏置乘以 `invR` 得到冲量项，再加上速度误差乘速度乘子。累计法向冲量限制在 `[0, maxImpulse]`，使用增量更新两端速度。仅位置轮推进姿态。每个物理步重新准备软系数和初始冲量，PATCH 锚点仍可按原规则跨步复用。摩擦在同一轮读取柔顺法向实际产生的累计载荷。 [原版标量 TGS 法向迭代](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1525)

## 固定输入用法

构建有序接触帧后，使用 `btStepPhysXNormalContact` 解硬或柔顺法向。同一帧可含不同材料的点。若还要求解 PATCH，把同一帧交给 `btStepPhysXPatchContact`。分阶段调用使用现有 `btPhysXHardContactTgs` 的 `prepareNormal` 或 `preparePatch`，然后逐轮调用 `solveIteration`，每个位置轮后统一 `advance`。专用硬法向入口继续使用 `btStepPhysXHardContact` 或 `prepare`。 [已有 PATCH 用法与缓存](contact-patch-phase4.md)

```cpp
#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"

btConstraintStatus stepCompliantNormals(const btPhysXContactPairInput& input, btScalar dt,
    btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses)
{
    btPhysXContactFrame frame;
    const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
    if (!status.isOk()) return status;
    return btStepPhysXNormalContact(frame, dt, 4, 1, bodies, impulses);
}
```

例如给点的 `m_material.m_restitution` 和 `m_material.m_damping` 赋 `-1000` 和 `20`。应用层按模式选择该组数值的物理单位，设置或清除 `BT_PHYSX_CONTACT_ACCELERATION_SPRING`。输出沿用逐源点法向冲量，单位为质量乘速度。

## 同世界用法

把刚体加入世界后，通过 `world.getContactRouting()` 在子步之间设置。显式有效材料提供刚度、阻尼和模式。启用 PATCH 时还可设置两个端点的扭转半径。选中的流形由 TGS 生成法向及可选摩擦行，Bullet 缓存中的法向冲量字段接收反馈。

```cpp
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"

btConstraintStatus enableCompliantPair(btPhysXContactRouting& routing,
    btCollisionObject& a, btCollisionObject& b, bool acceleration, bool patch)
{
    btPhysXContactPairSettings settings;
    settings.m_overrideMaterial = true;
    settings.m_enablePatchFriction = patch;
    settings.m_material.m_restitution = -1000;
    settings.m_material.m_damping = 20;
    settings.m_material.m_staticFriction = btScalar(.6);
    settings.m_material.m_dynamicFriction = btScalar(.4);
    if (acceleration) settings.m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
    return routing.setPairBackend(a, b, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings);
}
```

**混合使用**时其他接触对可沿用 Bullet，包括由 Bullet 刚度／阻尼字段生成的柔顺流形。让其余合格刚体对也用 TGS 时，调用 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, patch)`，并继续给柔顺对提供逐对材料。未提供显式 PhysX 材料时，从 Bullet 流形读到的负回弹保持原有回退行为。带 Bullet 原生刚度／阻尼或定制 CFM／ERP 的流形继续走 Bullet。 [路由与运行时切换](contact-hybrid-phase3.md)

## 原版差异和后续范围

原版固定输入用 PhysX Immediate Mode 标量 CPU TGS 对照，覆盖静态、动态、运动学端点和刚体 PATCH。Bullet 运行世界仍负责碰撞检测、流形、默认材料及选择 Bullet 后端的接触和关节。顺序 7 的扩展接触也支持树 link 的两种柔顺法向，采用扩展路径的 CFM、去穿透和预测载荷规则。原版狭相、材料采样、PCM、CCD 和 SIMD 批路径留在后续范围。 [顺序 6 验收](../../test/PhysXContact/results/contact-compliant-phase6-20261203-v1/report.md) · [扩展柔顺法向](contact-articulation-phase7.md)
