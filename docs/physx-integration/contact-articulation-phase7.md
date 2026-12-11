# 接触迁移顺序 7　Articulation 扩展接触

PhysX 5.6.1 标量 CPU TGS 扩展接触覆盖迁入树的根和子 link。可使用 link–刚体（动态、静态、运动学）、同树 link–link 和跨树 link–link。固定点流和 `btPhysXArticulationDynamicsWorld` 共用法向与 PATCH 接触块，涵盖硬法向、力式和加速度式柔顺、切向及扭转摩擦。

## 约束构建

复用有序 `btPhysXContactFrame`、有效材料、间隙、点目标、冲量上限、缩放及扭转半径。迁入 link 使用 `BT_PHYSX_CONTACT_ARTICULATION` 和 `btConstraintObjectRef(tree.getId(), BT_CONSTRAINT_MULTIBODY_LINK, link - 1)`。树 API 的根索引为 `0`，对象引用的根索引为 `-1`。法线仍从端点 1 指向端点 0，位置及力臂以世界坐标和 link COM 为准。两个对象对中的 link 可引用同一个已开始的树步骤。同一树 ID 对应一个求解状态。 [公共接触合同](contact-input-phase1.md)

运行世界在 Bullet 流形上解析实际注册的 link、树 ID 和 COM 状态。`setLinkCollisionShape` 配置碰撞形状。需要同树接触时，在步间调用 `setArticulationSelfCollision(tree, true)`，随后使用 Bullet 的分组、屏蔽和父子过滤。手动固定点流直接指定参与的两端。

## 后端准备

- 使用已有整树因子计算 link 端的线／角单位冲量响应，支持逐端点线／角缩放。刚体端使用冻结的质量和世界逆惯量。内部关节与扩展接触共用按需计算的 link CFM，接触对取两端 CFM 的较大值。响应正时，法向用 `1 / (R + CFM)`，扩展摩擦的有效响应还须超过源版浮点 epsilon。 [原版端点响应](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L273) · [原版法向准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L818)
- 同树端点的行分母和块内局部速度更新沿用源版的逐端独立响应。块结束后由整树因子同时消费两端冲量，此时包含两端的交叉响应。跨树则向每棵树分别提交。 [原版块回写](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L3278)
- 延用硬法向的预测与回弹，以及两种柔顺模式的隐式系数。扩展路径的硬／柔法向都使用端点给出的去穿透速度上界。来源于原始相对速度与整步分离量的预测冲量，每 patch 取逐点非负预测值的平均值再乘 `0.25`，作为摩擦载荷下界。实际法向冲量仍逐点限幅。 [原版扩展 patch 准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1055)
- PATCH 复用锚点与缓存。扩展切向行用当前 patch 代表点的目标，锚点偏置为 `0.8 / positionDt`。禁用强摩擦和接触流目标仍影响旧锚点导入，新锚点按源版扩展路径准备偏置。单锚点扭转的有效半径使用最深原始分离量，扭转行目标为零。 [原版扩展 PATCH 与扭转准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1137)

## 求解与写回

在同一接触块内按法向、切向、扭转迭代，摩擦读取实际法向冲量总量和预测下界中的较大者。树的子步线位移用 link COM 的累计位移，角位移用逐步积分的世界角速度。准备期间保存树步骤版本，要求同一时间步和迭代次数。每轮先读取两端当前速度，累加该块产生的空间冲量，校验两端响应后再写回整树。相邻接触块和内部约束能够读取已有的速度变化。正常完成后使用共用的逐点法向、逐锚点切向、逐 patch 扭转及缓存反馈。扭转行施加角冲量，整树耦合响应也可能改变各 link 的线速度。 [原版扩展接触迭代](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L2879) · [原版树子步运动](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L1114)

## 固定输入用法

准备 `btPhysXTgsContactBody` 时，刚体引用已初始化的 `btPhysXTgsRigidBody`，link 引用已 `begin` 的 `btPhysXArticulationTgs`。`prepareNormal` 包含硬和柔顺法向，`preparePatch` 同时准备摩擦。`solveIteration` 的两个指针按帧端点顺序传入，树端传空指针。若两端为同树 link，两端都引用同一个 `btPhysXArticulationTgs`。每轮对各唯一树调用一次 `startIteration`、求解所有相关接触块、再调用一次 `endIteration`。刚体仅在位置轮后统一 `advance`，最后调用各树的 `finish` 并写回反馈。下面的示例采用端点 0 为树 link、端点 1 为静态刚体的有效帧。

```cpp
#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"

btConstraintStatus stepLinkStatic(btPhysXArticulation& tree, int link, const btPhysXContactFrame& frame,
    const btPhysXTgsRigidBodyState& groundState, const btPhysXArticulationTgsInput& input, btScalar dt,
    btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses)
{
    btPhysXArticulationTgs treeStep;
    btPhysXTgsRigidBody ground;
    btPhysXHardContactTgs contacts;
    btConstraintStatus status = treeStep.begin(tree, dt, input);
    if (status.isOk()) status = ground.initialize(frame.m_input.m_step, frame.m_input.m_endpoints[1], groundState);
    if (status.isOk()) status = contacts.prepareNormal(frame, btPhysXTgsContactBody(treeStep, link),
        btPhysXTgsContactBody(ground), dt, input.m_positionIterations, input.m_velocityIterations);
    for (int i = 0; status.isOk() && i < input.m_positionIterations + input.m_velocityIterations; ++i)
    {
        status = treeStep.startIteration();
        if (status.isOk()) status = contacts.solveIteration(nullptr, &ground);
        if (status.isOk()) status = treeStep.endIteration();
    }
    if (status.isOk()) status = treeStep.finish();
    if (status.isOk()) impulses = contacts.getImpulses();
    return status;
}
```

## 同世界用法

使用 `world.getContactRouting().setPairBackend` 逐对配置。其他接触可继续走原生 Bullet。让所有合格刚体和已注册的迁入 link 对走 TGS 时，调用 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)`，逐对覆盖仍优先。柔顺仍以 `m_overrideMaterial` 和有效 PhysX 材料设置。普通 Bullet `btMultiBody`、原生 Bullet 柔顺／CFM／ERP 流形和带 CCD 的端点保留原有路由。

```cpp
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

btConstraintStatus routeLinkContact(btPhysXArticulationDynamicsWorld& world, const btPhysXArticulation& tree,
    int link, btCollisionObject& other, const btPhysXContactPairSettings& settings)
{
    btMultiBodyLinkCollider* collider = world.getLinkCollider(tree, link);
    if (!collider) return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE, "link collider is unavailable");
    return world.getContactRouting().setPairBackend(*collider, other, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings);
}
```

有已选扩展流形时，接触和参与树的步内位置轮、速度轮分别取配置中的最大值，共享子步时钟。每轮依次导入 Bullet 行速度变化、运行 TGS 接触块、推进树的内部行与子步。刚体和树只推进一次。超过树步骤允许次数的刚体配置仍可用于纯刚体，无法同步的扩展流形保留 Bullet 路径。`getContactRouting().getStatus()` 可查询准备或求解结果。 [同世界刚体接触路由](contact-hybrid-phase3.md)

## 原版对照与后续范围

验收用固定点流比较原版 PhysX Immediate Mode 的所有参与 link 的姿态和速度，以及法向和切向冲量。扭转用角速度和解析角冲量界核对。运行世界仍由 Bullet 提供碰撞、流形、过滤和默认材料，选用 Bullet 的接触与关节继续由 Bullet 求解。原版场景接触生成、PCM／CCD、材质采样、场景过滤和 SIMD 批布局在接触后续范围。 [验收报告、源码和复跑命令](../../test/PhysXContact/results/contact-articulation-phase7-20261203-v1/report.md)
