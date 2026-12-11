# 接触迁移顺序 5　刚体 PATCH 扭转摩擦

将 PhysX 5.6.1 标量 CPU TGS 的刚体扭转摩擦接入现有 PATCH 块。固定点流可独立运行完整的法向、切向和扭转 TGS。`btPhysXTgsDynamicsWorld` 与 `btPhysXArticulationDynamicsWorld` 都可对刚体接触逐对选后端，也可让所有合格刚体对使用迁入的 TGS。两个入口共用准备、求解和锚点缓存，生产代码无需 PhysX SDK。

## 约束构建

沿用 `btPhysXContactEndpoint` 的 `m_torsionalPatchRadius` 和 `m_minTorsionalPatchRadius`，单位为长度，默认均为零。`btBuildPhysXContactFrame` 分别取两端的名义半径最大值和最小半径最大值。点流继续提供世界坐标中的接触点位置、端点 1 指向端点 0 的单位法线、分离量和有效材料。对 PATCH 使用解析后的有效静、动摩擦系数。 [原版形状半径接口](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/include/PxShape.h#L469) · [原版形状对参数合并](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/simulationcontroller/src/ScShapeInteraction.cpp#L1063)

## 后端准备

摩擦启用、patch 恰有一个锚点且至少一个半径字段为正时，生成一条绕 patch 法线的纯角速度行。名义半径为正、零穿透且最小半径为零时，仍准备一条有效半径为零的行。零锚点、双锚点、禁用摩擦或两个半径均为零时，扭转行数为零。使用法向准备中各点经过 `restDistance` 修正、尚未加入回弹修正的分离量。 [原版刚体标量准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L779)

```text
depth = max(0, -min_i(separation_i - restDistance))
effectiveRadius = max(minimumRadius, sqrt(nominalRadius * depth))
```

角 Jacobian 复用刚体帧开始时的世界逆惯量平方根和逐端点逆惯量缩放。运动学速度目标使用源版标量路径的端点顺序。对运动学端点 0 取 `dot(n, omega0)`，对运动学端点 1 取 `dot(n, omega1)`。该行的子步位置偏置为零。接触点的线速度目标仍作用于法向和切向行，强摩擦标志继续控制历史锚点和切向偏置。 [原版运动学扭转目标与响应](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L787)

## 求解与反馈

每轮按 patch 内法向、切向、扭转的顺序求解。扭转候选冲量使用切向更新后的相对角速度与该轮的 TGS 松弛系数。用本轮 patch 的累计法向冲量 `N` 计算静摩擦界 `muStatic * N * effectiveRadius`。超出静界时，按照 `muDynamic * N * effectiveRadius` 限制有符号角冲量，并标记本轮锚点滑移。对两端施加相反角冲量，再各自乘以逆惯量和缩放。最后一轮只要切向或扭转滑移，该 patch 就失去下一步的锚点复用资格。扭转累计量每步从零开始。 [原版标量 TGS 扭转迭代](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1779)

`btPhysXContactTorsionalImpulse` 记录 patch 索引、世界法线、有效半径和有符号角冲量。`getWorldAngularImpulse()` 返回施加在端点 0 上的缩放前世界角冲量，端点 1 的方向相反。读数是角冲量，换算为该步平均力矩可除以完整步长。

## 固定输入用法

`input` 提供有效点流、端点身份和单调递增的步号。`bodies` 使用相同端点顺序以及世界 COM 状态。连续步向同一有序形状对传入同一缓存。逐轮入口仍使用 `preparePatch`、`solveIteration`、刚体 `advance` 和步末 `commit`。 [公共输入](contact-input-phase1.md) · [共用 PATCH 接口](contact-patch-phase4.md)

```cpp
#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"

btConstraintStatus stepPairWithTorsion(btPhysXContactPairInput& input, btScalar dt,
    btPhysXTgsRigidBodyState (&bodies)[2], btPhysXPatchContactResult& result,
    btPhysXContactPatchCache& cache)
{
    input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
    btPhysXContactFrame frame;
    const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
    if (!status.isOk()) return status;
    return btStepPhysXPatchContact(frame, dt, 4, 4, bodies, result, &cache);
}
```

成功后从 `result.m_torsionalImpulses` 逐 patch 读取反馈。纯硬法向接口仍用 `btStepPhysXHardContact`。

## 同世界用法

先将刚体加入世界，由 `world.getContactRouting()` 取得路由器。以下配置给单个刚体对启用 PhysX PATCH 和最小扭转半径。逐端点半径随 `a, b` 顺序传入，并在流形适配时映射到流形顺序。

```cpp
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"

btConstraintStatus enableTorsionalFriction(btPhysXContactRouting& routing,
    btCollisionObject& a, btCollisionObject& b)
{
    btPhysXContactPairSettings settings;
    settings.m_enablePatchFriction = true;
    settings.m_overrideMaterial = true;
    settings.m_material.m_staticFriction = btScalar(.6);
    settings.m_material.m_dynamicFriction = btScalar(.4);
    settings.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
    return routing.setPairBackend(a, b, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings);
}
```

默认使用 Bullet 的接触对与已配置的 TGS 对可共享刚体。若让其余合格刚体对也使用 TGS，可调用 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)`。有指定半径的对仍由逐对设置提供半径。用 `getPreparedTorsionalRowCount()` 读取扭转子集，`getPreparedFrictionRowCount()` 返回切向和扭转合计。`getTorsionalImpulses(manifold)` 按流形端点顺序提供反馈，有效期到下一次世界子步。成功的 PATCH 块无扭转行时返回空数组，其他块返回空指针。`getFrictionImpulses(manifold)` 仍返回逐锚点的切向反馈。 [同世界准备与调度](contact-hybrid-phase3.md)

## 原版对照与后续范围

固定输入对照使用 PhysX 5.6.1 Immediate Mode，比较位姿、线速度、角速度、法向冲量和逐锚点切向冲量。原版扭转响应通过角速度、角动量和锚点失效验证。迁入代码额外开放逐 patch 扭转反馈。两个世界继续使用 Bullet 的碰撞检测、流形、未切换接触对以及原有 Bullet 关节后端。默认材料取自 Bullet 流形，需要对齐有效系数时可按对覆盖。刚体柔顺法向可为扭转行提供载荷，顺序 7 另接入树 link 的扩展扭转行。源版场景狭相／PCM、CCD、SIMD 批路径在后续接触范围。 [顺序 5 验收](../../test/PhysXContact/results/contact-torsional-phase5-20261203-v1/report.md) · [扩展接触](contact-articulation-phase7.md)
