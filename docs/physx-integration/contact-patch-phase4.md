# 接触迁移顺序 4　刚体 PATCH 切向摩擦

> 2026-12-15 更新见[三板块复核顺序 13](native-complex.md)。世界路由新增活动对的 `saveScenePatchCache` 与 `restoreScenePatchCache`。应用自行保留缓存，重建有序接触对后在首次步进前导入。逐锚点反馈 `m_reusedAnchor` 记录实际复用。

迁入 PhysX 5.6.1 标量 CPU TGS 的刚体 PATCH 切向摩擦。动态／动态、动态／静态和动态／运动学配对共用硬法向块、刚体响应及位置子步。固定输入可独立求解，两个运行世界也可逐对启用。生产代码无需 PhysX SDK。

## 约束构建

继续使用 `btBuildPhysXContactFrame`。点流提供世界位置、B→A 法线、分离量、目标速度和有效的静摩擦／动摩擦材料。调用方可对两个形状使用现有的 `btCombinePhysXContactMaterials` 得到有效材料。同世界入口从 Bullet 流形读取有效材料时，用该流形的一个有效摩擦系数初始化两种系数。用 `m_overrideMaterial` 可传入独立的静、动摩擦系数和材料标志。 [公共输入与材料组合](contact-input-phase1.md)

## 后端准备

- 按法线和有效材料将连续点段关联到 patch。上一帧有效锚点在两个 COM 坐标系中保存，复用前检查局部法线一致性和锚点沿法线的分离量。当前点段按源版顺序进入同一 patch，空组从求解块中剔除，保留逐点法向反馈索引。 [原版 patch 相关](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFrictionCorrelation.cpp) · [原版历史锚点筛选](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyContactPrepShared.h)
- 用 `frictionOffsetThreshold + restDistance` 严格筛选新锚点。每组可保留零至两个锚点，按距离扩展锚点，当前组跨度变大时重建过于集中且无法覆盖该组的旧锚点。每个锚点生成两个正交切向行，采纳点目标速度和运动学端点速度，和法向行共用冻结的逆质量与逆惯量响应。 [原版刚体 TGS 摩擦准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L613)
- 禁用摩擦的材料跳过切向行。材料级禁用强摩擦阻止该记录跨步复用。接触流级禁用强摩擦或显式目标速度使当前步跳过历史并关闭锚点偏置。若当前步新建锚点没有滑移且材料允许，下一帧可按其自身接触流的标志读取。 [原版接触准备和历史合同](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1317)

## 求解与写回

每一轮按 patch 先解法向，再解切向。切向候选冲量使用当前切向速度、目标速度和 TGS 子步累计位移产生的锚误差。每个锚点的两个候选分量使用同一份端点速度。候选的二维长度超过静摩擦界时，按方向缩到动摩擦界。界使用本轮该 patch 的累计法向冲量，双锚点各取一半。最后一轮的滑移标记决定 patch 是否可供下一帧相关。缓存在步间传递锚点几何，法向和切向累计冲量在新步从零开始。 [原版标量 TGS 切向求解](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1643)

固定输入用 `btStepPhysXPatchContact`，返回法向冲量、逐锚点世界切向冲量和 patch 状态。跨步复用时给同一个有序形状对传入原有 `btPhysXContactPatchCache`。分阶段调用使用 `preparePatch`，随后沿用 `solveIteration`、刚体 `advance` 和步末缓存 `commit`。旧 `prepare`／`btStepPhysXHardContact` 继续提供纯法向入口。

## 同世界使用

默认接触后端仍为 Bullet。先把刚体加入 `btPhysXTgsDynamicsWorld` 或 `btPhysXArticulationDynamicsWorld`，再在步间设置以下路由。

```cpp
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"

btConstraintStatus enablePatchFriction(btPhysXContactRouting& routing,
    btCollisionObject& a, btCollisionObject& b)
{
    btPhysXContactPairSettings settings;
    settings.m_enablePatchFriction = true;
    settings.m_overrideMaterial = true;
    settings.m_material.m_staticFriction = btScalar(.6);
    settings.m_material.m_dynamicFriction = btScalar(.4);
    return routing.setPairBackend(a, b, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings);
}
```

从 `world.getContactRouting()` 取得路由器。调用 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)` 为所有合格的默认刚体对启用法向和 PATCH，逐对配置仍优先。省略第二个参数或保留逐对 `m_enablePatchFriction` 为 `false` 时，TGS 求解硬法向。

接触块共用顺序 3 的逐轮速度交换和刚体积分。Bullet 法向冲量字段照常写回。`getFrictionImpulses(manifold)` 返回逐锚点的切向结果，冲量符号相对流形的端点 0，持久锚点没有新点编号时使用当前 patch 的代表点。此反馈在下一次世界子步前有效。Bullet 的切向 warm start 字段供 Bullet 后端使用。从顺序 5 起，`getPreparedFrictionRowCount()` 包含切向和扭转行，`getPreparedTorsionalRowCount()` 给出扭转子集。 [扭转反馈和启用方式](contact-torsional-phase5.md)

缓存跟踪活动流形、端点及形状。删除对象、分离一个子步、切换后端和更新逐对设置后重新相关。流形分配地址可被 Bullet 复用，瞬态标识用于区分重建的流形。原地修改形状时可调用 `invalidatePairPatches(a, b)`。该标识只用于运行时，旧 `.bullet` 的序列化格式沿用。 [同世界分流和重测](contact-hybrid-phase3.md)

## 源版差异和验证

两个世界仍使用 Bullet 生成流形和调度既有 Bullet 行。迁入 PATCH 用 `btScalar` 标量执行。刚体扭转和柔顺法向沿用同一块。顺序 7 增加 Articulation 扩展 PATCH 的整树响应与载荷下界。PhysX SIMD 批布局、场景狭相／PCM 及 CCD 在后续阶段处理。 [扭转摩擦](contact-torsional-phase5.md) · [柔顺法向](contact-compliant-phase6.md) · [扩展接触](contact-articulation-phase7.md)

对照覆盖静动摩擦、两个切向行、双锚点、材料分组、正间隙阈值、动–动和运动学端点、历史锚点失效及共享平面点流。多 patch 对照使用位姿、速度和法向冲量，原版 Immediate Mode 的逐锚点切向写回以单 patch 工况逐项比对。两个世界另做 Bullet／PATCH 同场回归。 [验收报告、文件与命令](../../test/PhysXContact/results/contact-patch-phase4-20261203-v1/report.md)
