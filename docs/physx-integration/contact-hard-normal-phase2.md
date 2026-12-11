# 接触迁移顺序 2　刚体硬法向接触

2026-12-02，4090。生产实现接收同一帧的有序接触点和刚体 COM 状态，对动态、静态与运动学刚体执行 PhysX 5.6.1 标量 CPU TGS 硬法向准备、求解和写回。生产库关闭 SDK 对照时也可编译和使用。源版固定在 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

## 约束构建

调用方提供接触点、有效材料和两个有序端点。复用顺序 1 的 `btBuildPhysXContactFrame`，法线从端点 1 指向端点 0。保留正分离量、目标速度和逐点冲量覆盖。物体级冲量上限取两端较小值，逐点覆盖可替换该值，零上限点在构建时剔除。结果持有 `m_sourceIndices`，可将写回映射到原输入流。 [接触帧字段和材料合同](contact-input-phase1.md)

## 后端准备

`btPhysXTgsRigidBody` 在帧初固定世界 COM 位姿及逆惯量平方根，并为每个动态体维护共享工作速度和子步位移。端点位姿使用 COM 主惯量轴，`m_inverseInertia` 是该轴系内的对角逆惯量。线速度、角速度采用世界轴，输入速度已含本步需要的外力。

`btPhysXHardContactTgs::prepare` 按源版冷开始顺序分组。先用段首法线的点积阈值 0.999 及有效静摩擦、动摩擦、回弹值切分连续点流，再把同组的后续点段前插，使用首个被求解点段的法线。每对至多保留 32 组，达到上限后只保留能归入现有组的点段。单组至多 255 行，超过时返回参数错误，避免窄化源版的字节计数。

法向行使用帧初力臂和各端点逆质量／逆惯量缩放生成有效响应。回弹与运动学端点速度使用 `offsetSlop` 修剪力臂前的入射速度。准备以 `separation - restDistance` 为间隙，根据入射速度门限和该步能否闭合间隙决定回弹，保留接触点的法向目标速度。运动学速度折入目标，运动学和静态端点的冲量响应为零。 [原版接触分组](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFrictionCorrelation.cpp) · [原版标量 TGS 接触准备](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp)

## TGS 求解与写回

`solveIteration` 读取共享端点的当前速度、累计线位移和质量缩放角位移，以本步累计冲量为起点按行更新速度。位置子步按两端较小的去穿透速度上限限制分离修正。在速度阶段，负间隙钳为零，正间隙仍参与预测。累计冲量位于零和逐点上限之间。

每个位置子步在所有接触对完成后推进每个动态体一次，复用 `btPhysXTgsStep` 和 `btPhysXTgsAdvancePose`。速度迭代只更新速度和冲量。静态与运动学端点的状态由调用方管理。步末导出动态体 COM 位姿、世界速度和法向冲量，`m_sourceIndex` 指向原始点，`m_patchIndex` 指向本帧求解分组。散写时先将原始点的法向冲量置零。 [原版标量法向求解](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L1494)

## 使用方式

**独立单对。** 传入完整的接触点流和按端点顺序排列的初始刚体状态。成功时 `btStepPhysXHardContact` 更新两个状态及稀疏冲量数组，失败时保留原值。负回弹值编码的柔顺点和 Articulation 端点返回 `BT_CONSTRAINT_UNSUPPORTED`。

```cpp
#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"

btConstraintStatus stepHardNormal(const btPhysXContactPairInput& input,
    btPhysXTgsRigidBodyState (&bodies)[2],
    btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses)
{
    btPhysXContactFrame frame;
    const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
    if (!status.isOk()) return status;
    return btStepPhysXHardContact(frame, btScalar(1) / 60, 4, 1, bodies, impulses);
}
```

**共享刚体的分阶段调用。** 每帧按对象初始化一份稳定地址的 `btPhysXTgsRigidBody`，用相同的步标识、时间步和迭代计数为各对调用 `prepare`。每一轮依次对各对调用 `solveIteration`，位置轮末对每个刚体调用一次 `advance(dt / positions)`。用 `getState`／`setVelocities` 读取或交换动态体世界速度，用 `getState` 和 `getImpulses` 写回。端点顺序与对象必须和准备时一致。重初始化工作刚体后需要重新准备引用它的接触块。每个调用都返回 `btConstraintStatus`。 [共享端点调用示例](../../test/PhysXContact/test_physx_hard_contact_tgs.cpp)

## 源版差异与后续接入

实现用 `btScalar` 为标量接触准备和求解，支持 Bullet 单精度和双精度构建。SDK 夹具使用原版单精度 Immediate Mode，按同一输入比较，覆盖的单对工况使用原版标量块。SIMD 批处理和原版 Scene 调度留在后续阶段。此接口沿用项目迭代计数约定，允许速度迭代数为 0。该配置只走本地构建专项，原版 Immediate Mode 要求至少 1 次速度迭代。`m_maxCCDSeparation` 随公共输入保留，固定输入的标量硬法向核不消耗它。 [原版 Immediate Mode](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/immediatemode/src/NpImmediateMode.cpp#L1630)

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 从顺序 3 起可逐对路由刚体硬法向。顺序 4 和 5 的 PATCH 切向与扭转摩擦共用本页的法向准备与求解。顺序 6 为两种柔顺法向增加 `btStepPhysXNormalContact` 和 `prepareNormal`，并扩展同一个 PATCH 块。顺序 7 增加 Articulation 端点和扩展块响应。原版几何／PCM 在后续阶段实施。 [同世界接触路由](contact-hybrid-phase3.md) · [柔顺法向](contact-compliant-phase6.md) · [扩展接触](contact-articulation-phase7.md)

## 验证

运行于 4090 的专项及回归通过数为双精度 153/153、单精度 56/56、ASan／UBSan 82/82、SDK 对照 38/38。新增对照包括 15 个独立单步工况和一段 24 步共享平面输入，比较两端位姿、速度和逐行法向冲量。角速度差的最大长度为 `1.47984557e-6`，法向冲量最大绝对差为 `1.14907855e-6`，误差门限统一为 `5e-5`。 [独立结果、完整误差和复现命令](../../test/PhysXContact/results/contact-hard-normal-phase2-20261202-v1/report.md)
