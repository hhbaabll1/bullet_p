# 接触迁移顺序 3　同世界混合

本页记录最初的刚体硬法向路由。后续接入 PATCH 切向、扭转、两种柔顺法向，以及已注册迁入树的扩展接触。 [柔顺配置](contact-compliant-phase6.md) · [扩展接触配置](contact-articulation-phase7.md)

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 都可逐刚体对象对选择接触后端。默认使用 Bullet。选用 TGS 的流形由迁入的标量 CPU TGS 硬法向处理，其他流形保留原有 Bullet 法向和摩擦。两个后端在同一世界步内共用速度，生产路径可关闭 PhysX SDK。

## 约束构建

保留 Bullet broadphase、narrowphase、流形、过滤和活动岛。共用的 `btPhysXContactRouting` 将选中的流形转成 `btPhysXContactPairInput`，并调用顺序 1 的 `btBuildPhysXContactFrame`。接触位置取 Bullet 给出的两端世界锚点的中点，法线采用 Bullet 的 B→A 法线，分离量直接读取流形。点号保留用于冲量散写。保留 Bullet 已生成且同时落在其接触处理阈值和两侧 `contactOffset` 之和内的点。修改 `contactOffset` 控制已有点的筛选范围，接触候选仍由 Bullet 碰撞检测生成。

对象对设置按调用方的两个端点顺序指定。遇到 Bullet 流形换序时，交换各端参数并翻转相对目标速度。流形带来的有效回弹和摩擦系数用于构建，摩擦系数只参与法向分组。设置 `m_overrideMaterial` 可直接给定对级有效材料，包括经 `btCombinePhysXContactMaterials` 组合的材料。 [接触公共合同](contact-input-phase1.md)

## 后端准备

两个世界在 Bullet 转换接触行前调用同一个适配器。每个动态体从 Bullet 求解体取得已计入本步外力的帧初速度，同一物体的迁入接触共享一个 `btPhysXTgsRigidBody`。世界原有的外力入口负责累加外力，接触准备读取结果。准备以帧初 COM 位姿、逆惯量、rest offset、回弹阈值、去穿透上限和质量缩放建立硬法向行。Bullet warm start 在剩余的原生流形上处理。一个流形准备成功后从 Bullet 输入中移除，包含所有点被上限或距离规则剔除的情况。 [硬法向准备和源版规则](contact-hard-normal-phase2.md)

## 求解与写回

- 普通刚体世界每轮先执行 Bullet 扫描，再执行已选 TGS 普通关节行与硬法向行。通过同一份 Bullet 求解体交换速度。硬法向与普通关节使用同一套 TGS 位置／速度轮数。
- Articulation 世界每轮先执行 Bullet 扫描并把外部响应传给树，再执行刚体硬法向和树内迭代。Bullet 刚体、原生 MultiBody 和迁入树可经原生 Bullet 行交换速度。刚体接触轮数单独设置，树继续使用各自的 TGS 迭代配置。
- 接管的动态体只在 TGS 的位置子步按共同速度推进。世界最终积分跳过这些刚体。Bullet split impulse 仍写到同一份最终位姿，改变位置而不进入法向速度。未接管的刚体和原生 MultiBody 继续走各自的世界积分路径。
- 路由写回 Bullet 流形的 `m_appliedImpulse`，切向冲量为零。下个子步在接触准备前清除上步的 TGS 冲量，防止切回 Bullet 时把 TGS 写回值当成 Bullet warm start。未迁入的流形保留原来的缓存。移除对象时，其逐对设置随之清除。

## 使用

以下示例适用于两个世界。先把对象加入世界，在两次 `stepSimulation` 之间配置路由。后续步进复用配置。关节后端继续通过原有接口设置。

```cpp
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"

template <class World>
btConstraintStatus stepWithHardContact(World& world, btCollisionObject& box, btCollisionObject& floor)
{
    btPhysXContactRouting& contacts = world.getContactRouting();
    btPhysXContactPairSettings settings;
    settings.m_endpoints[0].m_maxContactImpulse = btScalar(2);
    settings.m_parameters.m_bounceThresholdVelocity = btScalar(1);
    const btConstraintStatus status = contacts.setPairBackend(box, floor,
        BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings);
    if (!status.isOk()) return status;

    const btScalar dt = btScalar(1) / 60;
    if (world.stepSimulation(dt, 1, dt) != 1)
        return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "expected one world step");
    return contacts.getStatus();
}
```

要让合格刚体接触全部走 TGS，调用 `contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS)`。用 `setPairBackend(a, b, BT_CONSTRAINT_BACKEND_BULLET)` 保留指定对象对的 Bullet 接触。用 `clearPairBackend(a, b)` 恢复该对的世界默认选择。普通刚体世界使用 `setTgsIterations`，Articulation 世界使用 `setContactTgsIterations`。两者默认 4 个位置子步和 1 个速度迭代。

`getPairBackend` 返回配置。实际路由结果可通过 `getPreparedManifoldCount`、`getPreparedNormalRowCount` 和 Bullet 流形法向冲量检查。计数属于最近一个世界子步。`getStatus` 保留最近一次 `stepSimulation` 内的第一个接触错误。显式选择了不兼容端点时，配置调用即返回错误。若接触生成后才发现模式不兼容或准备失败，该流形保留 Bullet 响应，显式路由的模式错误及实际准备错误会报告状态。世界各自的 `getTgsStatus` 或 `getArticulationStatus` 继续报告原有求解状态。场景重建后可按原来的对象映射重新应用路由配置。 [两种用法的实际运行示例](../../test/PhysXContact/test_physx_contact_hybrid.cpp)

## 源版差异与后续接入

顺序 3 的用法选择纯硬法向。动–动、动–静和动–运动学刚体接触可路由，静态端支持普通静态 `btCollisionObject`。显式 CCD 对、带 Bullet 轴向缩放的动态刚体、Bullet 柔顺／定制 CFM 或 ERP 流形和普通 Bullet MultiBody 接触保留 Bullet 后端。无响应对象继续使用 Bullet 的碰撞过滤。Articulation 世界可从顺序 7 起逐对路由已注册迁入树的 link。 [适用组合与边界](contact-articulation-phase7.md)

混合调度沿用 Bullet 场景步和狭相几何，在共用求解批次中逐轮执行 Bullet 和 TGS 行。源版 PhysX Scene 自己生成接触流并按岛／批调度。迁入法向使用 `btScalar` 标量核。PATCH、柔顺及扩展接触延用持久流形身份。原版几何／PCM 与 CCD 在后续接入。 [原版 CPU TGS 调度](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L2593)

## 验证

专项覆盖两个世界中共享刚体的两种后端、Bullet 摩擦和 split impulse、全部合格刚体对走 TGS、两次世界子步、普通关节后端、树与刚体的冲量传递、运行时切换、运动学和 CCD 边界。 [正式验收、文件清单与复现](../../test/PhysXContact/results/contact-hybrid-phase3-20261202-v1/report.md)
