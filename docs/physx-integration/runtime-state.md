# 顺序 9 · 刚体与 Articulation 运行状态

> 2026-12-15 更新见[三板块复核顺序 9、10](native-events-capacity.md)。用世界的 setActorEventListener 与 setActorNotificationFlags 接收刚体状态及积分姿态。树 link 可订阅姿态，睡眠和唤醒按原版的刚体范围发送。

> 2026-12-15 更新见[三板块复核顺序 7、8](native-forces-disable.md)。通过世界的 getConstraintLifecycle() 提交并清除载荷、切换跨步保留及刚体模拟状态。保留值、瞬时量、休眠、树缓存和快照的交互见新文档。下文的 addPhysXForce 仍采用既有 Bullet 外力时机。

> 2026-12-15 更新。参见[顺序 16 · Articulation 缓存与动力学查询](native-articulation-cache.md)。步末加速度、树内残差和子关节帧传入力由树统一发布。主动休眠清空缓存载荷，根切换使旧缓存失效。新增 `BTPXART7` 保留持续关节力和待施加的连杆力／力矩，读取旧档的规则沿用原实现。

2026-12-14，在 4090 的 `bullet_p` 上验收。范围为 PhysX 5.6.1 CPU TGS，参考提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。沿用 [顺序 3–7](unified-tgs-3-7.md) 的质量响应、逐体迭代、二值轴锁、端点与扩展关节，复用 [顺序 8](constraint-lifecycle.md) 的子步生命周期。顺序 8 的 55 项在改动前复跑通过。新策略由应用逐对象开启，旧场景、旧存档和 Kinova 协议保留。本轮没有重跑 Kinova。

## 接入方式

在两个集成世界里使用。只有刚体时可以用 `btPhysXTgsDynamicsWorld`，包含迁入树时用 `btPhysXArticulationDynamicsWorld`。先按原接口创建动态刚体、初始化树。在步间设置参数，检查每个 bool 或 `btConstraintStatus`。下例中 `tree` 至少有两条 link，索引 0 是根。用 CMake 重新构建库及所有外部 C++ 调用方，`btRigidBody` 的布局和 `btMultiBodyConstraint` 的虚表均发生变化。

```cpp
btPhysXRuntimeSettings rigidSettings;
rigidSettings.m_enableStabilization = true;
btPhysXMotionSettings rigidMotion;
rigidMotion.m_linearDamping = btScalar(0.15);
if (!body.setPhysXRuntimeSettings(rigidSettings) ||
    !body.setPhysXMotionSettings(rigidMotion)) return false;

auto treeSettings = btPhysXRuntimeSettings::articulation();
auto motion = btPhysXMotionSettings::link();
motion.m_disableGravity = true;
motion.m_maxLinearVelocity = 12;
if (!tree.setRuntimeSettings(treeSettings).isOk() ||
    !tree.setLinkMotionSettings(1, motion).isOk() ||
    !world.addArticulation(tree).isOk()) return false;
```

- **混合使用**。刚体关节用 `addConstraint` 后按对象选择 `BT_CONSTRAINT_BACKEND_BULLET` 或 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`。树世界用 `addMultiBodyConstraint` 保留 Bullet 多体行，含 link 的迁入普通关节用 `getArticulationJointEndpoint` 和 `addTgsConstraint`。共用同一份速度、力和休眠状态。项目用例 `PhysXRuntime_joint_mixed` 同时检查两类求解行。
- **全 TGS**。为场景中全部支持的迁入关节选择 TGS，树内部用迁入的 Articulation TGS。接触另用 `world.getContactRouting().setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)` 并核对返回状态、实际法向行数与路由结果。运行状态开关本身不会切换后端。可参考 `PhysXRuntime_joint_full`、`PhysXRuntime_rigid_full` 和各组 `contact_tgs`。全 TGS 只描述合格行的求解路径。
- **树独立求解**。`btPhysXArticulationTgs::step(tree,dt,input)` 对无载荷睡眠树跳过积分。有载荷会激活。手动分阶段调用 `begin` 前需要先唤醒睡眠树。独立模式没有场景接触数及连通组。
- **运动学目标**。以 `CF_KINEMATIC_OBJECT` 注册，步间调用 `setPhysXKinematicTarget(targetCom)`。输入是世界坐标质心位姿。用 `getPhysXKinematicTarget` 查询待处理目标。第一个实际子步按最短弧角速度处理并写回，一次零子步调用不会消耗目标。随后没有目标时清零速度并在第二个无目标子步结束时停稳。使用该接口后由集成世界管理目标时序，请勿同时用 MotionState 提交运动。

## 约束构建与参数

源文件相对 `src/BulletDynamics/`。新增 `Dynamics/btPhysXRuntimeState.h` 和 `.cpp`。刚体入口见 `Dynamics/btRigidBody.{h,cpp}`，树入口及存档见 `Featherstone/btPhysXArticulation.{h,cpp}`。沿用原关节／接触构建器，不为各关节复制策略。

| 参数 | 刚体 | 树／link |
|---|---|---|
| 休眠阈值 | 5e−5 × speed² | 同刚体，每条 link 累计，整树判定 |
| 稳定化阈值 | 2.5e−5 × speed²，默认不开启 | 5e−6 × speed²，保存该值，源版树无逐 link 刚体冻结分支 |
| 显式唤醒重置时间 | 默认 0.4 s | 同刚体 |
| 线／角阻尼 | 0 ／ 0.05 | 0.05 ／ 0.05 |
| 线／角速度上限 | 1e16 ／ 100 | 100 × length ／ 50 |
| 重力 | 默认启用，可单独屏蔽 | 按 link 设置，含根 |

默认 speed 为 10，length 为 1。可传给设置对象构造函数及树初始化策略。刚体运动参数以显式 `btPhysXTgsRigidBodySettings` 上限优先，其次为启用后的 `btPhysXMotionSettings`，未启用者保持旧世界接口。掩码继续要求 0 或 1。速度上限用于约束求解前，不限制冲量后的速度。参数参考 `ScBodyCore.cpp`、`ScArticulationCore.cpp`、`NpArticulationReducedCoordinate.cpp`。

- 刚体用 `setPhysXWakeCounter`、`wakeUpPhysX`、`putToSleepPhysX`、`setPhysXVelocities`、`addPhysXForce` 和 `getPhysXRuntime`。树用 `setWakeCounter`、`wakeUp`、`putToSleep`、`getRuntime` 和 `isSleeping`。非零速度或力需要激活，即使 `autowake=false` 也会退出休眠，此时不额外重置计时。
- 树的 `setState`、`setJointParameters`、`setCouplings` 和 `setFixedBase` 可显式传入 autowake。已注册树优先用世界的 `wakeUpArticulation`、`putArticulationToSleep`、`setArticulationFixedBase`，立即同步视图和 collider。显式整树休眠清理绑定的力及关节载荷。改为固定基座时清零根速度，保留位置、拓扑版本及原有指针，更新碰撞标志并清理旧碰撞对缓存。
- 动态刚体步间用 `btPhysXRigidRuntimeSnapshot` 搭配 `capturePhysXRuntime`、`restorePhysXRuntime`。包含位姿、速度、待施加力／力矩、轴锁、TGS 设置、阈值和计时。树用 `writeBinary`、`readBinary`。开启后写 `BTPXART6`，含逐 link 运动参数、能量累计向量、待休眠标志和计时。保留 1–5 版读取及未启用时原写出路径。校验失败不替换原树。恢复时仍需在步间重建场景绑定、输入和外部关节引用。

## 后端准备

共用 `Dynamics/btPhysXSceneRuntime.cpp`，由 `Dynamics/btPhysXConstraintLifecycle.{h,cpp}` 驱动。两世界分别接入 `Dynamics/btPhysXTgsDynamicsWorld.cpp`、`Featherstone/btPhysXArticulationDynamicsWorld.{h,cpp}`。原生多体行通过 `Featherstone/btMultiBodyConstraint.h`、`btMultiBodyFixedConstraint.h`、`btMultiBodyPoint2Point.h` 提供刚体端点。

1. 每个实际物理步在预测前和碰撞检测后检查连接关系。动态刚体各为一个节点，每棵树共用一个节点且分 link 统计邻接数。可用关节、原生多体行、有响应的接触流形、运动学速度和活动外部端点参与唤醒。已准备标记避免在第二次检查重复施加重力及外力。
2. 动态刚体合并重力、力／力矩、世界惯量、线性阻尼系数、轴掩码和速度限制。暂存载荷，防止 Bullet SI 或 TGS 再积分一次，固定子步间恢复。旧 Bullet 对象继续使用旧流程。目标速度与停稳时序对照 `ScKinematics.cpp`。
3. `Featherstone/btPhysXArticulationTgs.{h,cpp}` 对照 `DyFeatherstoneArticulation.cpp`，将初始速度超限和阻尼转换为力与力矩，再经过整树耦合响应。逐 link 处理重力。启用逐位置迭代外力时，单独计入阻尼修正，避免重复施加。

## 求解与回写

复用同一套关节、接触和树求解器。睡眠树跳过求解，活动树在场景或独立模式下各自只更新一次运行状态。参考 `DySleep.cpp`、`DySleepingConfigulation.h`、`ScBodySim.cpp`、`ScArticulationSim.cpp`。按质量归一化的线角动能、邻接数、低能量累计和计时判断。树取各 link 最大计时。计时耗尽先标记 `m_readyForSleep`，在下一物理步确认连接组允许后提交睡眠。刚体启用稳定化后依据静态连接、交互数及低能量持续时间调节重力缩放、额外阻尼和冻结位姿。通过 `m_frozen` 与 `m_sleeping` 分别观察冻结和休眠。

## 验收和复现

结果目录 `test/PhysXArticulationState/results/native-runtime-state-20261214/validation-Ywfyte/`。改前快照 `build/native-runtime-state-20261214/before.tar`。构建入口 `src/BulletDynamics/CMakeLists.txt` 和 `test/PhysXArticulationState/CMakeLists.txt`。专项代码在 `test/PhysXArticulationState/test_physx_runtime.cpp`，独立 CPU SDK 在同目录的 `test_physx_articulation_native.cpp`，入口 `runtimeOracle`、`kinematicOracle`。原生库仅用于对照和可选的场景几何后端。

| 构建 | 本轮项目 | 本轮独立 SDK | 含前序的选定回归合计 |
|---|---:|---:|---:|
| Release 双精度，启用场景几何和 SDK 对照 | 35 | 16 | 656/656 |
| Release 单精度，先测无 SDK，随后单独构建普通关节对照 | 35 | 0 | 484/484 |
| Debug 双精度 ASan、UBSan、泄漏检查，关闭场景几何 | 35 | 0 | 232/232 |

双精度合计为统一接口与运行状态 204、普通关节 97、树 47、接触 63、既有树与接触 SDK 51、普通关节算子及轨迹 192、匹配的齿条 2。专项已包含在合计里。另有 8 个历史关闭场景输出到 `double/closed-cases.log`，未计入。每个构建内按 CTest 测试名去重，跨构建重复执行同一案例。该范围不包含仓库中所有 Bullet 测试。

独立 SDK 用实际 CPU TGS 场景，以 0.01 s 为步长。15 组三维位置、线／角速度和 wake counter 对照分别运行 16 或 55 帧。最大误差分别为 4.17233e−7、9.53674e−6、2.98023e−8，门限均为 2e−5。所有逐帧睡眠判定一致。零起始帧号下，刚体和树的 timer 用例都在 25 入睡，35 显式唤醒。刚体稳定化用例在 10 入睡。另一个运动学场景连续 9 帧比较位置、线／角速度及睡眠，最大误差 7.62939e−6。详见 `double/runtime-native.log`。检查项没有覆盖所有姿态分量和任意负载下的长时轨迹。

在服务器项目根目录运行。第一组复用本次构建，最后一行在独立结果目录内重跑三组验收。复现脚本使用服务器的 CMake、已固定的 SDK 和已有基线哈希。

```bash
R=test/PhysXArticulationState/results/native-runtime-state-20261214/validation-Ywfyte
B=build/native-runtime-state-20261214/double
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
"$C/cmake" --build "$B" --target Test_PhysXRuntime Test_PhysXArticulationStateNative -j6
"$C/ctest" --test-dir "$B" --no-tests=error --output-on-failure -R '^PhysXRuntime(Native)?_'
bash "$R/reproduce.sh"
```

目录中的 `files.tsv` 列出本轮全部改动文件，`step9.patch` 基于顺序 8 完成后的实际工作树，含既有未提交改动的基线，不能假设可直接应用到历史 HEAD。另有输入输出哈希、分组日志、XML、`commands.txt` 和 `test-summary.json`。

## 源版差异与后续边界

- 混合模式保留 Bullet 原生 SI 与多体行。宽相、注册、场景步进、形状和默认流形仍由 Bullet 提供。可选原生几何与接触后端按原有路由规则开启。单精度无 SDK 版本验证本轮运行策略独立于 SDK。
- 本轮按场景里可见的约束和有响应流形构建连接组。未移入 PhysX 全套岛管理器、整个场景的休眠通知派发或 GPU 调度。接触生成时序、持久流形、原生 Bullet 行或睡眠对象和普通 Bullet 对象相连时，休眠帧数可能与原生整场景有差异。自定义 Bullet 多体约束如有独立刚体端点，需要覆写 `getRuntimeRigidEndpoint`。
- 稳定化冻结和休眠分开处理。静态连接下 160 步冻结／解冻由项目测试覆盖。上述 SDK 稳定化场景只比较低能量与入睡时序，尚未逐堆叠验证冻结位姿。运行快照只覆盖动态刚体或一棵树，未打包待执行的运动学目标、整个世界的接触缓存、外部控制输入或应用回调。
- 仅在两个集成世界或迁入树的独立 TGS 接口中使用这些设置。原生 `btDiscreteDynamicsWorld` 没有该生命周期。面向 CPU 的数值对照限于表列场景，未验证任意混合拓扑与原版逐位一致。

## 2026-12-15 · 场景级 CPU 控制

启用[顺序 15](native-cpu-policy.md)后，活动刚体和树按当步连通关系整岛合批。当前批次的迭代数决定位置步长。外力可在准备阶段施加一次，或在每次位置迭代开始时施加一份。已启用 PhysX 运行状态的刚体在该步使用场景稳定化选项，单体设置保留。树的休眠在新接触唤醒后再判定是否参与求解。刚体加速度需显式打开，树 link 在速度投影前采样。岛号、批号和统计仅为本步数据，不存入原有关节或树的状态归档。
