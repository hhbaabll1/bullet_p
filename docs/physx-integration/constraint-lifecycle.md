# 顺序 8　通用约束接口与生命周期

> 2026-12-15 更新见[三板块复核顺序 7、8](native-forces-disable.md)。停用刚体通过 setSimulationDisabled 暂停所属约束的模拟参与，保留绑定与登记。用 isConstraintInSimulation 查询，恢复后仍需满足关节启用和唤醒条件。

核对日期 2026-12-14。目标为 `bullet_p` 中八类普通关节与通用 CPU 1D 回调的生命周期。固定 PhysX 5.6.1，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。保留顺序 3–7 的工作区改动，新增用例独立构建，未改 Kinova 及已有实验协议。

## 如何选择路径

| 场景 | 构建与求解入口 | 本轮验证 |
|---|---|---|
| 纯刚体，全部使用 TGS | `btPhysXTgsDynamicsWorld`，自定义约束选择 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`。普通关节按原方法注册 | 刚体 TGS、自定义行、换绑、断裂、运行时切换和可选源版 float 算术 |
| 刚体与 Bullet 混用 | 为原生 Bullet 行选择 `BT_CONSTRAINT_BACKEND_BULLET`。自定义行可选 SI 或 TGS | 共用刚体，迭代中交换速度。纯 SI 有单独回归 |
| 刚体或 link 同场 | `btPhysXArticulationDynamicsWorld`，用 `getArticulationJointEndpoint(tree, link)` 取借用视图。树根为 0 | 刚体、刚体与树、同树、跨树、世界与树、混合行、断裂和删树 |
| 原生 SDK 对照 | 仅在测试程序里用 `PxPhysics::createConstraint` 和独立的 `PxScene` | 13 种刚体场景。这里的 link 用例为项目功能测试 |

含 link 的自定义约束使用扩展 TGS。在同世界通过 `addConstraint` 和 `addMultiBodyConstraint` 加入 Bullet 行。给含 link 的自定义约束直接选 SI 会返回 `BT_CONSTRAINT_UNSUPPORTED`。混合测试用多轮 Bullet 迭代，首轮 Bullet 先执行，后续轮次才能读到 TGS 施加的新冲量。若目标是全 TGS，要给每个参与约束选 TGS，并按原接口设置接触路由。

## 用法

包含 `BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h` 或 `BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h`。下面的 `world`、`a`、`b` 已完成场景注册。完整 connector、回调和可执行用例在 `test/PhysXArticulationState/test_physx_constraint_lifecycle.cpp`。滑轮示例和独立 SDK 构建见相邻的 `test_physx_articulation_native.cpp` 中的 `portPrep`、`nativePrep` 和 `runRaw`。

```cpp
auto& api = world.getConstraintLifecycle();
btPhysXCustomConstraint* joint = nullptr;
btPhysXConstraintShaderTable table = {prep, nullptr, BT_PX_VISUALIZATION};
auto status = api.createConstraint(91, &a, &b, connector, table, sizeof(Data),
                                  BT_CONSTRAINT_BACKEND_PHYSX_TGS, joint);
if (!status.isOk()) return status;
api.setBreakListener(&listener);
api.setSolverResidualReporting(true);
joint->setBreakForce(500, 50);
connector.data.target = 1;
joint->markDirty();
world.stepSimulation(btScalar(1) / 60, 0);
btVector3 force, torque;
joint->getForce(force, torque);
auto residual = joint->getSolverResidual();
// Between steps, retain the same ID, pointer and backend.
status = joint->setActors(&a, nullptr);
api.setBreakListener(nullptr);
joint->release();
joint = nullptr;
```

使用时检查每次状态返回值。每次推进后查 `getTgsStatus()` 或 `getArticulationStatus()`。常量块大小错误、无效响应比例、非法行等可进一步查 `api.getStatus()`。步内已经完成的其他子步不回滚。直接调用行构建接口也可能触发回调，不能用它代替读取上一步结果。

### 约束构建

- 场景拥有 `createConstraint` 创建的对象。自定义 ID 必须非零，在本场景自定义对象中唯一。可用 `find(id)` 查询。`getNbConstraints()` 只计入自定义对象。两端应为同一世界内不同的对象，至少一端动态、运动学或 link。空指针对应世界。
- 用户实现 `btPhysXConstraintConnector`，提供 `prepareData(unsigned& bytes)`。常量块为可逐字节复制的数据，固定字节数，允许零字节。引擎使用对齐副本。首次准备、`markDirty()`、重绑、替换回调、COM 或原点变化后重新读取。`BT_PX_ALWAYS_UPDATE` 每次实际求解子步读取一次。禁用和断裂时跳过求解回调。显式 `visualize` 可独立刷新数据。
- `solverPrep` 每个实际子步构建一次，容量 20。调用方负责遵守写入容量，返回值超限时拒绝整组。输出世界空间锚点、body0 偏移、四个非负逆质量／逆惯量缩放。回调中的速度投影等于 `J0·v0 − J1·v1`，进入内部行时 B 端只取反一次。传入动态与运动学 COM 世界姿态，静态端及世界端为单位变换。
- 行支持硬约束、力弹簧、加速度弹簧、回弹、偏置、反馈、驱动力上限和角行，以及普通、加速度组、SLERP、等式与不等式提示。弹簧与回弹互斥。标志位遵循固定版 CPU 接口。GPU 内部位和写入断裂状态不开放。

### 后端准备

- 刚体复用 `btPhysXOrdinaryRigidJoint` 的 SI 行和已有刚体 TGS 准备。树端点复用 `btPhysXExtendedJointTgs`。换绑会更新端点、帧、碰撞忽略、求解器绑定与缓存，保留地址、ID 和后端。非法端点、失效树和断开的传动引用在修改之前拒绝。
- `api.setActors(joint, a, b)` 适用于直接注册的八类普通关节。普通工厂对象使用 `btPhysXOrdinaryJointFactory::setActors(id, refA, refB, frameA, frameB)`，保存新引用并更新碰撞关系，之后可 `capture` 和 `restore`。工厂两帧默认单位变换，非单位时需传入真实偏移。原生 Bullet 关节不支持这个重绑入口。原有刚体专用的禁碰引用不能直接换成 link，应使用不带这种引用的 TGS 注册。
- `notifyComShift(body, actorToCom)` 和 `notifyOriginShift(shift)` 在应用完成几何或世界调整后显式调用。它们更新约束帧并通知 connector，应用负责场景物体的位置调整。树定义发生变化时仍按原合同重新注册。
- 源版 `DyTGSContactPrep.cpp` 中刚体硬行在求解时重新按正响应取倒数，扩展行使用准备时按最小响应阈值计算的倒数。不要把阈值当成所有刚体硬行的禁用开关。SI 适配行直接按阈值筛选。分别由 `threshold`、`threshold_link`、`threshold_si` 和独立 SDK 用例核对。

### 求解、反馈与释放

- `getForce` 返回由标记输出的行累计后按整步时长换算的力和关节处力矩。TGS 的 `getSolverResidual()` 分别返回最后一次位置、速度迭代中各行归一化冲量变化的平方和。未标记输出力的行也参与残差。用 `api.setSolverResidualReporting(true)` 开启。固定版向量计算采用 `FDivFast`。SI 只有末轮速度残差，位置项为零。
- 断裂从未断到已断时记一次，事件记录子步序号、对象、类型、外部引用以及可用的稳定 ID。普通直接对象 ID 为 0，工厂对象为工厂 ID。每个实际子步写回并完成过滤结算后，每条新断裂各同步调用一次 `onConstraintBreak`，随后才发布触发和接触通知。`getBreakEvents()` 按本次 `stepSimulation` 累计，内含断裂时的反馈副本，详见[顺序 14](native-report-timing.md)，跨步前复制所需值。重绑、移除和替换 connector 会清理相关借用事件。监听器中只读，延后执行场景写操作。项目额外支持步间 `repair()`。
- `setConstraintFunctions` 可在步间替换 connector 和回调，保留原标志和常量块容量，下一次重新准备数据。旧 connector 解除借用，不收到对象释放通知。应用须清理自己持有的旧关联。连接、求解和通知回调不得抛异常、销毁对象或改变世界。connector 和 listener 在借用结束前必须存活。
- 手动 `release()`、从所属世界 `removeConstraint`、移除所绑定的刚体或树、世界析构都会释放自定义对象。当前 connector 收到一次 `onConstraintRelease`，之后原指针失效。应用拥有的普通关节继续按旧协议解除注册再释放，引用型关节优先解除依赖。自定义约束默认禁碰，`BT_PX_COLLISION_ENABLED` 可恢复该对象持有的一对碰撞关系。

## 复现与结果

在 4090 的 `bullet_p` 根目录运行。以下命令用本轮已配置的双精度构建。最后一条可单独运行，重跑三组配置时自动建立新的验收目录。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-constraint-lifecycle-20261214/double
R=test/PhysXArticulationState/results/native-constraint-lifecycle-20261214/validation-RbkHfk
"$C/cmake" --build "$B" --target Test_PhysXLifecycle Test_PhysXArticulationStateNative -j6
"$C/ctest" --test-dir "$B" -R '^PhysXLifecycle(Native)?_' --output-on-failure
"$B/test/PhysXArticulationState/Test_PhysXArticulationStateNative" raw_pulley
bash "$R/reproduce.sh"
```

| 配置 | 通过 | 其中顺序 8 |
|---|---:|---|
| 双精度 Release，开启场景几何和 SDK 对照 | 605/605 | 42 个项目用例，13 个独立 SDK 用例 |
| 单精度 Release，关闭场景几何，另跑普通关节 SDK | 449/449 | 42 个项目用例 |
| 双精度 Debug，ASan、UBSan 和泄漏检查 | 197/197 | 42 个项目用例 |

结果目录 `bullet_p/test/PhysXArticulationState/results/native-constraint-lifecycle-20261214/validation-RbkHfk/` 下的 `double`、`float` 和 `sanitize` 包含实际命令、构建日志、CTest 日志和 JUnit。新用例随 `unified` 组执行，消毒器随 `ordinary` 组执行。独立的 `double/lifecycle-native.log` 记录各场景数值。主要对照量为 X 方向位置、线速度、角速度、力和力矩换算的冲量，另外检查断裂和释放。断裂场景 1 帧，其余 12 帧。最大绝对误差 `8.10623e-6`，原阈值 `2e-5`，残差单独检查。单精度独立程序的动态依赖和未定义符号均核验。各配置有用例重叠，不合并为不同场景总数。

## 修改地图

以 `bullet_p/src/BulletDynamics/` 为根。完整相对路径、改动行数和本轮增量分别在结果目录 `files.tsv`、`step8.patch`。

| 层次 | 文件 |
|---|---|
| 公共接口与回调 | `ConstraintSolver/btPhysXCustomConstraint.{h,cpp}`、`btTypedConstraint.{h,cpp}`、`btPhysXTgsJointRows.h`、`btPhysXJointTgsCommon.h` |
| 帧、重绑定与存档 | 同目录的 `btPhysXOrdinaryJointArchive`、`btPhysXOrdinaryRigidJoint`、`btDistanceConstraint`、`btPhysXFixedConstraint`、`btPhysXRevoluteConstraint`、`btPhysXCouplingConstraint` 的头文件与实现，以及 `btPhysXPrismaticConstraint.cpp`、`btPhysXSphericalConstraint.cpp`、`btPhysXD6Constraint.cpp` |
| 世界、准备与求解 | `Dynamics/btPhysXConstraintLifecycle.{h,cpp}`、`Dynamics/btPhysXTgsDynamicsWorld.{h,cpp}`、`Featherstone/btPhysXArticulationDynamicsWorld.{h,cpp}`、`ConstraintSolver/btPhysXExtendedJointTgs.cpp`、`ConstraintSolver/btSequentialImpulseConstraintSolver.cpp` |
| 构建与测试 | 本目录 `CMakeLists.txt`，以及 `bullet_p/test/PhysXArticulationState/` 内 `CMakeLists.txt`、`test_physx_constraint_lifecycle.cpp`、`test_physx_articulation_native.cpp` |
| 文档 | `bullet_p/docs/physx-integration/` 下本文、`HANDOFF.md` 和 `public-interfaces.md` |

## 与源版的边界

核对源文件包括 `include/PxConstraint.h`、`PxConstraintDesc.h`、`PxResidual.h`、`NpConstraint.cpp`、`NpSceneFetchResults.cpp`、`ScConstraintCore.h`、`ScPipeline.cpp`、`DyTGSContactPrep.cpp`、`DyResidualAccumulator.h` 和 `snippets/snippetcustomjoint/PulleyJoint.cpp`。滑轮为同轴、固定锚点的测试实例。

Bullet 仍管理世界、宽相、岛、刚体和原生 SI 行。TGS 由项目内 CPU 实现执行。世界同步步进对应 SDK 的模拟与结果提取时序。没有提供 PhysX 二进制 ABI、GPU 索引、PVD／OmniPVD、任意用户指针和回调的自动序列化，或带未入场 actor 的延迟注册。自定义约束恢复时，应用先恢复对象与 connector 数据，再按稳定 ID 注册回调并重设参数。不要跨进程保存指针。修改了 `btTypedConstraint` 的布局与虚函数，外部 C++ 使用方须一起重编。已有完整世界、接触和长轨迹对齐边界见 [顺序 3–7](unified-tgs-3-7.md)。
