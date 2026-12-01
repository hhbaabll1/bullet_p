# Articulation 同世界混合

顺序 3 接通 `FIX` 和 `FREE PRISMATIC` 关节树与 Bullet 刚体、MultiBody、外部关节和接触。固定和浮动基座共用顺序 2 的整树响应、CPU TGS 和写回，可用 `btPhysXArticulationTgs::step` 独立推进同一份关节树定义和状态。顺序 4 把混合入口扩展到转动及球形关节。 [独立 CPU TGS](articulation-tgs-phase2.md) · [转动及球形树关节](articulation-rotation-phase4.md)

| 阶段 | 实现 |
|---|---|
| 约束构建 | `btPhysXArticulation` 提供树内拓扑、活动轴和 COM 帧。世界给每个 link 建立 Bullet 约束端点和可选碰撞几何，复用 Bullet 的原生约束构建、Jacobian、接触流形和摩擦行。 |
| 约束转换与后端准备 | 每个世界子步准备一次整树响应。Bullet 把端点的有符号 Jacobian 转成根 COM 的广义冲量和关节冲量，共用顺序 2 的因子计算速度响应。同树行以两端 Jacobian 之和计算有效逆质量。刚体端的锁轴及本步外力也参与准备。共用 Bullet 求解器端点解析处理静态与运动学锚点。 |
| 求解与回写 | Bullet 活动岛的行汇在一个求解批次。先收集已有的 Bullet warm start，再在每轮发布 TGS 速度、执行一次 Bullet 顺序冲量并回收广义速度增量。TGS 仅在位置轮推进树的位姿，速度轮和后续 Bullet 扫描只交换速度。最后由 TGS 提交树状态，再同步 Bullet 端点和 AABB。 |

## 使用

```cpp
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"

// dispatcher, broadphase, configuration, tree, boxShape and rigidBody
// have already been constructed and outlive their use in the world.
btPhysXArticulationConstraintSolver solver;
btPhysXArticulationDynamicsWorld world(dispatcher, broadphase, solver, configuration);
world.setGravity(btVector3(0, btScalar(-9.81), 0));
btPhysXArticulationTgsInput input;
input.m_positionIterations = 4;
input.m_velocityIterations = 1;
if (!world.addArticulation(tree, input).isOk()) return;

const int treeLink = 1;
if (!world.setLinkCollisionShape(tree, treeLink, &boxShape).isOk()) return;
world.addRigidBody(&rigidBody);
btMultiBodyPoint2Point joint(world.getArticulationView(tree), treeLink - 1,
    &rigidBody, btVector3(0, 0, 0), btVector3(0, 0, 0));
world.addMultiBodyConstraint(&joint);

world.stepSimulation(btScalar(1.) / 60, 1, btScalar(1.) / 60);
const btConstraintStatus status = world.getArticulationStatus();
world.removeMultiBodyConstraint(&joint);
world.removeArticulation(tree);
world.removeRigidBody(&rigidBody);
if (!status.isOk()) return;
```

- 树接口和碰撞形状接口统一按树索引，根是 `0`。Bullet 约束用原生索引，根是 `-1`、树 link `i` 是 `i - 1`。传给 Bullet 约束的局部锚点和碰撞几何都在 COM 帧。需要碰撞偏置时可用 Bullet compound shape。未配置形状的 link 仍可挂关节。需要 Bullet 自碰撞时，在登记形状前设置 view 的 `setHasSelfCollision(true)`，适用 Bullet 的父子碰撞规则。
- 普通刚体约束使用 `addConstraint`，原生 Bullet MultiBody 继续使用 `addMultiBody`。迁入树使用 `addArticulation`。世界持有 Bullet 端点和 link collider，调用方持有树、形状和约束。撤下树会从世界移除引用其端点的 MultiBody 约束，调用方负责管理约束对象。
- 每树可配置位置／速度次数、armature、持续 link 力／力矩、关节力和施力时序。默认使用世界重力，`addArticulation` 和 `setArticulationInput` 的最后一个参数可设为 `false`，启用输入中的指定重力。对 view 调用 `addBaseForce`、`addLinkForce`、对应 torque 或 `addJointTorque` 可增加本次 Bullet `stepSimulation` 的外力，按原生 Bullet 的外层 `clearForces` 清理。
- 修改位姿和速度时使用树的 `setState`。树在步间用 `writeBinary`／`readBinary` 保存恢复。场景配置负责记录形状、碰撞过滤、外部约束及 `btPhysXArticulationTgsInput`。以恢复结果重建端点，或把恢复对象的状态用 `setState` 写入现有同拓扑树。已注册树整体替换定义后，先撤下并重新注册。`serialize` 在含迁入树时报告 `BT_CONSTRAINT_UNSUPPORTED`；可先记录树归档及场景绑定。
- 关节树的暂存状态和质量因子只供当前子步使用。请在步间改变注册、形状、输入和拓扑，按 Bullet 的对象生命周期管理约束和碰撞器。检查 `getArticulationStatus()` 处理步进失败。

## 调度与源版边界

Bullet 刚体及原生 MultiBody 按原生世界更新。迁入树的 Bullet 端点用于几何、Jacobian 和约束反馈，整树受力、质量响应、TGS 子步、状态积分均由迁入实现负责。Bullet 行在帧头几何上准备，迭代期间以共同广义速度计算剩余误差。不同的 Bullet 和各树迭代次数可同时使用，较短的树仍会收到后续 Bullet 扫描的速度增量。当前活动行按单批执行。

PhysX 5.6.1 的扩展 1D 和接触行在位置阶段消费子步运动、各自的行参数与冲量界。混合世界的外部关节、碰撞和摩擦使用 Bullet 构建和求解，接触参数、缓存、回弹、摩擦组合及 split impulse 使用 Bullet 规则。原生 PhysX 接触及摩擦、树内限位和驱动、睡眠、树端 CCD、完整混合场景归档，以及普通刚体 TGS 行与迁入树的同场调度属于后续范围。现有 `btPhysXTgsDynamicsWorld` 继续用于普通刚体 TGS。 [PhysX TGS 调度](/home/ai/wangky/physics/PhysX/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp) · [PhysX 扩展接触和 1D 行](/home/ai/wangky/physics/PhysX/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp)

## 代码位置

| 层 | 文件 |
|---|---|
| 树定义、状态及 Bullet 端点 | `btPhysXArticulation.{h,cpp}`、`btPhysXArticulationDynamicsWorld.{h,cpp}` |
| 行与响应 | `btMultiBody.h`、`btMultiBodyConstraint.{h,cpp}`、`btMultiBodyConstraintSolver.{h,cpp}`、`btPhysXArticulationTgs.{h,cpp}` |
| 刚体端点解析 | `btMultiBodyPoint2Point.cpp`、`btMultiBodyFixedConstraint.cpp`、`btMultiBodySliderConstraint.cpp`、`btMultiBodyDistanceConstraint.cpp`、`btPhysXMultiBodyFixedConstraint.cpp`、`btPhysXMultiBodyRevoluteConstraint.cpp` |
| 混合扫描与状态同步 | `btPhysXArticulationDynamicsWorld.{h,cpp}`、`btPhysXArticulationTgs.{h,cpp}` |
| 注册与验证 | `src/BulletDynamics/CMakeLists.txt`、`test/PhysXArticulationState/CMakeLists.txt`、`test_physx_articulation_hybrid.cpp` |

上述实现文件位于 `src/BulletDynamics/Featherstone`。本次扩展了 `btMultiBody` 虚接口，使用本版头文件和重新编译的 Bullet 库构建依赖项目。 [世界入口](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h) · [专项源码](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_hybrid.cpp)

## 验收与复现

```bash
PROJECT=/home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
BUILD_DIR="$PROJECT/build/articulation-hybrid-phase3-reproduce"
"$CMAKE_BIN/cmake" -S "$PROJECT" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON -DBUILD_UNIT_TESTS=ON \
    -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
    -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF \
    -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF
"$CMAKE_BIN/cmake" --build "$BUILD_DIR" --target Test_PhysXArticulationHybrid Test_PhysXArticulationTgs Test_PhysXArticulationState -j6
"$CMAKE_BIN/ctest" --test-dir "$BUILD_DIR" -V -R '^PhysXArticulation(State|Tgs|Hybrid)_' --no-tests=error
```

混合专项 11/11。双精度含旧回归 120/120，单精度 23/23，ASan／UBSan 49/49，原生 SDK 对照 11/11。混合组用解析冲量、动量及单步状态核对。原生 SDK 只参与顺序 1、2 的状态、整树响应与独立 TGS 回归。 [验证报告与日志](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-hybrid-phase3-20261126-v2/report.md)
