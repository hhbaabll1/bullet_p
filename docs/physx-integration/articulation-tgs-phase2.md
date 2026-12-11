# Articulation 整树响应与最小 CPU TGS

多刚体顺序 2 在已迁入的 `FIX`／`PRISMATIC` 关节树上实现固定和浮动基座的独立 CPU TGS。移动轴设为 `FREE`。范围包括重力、link 质心外力与力矩、广义关节力、armature、整树冲量传播和状态回写。源版为 PhysX 5.6.1 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

| 阶段 | 实现 |
|---|---|
| 约束构建 | 使用 `btPhysXArticulation` 的内部关节、活动轴和帧。`evaluateState` 用同一运动学实现计算暂存位姿，步结束后再发布状态。 |
| 后端准备 | `btPhysXArticulationResponse::prepare` 在初始帧把惯量转到世界坐标，在整树上消元并缓存 `S`、`IᴬS` 和 `SᵀIᴬS + armature`。一次输入可包含多个 link 和关节冲量，反向汇总后正向传播，保留同树交叉项。 |
| 求解与回写 | `btPhysXArticulationTgs` 用预备响应计算无约束外力、陀螺项和科氏／离心偏置。位置迭代推进 COM 位姿和关节坐标，速度迭代可接受冲量且不增加仿真时间。浮动基座按源版校正角动量幅值、线动量与质心位移后回写。 |

生产代码通过 BulletDynamics 运行。顺序 3 用同一份响应和分阶段 TGS 接口实现 Bullet 同世界耦合，顺序 4 把这套响应扩展到转动及球形树关节。内部限位、驱动、摩擦、速度限位、Mimic、腱和 PhysX 接触属于对应后续阶段。独立及混合入口遇到 `LIMITED` 返回 `BT_CONSTRAINT_UNSUPPORTED`。当前负载接口使用公共重力和显式力／力矩，源版对照关闭 link 阻尼及两套关节摩擦，速度上限设在测试工作区间之外。 [同世界混合](articulation-hybrid-phase3.md) · [转动及球形树关节](articulation-rotation-phase4.md)

## 复用点

- 普通关节世界和关节树调用同一 `btPhysXTgsStep` 计时、迭代判定和无角位移裁剪的姿态推进。刚体的线／角因子仍由调用方处理。 [公共 TGS 时序](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Dynamics/btPhysXTgsStep.h) · [普通关节使用处](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp)
- 公共状态、帧、活动 DOF、版本化归档和向量校验由原接口提供。阶段 2 只扩充无发布的状态计算和版本检查。帧内的载荷、armature 与中间状态由步进调用方管理，已有 `BTPXART1` 继续保存树和步间状态。 [关节树公共状态](articulation-tree-state.md)
- 整树响应复用 Bullet 的空间向量、惯量、平移和外积。`btMultiBody` 原有外积与新响应使用同一函数。浮动基座动量回写通过明确的 `addAngular` 和 `addLinear` 更新两部分。 [空间代数](/home/ai/wangky/physics/bullet_p/src/LinearMath/btSpatialAlgebra.h)
- 普通关节行使用各端刚体的独立逆质量。Articulation 的响应由整树因子统一处理，给将来混合约束的多个端点和耦合自由度共用。 [整树响应与步进](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulationTgs.cpp)

## 使用

```cpp
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"

// tree is an initialized btPhysXArticulation with FIX and FREE PRISMATIC links.
btPhysXArticulationTgsInput input;
input.m_gravity.setValue(0, btScalar(-9.81), 0);
input.m_positionIterations = 4;
input.m_velocityIterations = 1;
btPhysXArticulationTgs solver;
btConstraintStatus status = solver.step(tree, btScalar(1.0 / 60), input);
```

`m_linkForces` 按树内 link 顺序填写，`m_jointForces` 和 `m_armature` 按 `getDofIndex` 的顺序填写。空数组表示零。力矩及角冲量以 link 的世界质心为参考点。`m_externalForcesEveryPositionIteration` 默认关闭，外力在整步开始时使用一次。打开后外力和关节力在每次位置迭代前按子步用量施加。陀螺、科氏和离心项仍在帧头准备，整帧复用同一质量响应。 [源版力施加时序](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/RigidBodyDynamics.html#tgs-force-application)

分阶段使用时调用 `begin`，对位置和速度阶段分别调用 `startIteration`、可选的 `applyImpulse` 和 `endIteration`，完成后 `finish`。`getWorkingState` 是暂存的根位姿、关节坐标和相应速度，`getLinkVelocity` 是冻结因子所在帧的当前求解速度。调用方可用 `tree.evaluateState` 读取位置阶段的派生几何。树只在 `finish` 发布状态。改写树状态会让未完成的步返回 `BT_CONSTRAINT_STALE_FRAME`，`cancel` 可释放暂存步。

只查询响应时使用 `btPhysXArticulationResponse::prepare(tree, armature)`，再调用 `computeImpulseResponse(linkImpulses, jointImpulses, delta)`。响应对象描述准备时的帧，输入拓扑、位姿或 armature 变更后要重新准备。多个同树端点应放入同一批冲量。

## 验收与复现

```bash
PROJECT=/home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
BUILD_DIR="$PROJECT/build/articulation-tgs-phase2-reproduce"
"$CMAKE_BIN/cmake" -S "$PROJECT" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON -DBUILD_UNIT_TESTS=ON \
    -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
    -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF \
    -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF
"$CMAKE_BIN/cmake" --build "$BUILD_DIR" --target Test_PhysXArticulationTgs Test_PhysXArticulationState -j6
"$CMAKE_BIN/ctest" --test-dir "$BUILD_DIR" -V -R '^PhysXArticulation(State|Tgs)_'
```

SDK 对照在独立构建目录启用 `BUILD_PHYSX_ARTICULATION_STATE_ORACLE`，并设 `PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX`。构建 `Test_PhysXArticulationStateNative`，运行 `ctest -V -R '^PhysXArticulation(StateNative|TgsNative)_'`。响应对照用源版 CRB 质量矩阵和 Dense Jacobian 独立求解。源版的 CRB 查询返回 link 惯量，求解对照按源版低层 TGS 规则在关节对角加 armature。固定和浮动各有 37 组冲量，最大分量误差 `8.97e-8`（阈值 `2e-5`）。

四组独立仿真各跑 180 步，包括固定基座、浮动基座、外力按子步施加及全 FIX 浮动树。首步最大位置误差 `1.12e-6`，轨迹最大位置误差 `2.45e-5`，最大线速度误差 `2.12e-5`。首步和轨迹阈值分别为 `2e-5` 和 `3e-4`。原生 SDK 为单精度，参考对照使用双精度 `bullet_p`。配置、Junit、识别零摩擦回退及浮动基座修正的诊断在独立目录。 [结果目录](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tgs-phase2-20261119-v1)

| 构建和测试 | 通过数 | 记录 |
|---|---:|---|
| 双精度、SDK 关闭，含原版 Bullet、普通关节、混合刚体世界及多刚体专项 | 109/109 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tgs-phase2-20261119-v1/double/ctest.log) |
| 单精度、SDK 关闭，树状态与 TGS 专项 | 12/12 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tgs-phase2-20261119-v1/float/ctest.log) |
| 双精度 ASan／UBSan，含公用接口及普通关节回归 | 38/38 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tgs-phase2-20261119-v1/sanitizer/ctest.log) |
| PhysX CPU SDK 对照，顺序 1 回归 5 项、顺序 2 新增 6 项 | 11/11 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tgs-phase2-20261119-v1/native/ctest.log) |

`A-FIX`、`A-PRISMATIC`、`M-BASE` 增加阶段 2 动力学与 TGS 验收。`A-ARMATURE` 在整树响应及单树步进消费，数值由每步输入提供。`A-STATE` 增加步间 TGS 回写和归档后续步测试。 [源版正向动力学与回写](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp#L2255)
