# PhysX Articulation 关节树与公共状态

> 2026-12-15 更新。参见[顺序 16 · Articulation 缓存与动力学查询](native-articulation-cache.md)。`btPhysXArticulation` 已接入固定根和浮动根的选择性缓存、六轴转换、树响应查询和步后回读。缓存可跨步复用，重建树或切换根后重新分配。归档兼容旧版，有缓存载荷时写 `BTPXART7`。

本阶段完成《约束分类》第 16–17 行的 `eFIX`、`ePRISMATIC` 关节树构建和状态读写。参照 4090 上的 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。生产入口是 [btPhysXArticulation.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulation.h)。

| 层 | 本阶段交付 |
|---|---|
| 约束构建 | 校验单根树、父子顺序、基座模式、actor 关节帧、质心帧、质量、主惯量和活动轴。建立 joint DOF 双向索引。 |
| 后端准备 | 将关节帧转到父子 COM 坐标，按根状态和活动轴生成所有 link 的世界位姿和 COM 速度，通过公共 `btConstraintCoordinateProvider` 读取。 |
| 求解与回写 | 提供原子状态写入、位姿／速度重新传播和步间保存恢复。整树质量响应、TGS 子步与同世界混合属于后续阶段。 |

## 状态合同

- 根 link 的树内索引为 `0`，没有 inbound joint。其他 link 的父索引必须在其前面。公共 `btConstraintObjectRef(treeId, BT_CONSTRAINT_MULTIBODY_LINK, linkIndex - 1)` 以 `-1` 表示根，树 ID 由调用方稳定分配。
- `m_parentPose` 和 `m_childPose` 分别在父、子 actor 局部坐标系内。`m_comLocalPose` 是 link 质心帧相对 actor 的位姿，`m_inertia` 是该质心帧的三个主惯量。质量和主惯量必须为有限正值。
- `FIX` 的六轴均锁定。`PRISMATIC` 的 X、Y、Z 中至多一轴活动，活动轴可选 `FREE` 或 `LIMITED`。全锁定的移动关节在构建时转换成 `FIX`，与源版入场处理一致。`LIMITED` 在本阶段确定活动 DOF 并保留轴模式，限位上下界和冲量行为在内部限位阶段实现。
- 正位移沿父关节帧的正轴，`childActor = parentActor * parentPose * translateAxis(q) * inverse(childPose)`。子 link 的 COM 线速度是父 COM 线速度加上父角速度对 COM 偏移的叉乘，再加上移动轴速度。`q` 与 `qd` 分别为长度和长度／时间。
- 根状态以 actor 世界位姿和世界坐标下的 COM 线速度／角速度保存。固定基座标志独立于状态字段，关节 DOF 数始终只统计活动关节轴。源版允许在求解前通过 API 写入固定基座的线角速度，该写入参与运动学查询，固定基座在动力学步进时的约束由后续后端执行。
- 关节状态数组按树内 link 和轴索引，公共 provider 返回被查询 link 的入关节活动坐标。源版低层 cache 可对 link 重排，对照需按 link 和轴映射。`setState` 在返回前同步派生状态。测试 SDK 时先显式 `updateKinematic(ePOSITION)`，再比较 link 结果。

树构建、状态写入和归档恢复采用先校验再发布。非法拓扑、帧、质量／惯量或状态维度会返回状态码和对应 link 索引。`getLink*` 返回的只读指针应在树重建前使用，`getLinkState` 的指针也会在状态写入时失效。 [PhysX 5.6.1 Articulation 状态与缓存](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/Articulations.html#joint-positions-and-velocities) · [源版运动学传播](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L3212)

## C++ 用法

```cpp
#include "BulletDynamics/Featherstone/btPhysXArticulation.h"

btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
links.resize(3);
links[1].m_parentIndex = 0;  // FIX
links[2].m_parentIndex = 1;
links[2].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
links[2].m_motion[BT_CONSTRAINT_Y] = BT_CONSTRAINT_FREE;

btPhysXArticulationState initial;
initial.m_jointPosition.push_back(btScalar(0.15));
initial.m_jointVelocity.push_back(btScalar(-0.3));
btPhysXArticulation tree;
btConstraintStatus status = tree.initialize(1001, true, links, &initial);
if (status.isOk())
{
    btConstraintCoordinateState slider;
    status = tree.read(btConstraintObjectRef(1001, BT_CONSTRAINT_MULTIBODY_LINK, 1), slider);
}
```

更新时复制 `getState()`，用 `getDofIndex(linkIndex, axis)` 找到活动坐标，修改后调用 `setState`。持久化使用 `writeBinary(bytes)` 与 `readBinary(data, size)`。读回时重新派生所有 link 状态。归档布局见 [描述格式](description-format.md)。

## 验证与结果

```bash
PROJECT=/home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
BUILD_DIR="$PROJECT/build/articulation-state-reproduce"

"$CMAKE_BIN/cmake" -S "$PROJECT" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON -DBUILD_UNIT_TESTS=ON \
    -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
    -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF \
    -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF
"$CMAKE_BIN/cmake" --build "$BUILD_DIR" --target Test_PhysXArticulationState -j6
"$CMAKE_BIN/ctest" --test-dir "$BUILD_DIR" -V -R '^PhysXArticulationState_'
```

在另一构建目录配置 `-DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON -DPHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX`，编译 `Test_PhysXArticulationStateNative`，用 `ctest -V -R '^PhysXArticulationStateNative_'` 运行 SDK 对照。可选 SDK 只供测试目标链接。状态和运动学使用 `BulletDynamics`、`LinearMath`，现有 Bullet 刚体和 MultiBody 仿真继续使用各自的世界和求解器。

专项覆盖分叉树、三个移动轴、偏心／旋转质心、固定／浮动基座、拓扑与状态失败回滚、每种关节的 729 组轴模式，以及归档损坏和截断。独立结果目录包含配置、构建、CTest 和原生初始化同步前的诊断日志。 [4090 结果目录](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1)

| 构建和测试 | 通过数 | 证据 |
|---|---:|---|
| 双精度、关闭 SDK，含 5 项专项及原 Bullet 和约束回归 | 101/101 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/double/ctest.log) |
| 双精度原版 `Test_BulletDynamics_PASS` | 1/1 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/double-stock/ctest.log) |
| 单精度、关闭 SDK | 5/5 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/float/ctest.log) |
| 双精度 ASan＋UBSan，关闭 SDK | 13/13 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/sanitizer/ctest.log) |
| 原生 PhysX 5.6.1 CPU 状态对照 | 5/5 | [CTest](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/native/ctest.log) |

SDK 对照采用 `2e-5` 绝对容差。最大位置误差约 `1.15e-6`，最大旋转基向量误差约 `6.31e-7`，最大线速度误差约 `1.32e-6`，最大角速度误差约 `4.62e-8`，最大关节坐标／速度误差约 `9.54e-8`。树模式、自由度数及逐轴类型比对相等。对照流程在入场后先显式同步。入场后立即读取源版 link 的诊断中，写入的关节坐标已经可读，部分派生位姿仍相差约 `0.63`。`bullet_p` 的 `initialize` 和 `setState` 在返回时已发布派生状态。 [同步前诊断](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-tree-state-20261119-v1/native-initialization-before-sync.log) · [源版状态同步契约](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/include/PxArticulationReducedCoordinate.h#L1486)

## 清单状态

| 清单项 | 当前验收范围 |
|---|---|
| `A-FIX`、`A-PRISMATIC` | 树构建、帧、DOF 与状态运动学 |
| `A-AXIS-MOTION` | 本阶段两种类型的轴组合和全锁定转换 |
| `A-STATE` | 根状态和活动关节位置／速度读写、派生状态、步间归档 |
| `M-BASE` | 固定／浮动标志及源版初始化状态 |

顺序 2 用此树接口作为唯一状态源，实现整树冲量响应及独立 TGS。顺序 3 接入 Bullet 同世界冲量交换。顺序 4 用同一套接口接入转动、连续转动和球形关节，扩展多轴和部分锁轴状态。树内限位、驱动和摩擦仍待后续迁移。 [整树响应与最小 CPU TGS](articulation-tgs-phase2.md) · [同世界混合](articulation-hybrid-phase3.md) · [转动及球形树关节](articulation-rotation-phase4.md)
