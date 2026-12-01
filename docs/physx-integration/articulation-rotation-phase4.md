# Articulation 转动及球形树关节

顺序 4 接入 `REVOLUTE`、`REVOLUTE_UNWRAPPED` 和 `SPHERICAL`。它们可以与 `FIX`、`PRISMATIC` 出现在同一棵树中，支持固定／浮动基座、独立 CPU TGS 和 Bullet 同世界混合。生产代码使用 BulletDynamics，验证采用 4090 上的 PhysX 5.6.1 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

| 阶段 | 实现 |
|---|---|
| 约束构建 | 树定义校验类型与轴模式，在父子 COM 帧间建立关节。转动关节至多一个活动角轴，球形关节支持任意一至三个活动角轴。全锁时归并为 `FIX`。 |
| 后端准备 | 运动学、响应和 Bullet 端点使用同一组活动轴与偏心力臂。整树因子统一消元 `Sᵀ Iᴬ S + diag(armature)`，球形关节的多轴惯量包括交叉项。任一 link 或广义冲量可传播至全树。 |
| 求解与回写 | 共用既有 TGS 时序、陀螺／科氏偏置、浮动基座动量修正和混合速度交换。位置轮沿用源版的标量推进及球形四元数推进，速度轮只更新速度。完成后由树发布位姿并同步 Bullet 端点。 |

## 状态与参数

- 活动角轴按 `TWIST`、`SWING1`、`SWING2` 顺序紧凑存储。位置单位是 rad，速度是子关节轴上的相对角速度分量，armature 单位是质量乘长度平方。移动态保持原有线单位。通过 `getDofIndex` 按 link 和轴定位状态及载荷。
- 转动角按照源版 `computeAndEnforceJointPositions` 在 TGS 回写时处理。`REVOLUTE` 越过 ±2π 时加减 4π，并使用源版极值保护。`REVOLUTE_UNWRAPPED` 保存连续累计角。树的批量状态可直接传入已有仿真输出的角度。
- 球形位置是关节帧中的旋转向量。初始化由活动位置分量构造旋转，速度使用活动角轴的实际空间运动列。位置轮积分子 link 的世界角速度，经父子关节帧还原相对旋转，再写回活动位置分量。
- 源版球形姿态推进保留完整相对朝向。对于部分锁轴的关节，发布的活动旋转向量分量可能不足以重建实际姿态。`m_sphericalPositionResidual` 保存其余分量，按树 link 索引，空数组表示零。锁轴仍无速度或力矩自由度。含该数组的快照用 `BTPXART2`，读取兼容 `BTPXART1`。手动从活动角度重新设姿态时可以清空该数组。
- `LIMITED` 可随树定义和状态保存，相应内部限位求解随限位与驱动阶段接入。独立和混合入口当前返回 `BT_CONSTRAINT_UNSUPPORTED`。`FREE` 可直接求解。

轴合法性及回写规则对应固定提交的源文件。 [轴模式校验](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/physx/src/NpArticulationJointReducedCoordinate.cpp#L96) · [球形位姿传播](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L1578) · [角度回写](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp#L1924)

## 接入

根 link 的索引是 `0`，树内其他 link 使用定义数组的索引。示例将子 link 配置为活动角轴 `TWIST` 和 `SWING2` 的球形关节。

```cpp
btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
links.resize(2);
links[1].m_parentIndex = 0;
links[1].m_jointType = BT_CONSTRAINT_ART_SPHERICAL;
links[1].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
links[1].m_motion[BT_CONSTRAINT_SWING2] = BT_CONSTRAINT_FREE;

btPhysXArticulation tree;
if (!tree.initialize(1, true, links).isOk()) return;
btPhysXArticulationState state = tree.getState();
state.m_jointVelocity[tree.getDofIndex(1, BT_CONSTRAINT_SWING2)] = btScalar(0.4);
if (!tree.setState(state).isOk()) return;

btPhysXArticulationTgsInput input;
btPhysXArticulationTgs solver;
const btConstraintStatus status = solver.step(tree, btScalar(1.) / 60, input);
if (!status.isOk()) return;
```

同世界用同一树对象调用 `btPhysXArticulationDynamicsWorld::addArticulation`，并经 `getArticulationView` 接 Bullet 外部约束。view 用 Bullet 的 link 索引及 COM 局部锚点，球形姿态从树旋转向量换算为 Bullet quaternion，速度和施力只占用实际活动轴。树的 `getState` 和 `setState` 提供一致的物理坐标。部分锁轴和三轴球形共用相同的 Bullet Jacobian 循环。连接到迁入树的原生 Bullet 球形电机和限位会被拒绝，状态可通过 `getArticulationStatus` 查询。原生 Bullet 电机通过本世界约束列表驱动其支持的标量坐标。 [世界注册和碰撞示例](articulation-hybrid-phase3.md)

## 源版差异与后续范围

树的阶段速度可用 `btPhysXArticulationTgs::getLinkVelocity` 在回写前读取。固定基座的 PhysX TGS 把冻结帧速度发布到 link，`bullet_p` 的 `getLinkState` 使用提交后的姿态和广义速度重新计算 link 速度。原生对照分别比较同语义的速度以及最终姿态和 q/v。源版对照关闭关节摩擦和 link 阻尼，速度上限置于测试区间之外。 [PhysX TGS 回写](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp#L2255)

混合世界的外部约束、碰撞和摩擦仍由 Bullet 构建与求解。后续范围包括树内限位、驱动、摩擦、速度上限、附加约束及原生 PhysX 接触／摩擦。

## 改动与复现

| 层次 | 修改文件 |
|---|---|
| 构建与状态 | `btPhysXArticulation.{h,cpp}` |
| 整树准备和 TGS | `btPhysXArticulationTgs.{h,cpp}`、`Dynamics/btPhysXTgsStep.h` |
| 混合端点与 Jacobian | `btPhysXArticulationDynamicsWorld.{h,cpp}`、`btMultiBody.{h,cpp}` |
| 测试 | `test/PhysXArticulationState` 的 CMake、公共 fixture、树状态、转动专项及原生 SDK 验证 |

主要实现位于 `src/BulletDynamics/Featherstone`。 [转动专项源码](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_rotation.cpp)

```bash
PROJECT=/home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
BUILD_DIR="$PROJECT/build/articulation-rotation-phase4-reproduce"
"$CMAKE_BIN/cmake" -S "$PROJECT" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON -DBUILD_UNIT_TESTS=ON \
    -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
    -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF \
    -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF
"$CMAKE_BIN/cmake" --build "$BUILD_DIR" --target Test_PhysXArticulationRotation -j6
"$CMAKE_BIN/ctest" --test-dir "$BUILD_DIR" -V -R '^PhysXArticulationRotation_' --no-tests=error
```

源版对照在独立目录配置 `BUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON` 和 `PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX`，构建 `Test_PhysXArticulationStateNative`，再运行 `ctest -V -R '^PhysXArticulationRotationNative_'`。 [验收报告及原始命令](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-rotation-phase4-20261126-v1/report.md)
