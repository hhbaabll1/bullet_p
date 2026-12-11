# Articulation 内部限位、驱动与摩擦

顺序 5 在 4090 的 `bullet_p` 实现。参照 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb` 的 reduced-coordinate articulation CPU TGS。

## 约束构建

`btPhysXArticulation` 管理入树关节参数。轴由现有 `btConstraintAxis` 指定，`getDofIndex(link, axis)` 可查询其活动坐标。支持 `PRISMATIC`、`REVOLUTE`、`REVOLUTE_UNWRAPPED`、`SPHERICAL` 的活动轴。`FIX` 和全锁定关节由树的拓扑处理，活动关节的 `LOCKED` 轴没有独立求解行。

| 参数 | 约定 |
|---|---|
| `m_lower / m_upper` | `LIMITED` 轴的硬上下界，可相同。平移使用场景长度单位。球形分量在 ±π，回绕转动在 ±2π，连续转动不限制角度范围 |
| `m_driveType` | `NONE`、`FORCE`、`ACCELERATION`。刚度、阻尼、位置和速度目标按同一轴的平移或角度单位使用 |
| `m_maxForce` | `m_driveLimitsAreForces=true` 时按整步时长从力或力矩换算为冲量，默认按冲量。性能包络启用时使用其速度和力矩/力限制 |
| `m_envelope` | 最大力/力矩、最大执行器速度、速度-力梯度、速度相关阻力。正的 `m_maxEffort` 启用 |
| `m_staticFrictionEffort / m_dynamicFrictionEffort / m_viscousFrictionCoefficient` | 每轴静、动和黏性摩擦。静摩擦上限至少为动摩擦上限。按源版 CPU 判定，静摩擦或黏性系数非零时启用每轴模型 |
| `m_frictionCoefficient` | 关节级旧式摩擦，使用传入子树的力和力矩。默认参数块为 0.05 |
| `m_maxVelocity` | 每轴线速度或角速度上界，默认参数块为 100 |

`setJointParameters(link, parameters)` 整块校验并更新。新树的未配置活动入树关节自动使用 PhysX 的默认摩擦和速度上界。`getJointParameters` 返回有效参数。未配置的 `LIMITED` 轴使用零上下界。参数或默认模式更新会使当前帧的准备失效，步间更新可继续使用混合绑定。 [默认模式与兼容用法](articulation-native-acceptance.md)

## 约束转换与后端准备

`btPhysXArticulationInternal.cpp` 从已有 COM 帧、活动轴和整树因子准备内部行。在初始几何冻结父子两侧的 Jacobian。平移行使用关节锚点的力臂，角行使用子关节角轴。该行的成对单位冲量通过 `btPhysXArticulationResponse` 求响应，复用固定／浮动基座与 armature。每个 link 的 CFM 等于设定比例除以 `m_lengthScale`，再乘以 COM 处单位线冲量响应的最大对角元。内行取父子 CFM 的最大值，固定根端使用零。`m_linkCfmScales` 按 link 顺序，缺省比例为 0.025。

限位缓存帧初误差和上下独立冲量。驱动使用隐式 PD，从响应、位置子步、整步、目标坐标和目标速度预计算系数。多活动轴球形按 PhysX 的子 COM 轴构造目标四元数并取同半球误差。旧摩擦用帧初无约束加速度和隔离刚体载荷计算子树传递力及力矩。配置了速度上界的轴复用原版的帧初打包 DOF 全树速度缩放，迭代则读实际轴的速度上界。

## 约束求解与状态

父关节先于子树。每个活动 DOF 依次处理旧摩擦、隐式驱动、每轴摩擦、预测位置限位、速度限制。位置阶段按冻结行投影累计位移，施加整树冲量后才推进关节和根。速度阶段使用已累计的冲量和位移，并按源版移除越界位置纠正项。有限位平移坐标推进后钳位。转动回绕、球形姿态和浮动基座动量处理复用阶段 4。

普通驱动的力/冲量界使用整步。逐位置子步加载外力时，每轴摩擦和性能包络在位置迭代使用位置子步时长，速度阶段使用整步。包络同时计入本轴外加广义力。摩擦、驱动与位置限位的帧内冲量在每步准备时重置。

步边界归档保存显式入树参数、目标、坐标、速度及部分球形的残余分量。开启原生默认值时使用 `BTPXART5`。阶段 5 的显式参数归档 `BTPXART3` 和其他旧版均可读取，恢复为兼容模式。载荷、迭代数、CFM 输入和驱动力单位标志由调用方随 `btPhysXArticulationTgsInput` 保存。 [版本详情](description-format.md#articulation-步间状态归档)

## 使用

示例假设 link 1 的 `BT_CONSTRAINT_X` 是已在树描述中设置为 `BT_CONSTRAINT_LIMITED` 的平移轴。

```cpp
btPhysXArticulationJointParameters joint;
joint.m_frictionCoefficient = 0;
btPhysXArticulationJointAxisParameters& x = joint.m_axes[BT_CONSTRAINT_X];
x.m_lower = btScalar(-0.2);
x.m_upper = btScalar(0.4);
x.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
x.m_stiffness = 80;
x.m_damping = 8;
x.m_targetPosition = btScalar(0.15);
x.m_maxForce = 20;
x.m_staticFrictionEffort = btScalar(0.8);
x.m_dynamicFrictionEffort = btScalar(0.5);
x.m_viscousFrictionCoefficient = btScalar(0.12);
x.m_maxVelocity = 3;
btConstraintStatus status = tree.setJointParameters(1, joint);
// Handle unsuccessful status before starting the step.

btPhysXArticulationTgsInput input;
input.m_driveLimitsAreForces = true;
input.m_positionIterations = 8;
input.m_velocityIterations = 2;
```

- 独立关节树 TGS 使用 `btPhysXArticulationTgs::step(tree, dt, input)`，分阶段使用 `begin/startIteration/endIteration/finish`。运行仅链接 Bullet 库。
- 同世界混合使用 `world.addArticulation(tree, input)`，`world` 为 `btPhysXArticulationDynamicsWorld`。外部 Bullet 约束可用 `world.getArticulationView(tree)` 获取端点，碰撞形状用 `setLinkCollisionShape`。Bullet 每轮读取 TGS 树当前速度，回传冲量后内部行参与同一轮。若 Bullet 的额外迭代在树的位置推进结束后改写速度，会再做相应的内部速度迭代。

## 源版对照与范围

原版使用递归传播和延迟冲量。本实现把活动行的成对冲量经现有整树响应即时展开，CFM 和内部行准备也复用该因子。大树的计算开销和缓存优化待单独评估。Bullet 混合采用阶段 3 的交替调度，Bullet 负责外部约束行、碰撞、接触法向和接触摩擦。后续阶段继续覆盖附加链接、Mimic、tendon、耦合和 PhysX 接触。原版 SDK 在此阶段用于测试对照。

源版入口见 [公开关节参数](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/_api_build/classPxArticulationJointReducedCoordinate.html)、[CPU TGS 内部行和顺序](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp)、[整树响应、CFM 和传递载荷](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp)、[隐式驱动、限位和摩擦算子](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/shared/DyCpuGpuArticulation.h)。

## 复现

打开 `BUILD_UNIT_TESTS` 后构建 `Test_PhysXArticulationInternal` 和 `Test_PhysXArticulationHybrid`。原版对照另需 `BUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON`、`PHYSX_SOURCE_ROOT`、PhysX CPU-only release 库和 `Test_PhysXArticulationStateNative`。

```bash
cmake --build "$BUILD_DIR" --target Test_PhysXArticulationInternal Test_PhysXArticulationHybrid
ctest --test-dir "$BUILD_DIR" --output-on-failure -R '^PhysXArticulation(Internal_|Hybrid_internal_rows$)'
cmake --build "$ORACLE_BUILD_DIR" --target Test_PhysXArticulationStateNative
ctest --test-dir "$ORACLE_BUILD_DIR" --output-on-failure -R '^PhysXArticulationInternalNative_'
```

4090 正式回归为双精度 131/131、单精度 34/34、ASan／UBSan 60/60、原版 PhysX 对照 23/23。 [日志目录与轨迹误差](../../test/PhysXArticulationState/results/articulation-internal-phase5-20261202-v1/report.md)
