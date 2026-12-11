# PhysX Spherical 普通刚体关节

Distance、Fixed、Revolute、Prismatic、Spherical 共用 Bullet/TGS 后端选择和普通关节归档。Spherical 支持刚体/刚体及任一侧为世界，静态端点和运动学端点沿用共享刚体响应。源版为 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。生产库只链接 Bullet。

| 阶段 | Spherical 的实现 |
|---|---|
| 约束构建 | `btPhysXSphericalConstraint` 从 COM、actor 或世界帧计算两端球锚点。沿 A 帧三轴生成平移等式行，保留三个转动自由度。启用 limit 时从相对四元数分离 swing 与 X 轴 twist，将 Y/Z swing 投影到源版椭圆边界并计算轴和带符号误差。 |
| 后端准备 | 硬锥输出单边角不等式、锥内 KEEPBIAS 与可选回弹。软锥输出单边力式弹簧行，锥内也保留此行。与 Prismatic 共用 `btPhysXOrdinaryRigidJoint` 的 Bullet 行适配，TGS 继续使用现有预处理、质量/惯量响应和子步设置。 |
| 求解与状态 | 共用世界内核、外力及子步、反力、断裂与修复。普通关节工厂可直接创建 Spherical，共用稳定 ID、碰撞开关及保存恢复。 |

默认锥半角 Y/Z 均为 π/2，限位关闭，回弹系数为 0，回弹阈值为 0.5 rad/s，刚度及阻尼为 0。Y/Z 合法范围为 (0, π)，长度与角度采用项目现有单位。非零刚度或阻尼选择软锥。角度读取使用 `getSwingYAngle()` 和 `getSwingZAngle()`，符号与 A、B 帧顺序相关。源公式来自 `ExtSphericalJoint.cpp`、`ExtConstraintHelper.h`、`CmConeLimitHelper.h` 与 `PxMathUtils.h`。移植的椭圆中间计算使用 double，提高窄锥下的数值余量。

```cpp
// 已将 body 加入 btPhysXTgsDynamicsWorld。
btPhysXSphericalConstraint ball(worldFrame, body, bodyLocalFrame);
btPhysXSphericalParameters cone;
cone.m_limitEnabled = true;
cone.m_yAngle = btScalar(0.35);
cone.m_zAngle = btScalar(0.65);
if (!ball.setParameters(cone).isOk()) { /* 处理非法参数 */ }
world.addConstraint(&ball);
if (!world.setConstraintBackend(&ball, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
    { /* 处理路由错误 */ }

// 混合模式。原有 Bullet 关节添加后，显式指定 Bullet 后端。
world.addConstraint(&originalBulletJoint);
if (!world.setConstraintBackend(&originalBulletJoint, BT_CONSTRAINT_BACKEND_BULLET).isOk())
    { /* 处理路由错误 */ }
if (world.stepSimulation(dt, 0) < 0 || !world.getTgsStatus().isOk())
    { /* 处理步进错误 */ }
```

五类均选择 `BT_CONSTRAINT_BACKEND_PHYSX_TGS` 时，全部已迁移普通关节经 TGS 求解。混合场景可以在安全步间逐实例切换，也可将新关节选择为 `BT_CONSTRAINT_BACKEND_BULLET`。直接使用时沿用 `addConstraint` 的碰撞开关，使用归档工厂时由工厂管理。物体销毁前先从世界移除约束。共同参数通过 `setCommonParameters` 设置，包含两端独立质量/惯量缩放、启用、唤醒、反馈与断裂阈值。TGS 反力通过 `getPhysXTgsFeedback()` 读取，兼容的 COM 反力通过 `getSphericalFeedback()` 读取。

通过 `writeDescription` 创建稳定 ID 记录，再用 `btPhysXOrdinaryJointFactory` 创建。关节归档保存锥参数、帧、actor 偏置、启用/断裂以及后端。应用先恢复刚体状态与世界配置，再用公共 archive 和 factory 恢复关节。已有 Prismatic payload 和公共归档布局保持兼容。

## 验收

双精度 155/155，包括 60 个同输入 SDK 算例及 3 个 Bullet 核心测试。单精度无 SDK 92/92。ASan 和 UBSan 14/14。安装头 C++11 编译和无 SDK 链接检查通过。五类同场景测试检查全 TGS 的实际行数，以及加入 Bullet 原有约束后的交替轮数。归档测试比较恢复后的五类刚体状态。Spherical 的 11 个独立 SDK 轨迹全部通过，五类严格对照合计 58/60。Distance 的偏心锚点和阻尼两例仍未过原有阈值。

新结果位于 `/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/spherical-tgs-20261118-v1`。构建目录位于 `/home/ai/wangky/physics/bullet_p/build/spherical-tgs-20261118-v1`。COM/actor 帧、锥内行、twist 分离、两后端断裂和保存恢复均有回归。SDK 对照在独立无接触场景进行，每例 120 帧、dt=1/120 s、8 次位置子步及 2 次速度迭代。

```sh
cd /home/ai/wangky/physics/bullet_p
export CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake
export CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-spherical-float" "$PWD/test/PhysXPrismaticConstraint/results/my-spherical-float" OFF
PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX \
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-spherical-sdk" "$PWD/test/PhysXPrismaticConstraint/results/my-spherical-sdk" ON
```

SDK 复现脚本会保留全组严格对照的非零退出状态。只运行球关节专项可使用 CTest 正则 `^(OrdinaryJointTgs_(spherical_|five_joint_world)|OrdinaryJointNative(Operator|Rollout)_4_)`。

当前有可运行的普通刚体类别为五类。D6、Gear、RackAndPinion 仍在普通关节总清单中待实现。碰撞、接触、摩擦、岛管理和显式选择的 Bullet 约束继续由 Bullet 负责。Spherical MultiBody、整个 SDK 场景以及长期任意输入的轨迹等价不属于此次验收。
