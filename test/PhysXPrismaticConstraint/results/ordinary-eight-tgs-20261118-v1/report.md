# D6、Gear、RackAndPinion 迁移与八类普通刚体关节验收

Distance、Fixed、Revolute、Prismatic、Spherical、D6、Gear、RackAndPinion 已接入普通刚体世界。八类同链测试先全部走 TGS，再加入原有 Bullet Fixed 共享刚体，最后将三类新增关节切到 Bullet 并验证传动速度关系。源码参照为 PhysX 5.6.1 提交 7845321d31fa3619917ebe127ab5e08e73de0bdb。

| 阶段 | D6 | Gear、RackAndPinion |
|---|---|---|
| 构建 | 六轴锁定／受限／自由，分轴、径向、twist、单双 swing、椭圆锥和棱锥限位，保留可组合的限位、硬／软及回弹。Legacy、Swing/Twist、SLERP 驱动支持目标帧和速度。 | 从 Revolute、Prismatic 和 D6 读取实时坐标。复用跨周相位，保留比例符号、锚点方向、齿数与长度换算。Gear 生成角耦合行，Rack 生成线性／角混合行。 |
| 后端准备 | 公共行适配消费力或冲量界、力式／加速度式弹簧。TGS 使用 SLERP 排序及可选质量度量对角化。 | 公共适配准备耦合行的两端质量、惯量与锚点响应。 |
| 求解 | 共用 Bullet SI 入口与 TGS 子步、反馈、断裂及归档。 | 共用求解入口及归档，保留上次角采样和累计相位。 |

在 btPhysXTgsDynamicsWorld 中逐实例选择后端。全 TGS 模式将八类实例均选为 BT_CONSTRAINT_BACKEND_PHYSX_TGS。混合模式将需要走 Bullet 的实例设为 BT_CONSTRAINT_BACKEND_BULLET，允许原有 Bullet 约束共享端点。

```cpp
btPhysXD6Constraint sixDof(bodyA, bodyB, frameA, frameB);
btPhysXD6Parameters p;
p.m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LIMITED;
p.m_useLinear = true;
p.m_linear[0].m_lower = -0.1;
p.m_linear[0].m_upper = 0.2;
if (!sixDof.setParameters(p).isOk()) { /* 处理无效参数 */ }
world.addConstraint(&sixDof);
if (!world.setConstraintBackend(&sixDof, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
    { /* 处理路由错误 */ }

btPhysXGearConstraint gear(shaftA, shaftB, gearFrameA, gearFrameB);
if (!gear.setHinges(&hingeA, &hingeB, hingeAId, hingeBId).isOk() ||
    !gear.setGearRatio(2).isOk())
    { /* 处理引用或比例错误 */ }
world.addConstraint(&gear);
if (!world.setConstraintBackend(&gear, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
    { /* 处理路由错误 */ }
// RackAndPinion 使用 setJoints(&hinge, &slider, hingeId, sliderId)。
```

D6 轴序为 X、Y、Z、Twist、Swing1、Swing2。使用各限位时相应打开 m_useLinear、m_useDistance、m_useCone 或 m_usePyramid。径向半径放在 m_distance.m_upper，锥 Y/Z 半角放在 m_cone.m_lower/m_upper，棱锥 Y 界为 m_pyramid 的上下界，Z 界用 m_pyramidZLower/Upper。一轴 Swing 受限、另一轴自由时使用双锥，该模式下选择棱锥会返回参数错误。驱动通过 p.setAngularDriveConfig 和 p.setDrive 配置，默认模式为 Legacy。该服务器原生 SDK 新建 D6 的驱动上限按冲量解释。设置 m_driveLimitsAreForces=true 后按整帧 dt 换算。TGS 可用 m_improvedSlerp 启用原生的三行旋转预处理。

Gear 比例默认 0，RackAndPinion 默认 1，均可为正、负和零。Rack 的 setData 使用 2π × rackTeeth / (rackLength × pinionTeeth)，三个几何输入都须为正。绑定或更新比例会重置相位。Rack 保留源版点积方向系数及 0.001 阈值。直接创建时引用为借用指针，先移除耦合再释放坐标关节。持久化需要稳定 ID。公共工厂按引用关系创建对象，删除坐标关节会级联删除耦合。修改工厂对象的引用拓扑时需移除再建。保存／恢复继续使用 btPhysXOrdinaryJointArchive，应用先恢复刚体状态，再装载关节。

双精度常规回归 98/98，单精度无 SDK 95/95，ASan/UBSan 17/17。安装头 C++11 编译及无 SDK 链接检查通过。原生对照每例 120 帧，dt=1/120 s，8 次位置迭代和 2 次速度迭代。新增三类的 29 个严格独立轨迹全部通过，八类合计 87/89。余下两例是 Distance offset 和 damping。按 SDK 刚体输入重播的对照为 85/89，四个 Gear 案例仅四元数范数超过原 5×10⁻⁶ 阈值，最大 1.73×10⁻⁵。读取 SDK 角度并重算相位，最大相位差 9.25×10⁻⁵ rad。两边的相位状态各自更新。严格阈值及失败均保留。

D6 扩展 twist 在 Bullet 的矩阵姿态之上通过连续采样跟踪四元数半球，初次采样从最短等价姿态开始。Gear/Rack 相位按 PhysX float 语义采样，矩阵与四元数转换仍会引入舍入差。Articulation 坐标引用属于后续多刚体阶段。接触、摩擦、碰撞与岛管理继续由 Bullet 执行。新增关节由公共归档管理。

对照源码包括 ExtD6Joint.cpp、ExtGearJoint.cpp、ExtRackAndPinionJoint.cpp、ExtConstraintHelper.h、DyConstraintSetup.cpp 和 DyTGSContactPrep.cpp。生产执行无需 SDK。

```sh
cd /home/ai/wangky/physics/bullet_p
export CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake
export CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-ordinary-eight-float" "$PWD/test/PhysXPrismaticConstraint/results/my-ordinary-eight-float" OFF
PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX \
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-ordinary-eight-sdk" "$PWD/test/PhysXPrismaticConstraint/results/my-ordinary-eight-sdk" ON
```

SDK 模式保留严格对照的非零退出状态。可用 CTest 正则 ^(OrdinaryJointTgs_(d6_rows|eight_joint_world|coupling_archive)|OrdinaryJointNative(Operator|Rollout)_[567]_) 单独复现当前类别。结果位于 /home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-eight-tgs-20261118-v1。改前文件位于 /home/ai/wangky/physics/bullet_p/build/ordinary-eight-tgs-20261118-v1/before。


## 修改清单

以下文件位于 4090 的 /home/ai/wangky/physics/bullet_p 下。准确文件列表与 SHA256 见 source-manifest.json。应用和库需一起重编译。

| 文件 | 所属层及改动 |
|---|---|
| src/BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h/.cpp | D6 构建、查询、参数、扩展角与类别序列化。 |
| src/BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h/.cpp | Gear/RackAndPinion 类型、源行、共同相位、引用验证和持久状态。 |
| src/BulletDynamics/ConstraintSolver/btPhysXJointGeometry.h、btPhysXSphericalConstraint.cpp、btPhysXPrismaticConstraint.cpp、btPhysXRevoluteConstraint.h/.cpp | 公共 swing/twist、椭圆锥和四元数 Jacobian，耦合读取实时 Revolute 角。 |
| src/BulletDynamics/ConstraintSolver/btPhysXOrdinaryRigidJoint.h/.cpp、btPhysXTgsJointRows.h、src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp | 共享 Bullet 后端新增 drive 力界与加速度弹簧消费，TGS 新增 SLERP 排序/对角化选项。 |
| src/BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.cpp、btPhysXJointPayload.h | 三类内置工厂、引用依赖、类别 payload 的共同二进制基础。 |
| src/BulletDynamics/ConstraintSolver/btTypedConstraint.h、src/BulletDynamics/CMakeLists.txt | 追加类型、生产源与安装头注册。 |
| test/PhysXPrismaticConstraint/test_ordinary_joint_tgs.cpp、test_ordinary_joint_native.cpp、CMakeLists.txt | 八类同链及切换、D6 模式、真实耦合相位和归档、29 组原 SDK 对照。 |
| docs/physx-integration/HANDOFF.md、ordinary-eight-tgs.md、ordinary-joints-tgs.md、description-format.md、inventory/ordinary-rigid-tgs-status.json | 接手、使用、格式和状态证据。 |

## 验收日志

| 验证 | 新目录内的文件 |
|---|---|
| 双精度功能 98/98 | double-regression.log、double-regression.xml |
| 单精度功能 95/95 | float.log、float.xml、standalone-linkage.txt |
| ASan 与 UBSan 17/17 | sanitize.log、sanitize.xml |
| 刚体同输入 85/89 | operator.log、operator.xml、operator-exit.txt |
| 严格独立轨迹 87/89 | strict-rollout.log、strict-rollout.xml、strict-rollout-exit.txt |
| 各案例与改动核验 | summary.json、source-manifest.json |
| 安装头 C++11 编译 | install.log |

Gear 与 D6 的相位采样需要相邻步之间能够消除跨周歧义。普通刚体八类已能走两种执行路径。严格数值对照剩余四个 Gear 姿态差和两项 Distance 轨迹差。历史实验、原协议与结果目录仍保留。
