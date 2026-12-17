# 普通关节与 Articulation 同世界 CPU TGS 验收

> 2026-12-15 同场景三路复核见[顺序 17](native-three-path.md)。33 个场景共用输入，混合与全 TGS 的求解路由均已核验。按统一累计冲量阈值，单精度全 TGS 对原版通过 33/33，双精度通过 32/33，剩余树关节摩擦近静止段的差异。

2026-12-14，4090 上的 `/home/ai/wangky/physics/bullet_p`。基线为 `1840a19d`，PhysX 5.6.1 源码固定在 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。本次对应缺项迁移顺序 3–7。原有普通关节、多刚体和接触分阶段报告保留。

## 结论与验收口径

在 `btPhysXArticulationDynamicsWorld` 中可同时使用普通刚体 TGS 关节、直连 link 的扩展 1D 关节、树内 TGS，以及刚体和 link 的 TGS 接触。混合场景还可以在同一轮执行 Bullet 顺序冲量。新增双精度专项 **98/98**，其中本项目 86 例、独立 PhysX CPU SDK 12 例。SDK 的 12 例各运行 20 帧，按 `2e-5` 阈值核对位置、朝向基向量、速度、关节坐标及反馈冲量，所有观测项中最大的绝对误差为 `8.298e-7`。逐例数据在 `double/unified-detailed.log`。

| 顺序 | 层次 | 本次落实的范围 |
| --- | --- | --- |
| 3 | 公共端点、帧和子步 | 世界、静态、运动学、动态刚体和迁入树的 link。共享时间步、初始 COM、actor 偏移、冻结惯量、六轴二值掩码、逐体速度上限和迭代下限。零质量和零主惯量可分别配置。旧步与跨版本读取在访问子步数组前拒绝。 |
| 4 | 后端准备及求解 | `btPhysXExtendedJointTgs` 接收已有带符号的 1D 行，按源版提示排序，准备两端增量、CFM、响应阈值、硬行、回弹、力式和加速度式弹簧、限幅和驱动。每轮合并树冲量并写回共享速度，步末输出反馈及断裂状态。 |
| 5 | 同世界调度 | 关节与接触共用刚体工作状态和整树响应。Bullet 行执行后回收速度，再求普通和扩展关节、接触、树内部行。只有位置轮推进位姿。共享刚体跳过 Bullet 的再次积分。 |
| 6 | 约束构建 | 原有 Distance、Fixed、Revolute、Prismatic、Spherical、D6、Gear、RackAndPinion 复用相同的类别构建器。测试覆盖 link 对世界、对刚体、同树、跨树，每组均测混合与全 TGS。 |
| 7 | 坐标引用与恢复 | Gear 与 RackAndPinion 可以把树内 Revolute 或 Revolute Unwrapped 的 TWIST、Prismatic 的 X 和已有普通关节引用放进同一套相位计算。按稳定 ID 和子 link 定位，父端优先取负号，子端取正号。保存累计角度、上次坐标、齿条缓存、比例及断裂状态。 |

## 最短使用方式

构造世界时沿用 Bullet 的 dispatcher、broadphase 和 collision configuration。求解器用 `btPhysXArticulationConstraintSolver`。以下片段假定树已经初始化，`a`、`b` 为已构造、待加入该世界的动态刚体。示例的 `require` 由应用实现，遇到失败时输出 `btConstraintStatus::m_message` 并终止本次操作。

```cpp
btPhysXArticulationConstraintSolver solver;
btPhysXArticulationDynamicsWorld world(&dispatcher, &broadphase, solver, &config);
world.addRigidBody(&a);
world.addRigidBody(&b);
require(world.addArticulation(tree));
require(world.setContactTgsIterations(6, 3));
btRigidBody* link = world.getArticulationJointEndpoint(tree, 1);
if (!link) throw std::runtime_error("invalid tree link");
const btTransform identity = btTransform::getIdentity();
btPhysXFixedConstraint ordinary(a, b, identity, identity);
btPhysXFixedConstraint external(*link, a, identity, identity);
require(world.addTgsConstraint(ordinary));
require(world.addTgsConstraint(external));
auto& routing = world.getContactRouting();
require(routing.setSceneContactGeneration(true));
require(routing.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true));
world.stepSimulation(btScalar(1)/60, 0);
require(world.getArticulationStatus());
require(routing.getStatus());
const btPhysXTgsFeedback& feedback = external.getPhysXTgsFeedback();
```

- **全 TGS**。场景几何构建需启用 `BUILD_PHYSX_SCENE_GEOMETRY`。需要 link 碰撞时还应使用 `setLinkCollisionShape(tree, linkIndex, shape)`。检查 `getPreparedRigidJointRowCount()`、`getPreparedExtendedJointRowCount()`、`getPreparedNormalRowCount()` 和 `getPreparedFrictionRowCount()`。检查两个 Bullet 行计数和 `getSceneFallbackPairCount()` 均为零，并确认选中流形有 `getSceneContactFrame()`。如果只导入 Bullet 流形，可以使用原有接触 TGS 求解入口。
- **混合**。使用 `world.addConstraint(&bulletJoint)` 增加普通 Bullet 约束，或用 `getArticulationView(tree)` 和 `addMultiBodyConstraint` 增加原生 MultiBody 行。原生树视图用 Bullet 的根编号 −1。刚体对的迁入关节可在步间用 `setConstraintBackend(&ordinary, BT_CONSTRAINT_BACKEND_BULLET)` 切换，再选 `BT_CONSTRAINT_BACKEND_PHYSX_TGS` 切回。接触可用 `setPairBackend` 逐对指定。link 视图上的迁入关节用扩展 TGS，混合时同时运行原生 Bullet 行。该视图不直接交给 Bullet 刚体约束求解器。
- **帧与所有权**。树索引从 0 开始。几何视图由世界借出，只读 COM 和速度，不加进碰撞世界。质量、惯量和速度增量来自真实树。构造器默认以 COM 为局部帧。调用类别的 `setFrames` 并显式选择 `BT_CONSTRAINT_ACTOR_FRAME` 时，注册会提供 link 的逆 COM 局部变换。世界端可用单刚体构造器。不同端点应使用各自正确的局部锚点。先移除耦合，再移除其引用的关节。调用 `world.removeConstraint(&external)` 等解除登记后再销毁对象。移除树会使其借出的 link 视图失效。
- **运动属性**。用 `setPhysXTgsDynamicMassProperties(0, inertia)` 在加入世界前设置可独立转动的零质量刚体。普通 `setMassProps(0, ...)` 仍创建 Bullet 静态体。惯量分量为零表示对应主轴没有冲量响应。通过 `setLinearFactor` 和 `setAngularFactor` 给出 0／1 世界轴掩码。逐刚体 `btPhysXTgsRigidBodySettings` 用 `setPhysXTgsRigidBodySettings` 设置。速度上限 −1 表示继承，位置迭代 0 表示继承，显式次数是下限。同批次采用参与者要求的最大位置和速度次数。非二值因子不属于当前扩展关节的原生锁轴合同。
- **底层调用**。先对树调用 `begin`，按共同的 `btPhysXTgsStep` 和非零序号创建端点，构建 `btPhysXTgsJointRows` 并调用 `prepare`。每轮先 `startIteration`，再对各块调用 `solveIteration`，传入相应动态刚体的工作状态。每个位置轮对每个共享刚体仅 `advance` 一次，树调用 `endIteration`。最后 `finish` 取反馈并提交树。准备块不能跨步复用。

### 树内传动

```cpp
btPhysXGearConstraint gear(*hingeViewA, *hingeViewB, frameA, frameB);
require(world.bindCoupling(gear, btPhysXCouplingCoordinate(treeA.getId(), 1),
                                 btPhysXCouplingCoordinate(treeB.getId(), 2)));
require(gear.setGearRatio(-1.25));
require(world.addTgsConstraint(gear));
btAlignedObjectArray<unsigned char> phase;
require(gear.saveCouplingPhase(phase));
```

齿轮齿条使用 `btPhysXRackAndPinionConstraint` 和 `setRatio`，第二项传 X 向移动关节。普通引用写为 `btPhysXCouplingCoordinate(ordinaryJoint, stableId)`。恢复时先恢复树和刚体，用同一组 ID、子 link、端点方向和类别重建关节并 `bindCoupling`，再调用 `restoreCouplingPhase(phase)`。相位格式 `BTPXCP01` 与普通刚体原有 v2／v3 归档分开。绑定失败保持此前的引用，恢复会拒绝错误的版本、类别、ID、子 link、方向或截断数据。相位记录不包含整个世界或应用的对象定义。

## 测试结果与重跑

结果根目录为 `bullet_p/test/PhysXArticulationState/results/native-tgs-unified-20261214/validation-3SitqP/`。对每组 JUnit 按名称去重后核对了总数。每次验证的日志均在独立目录，旧实验没有覆盖。

| 构建 | 结果 | 组成 |
| --- | --- | --- |
| Release 双精度 | 550/550 | 新增专项 98，原普通关节 97、树 47、接触 63、既有 SDK 51、普通关节同输入 96、独立推进 96、匹配 Rack 2 |
| Release 单精度 | 407/407 | 新增与共享路径回归 118、普通关节 97、SDK 同输入 96、独立推进 96。未启用原生场景几何 |
| Debug 双精度 ASan＋UBSan | 155/155 | 普通关节、Distance、统一世界、树混合、扩展接触及接触混合。启用泄漏检查，未启用场景几何 |

三物体用例按质量为 1 的两个刚体和一个移动 link 独立逐轮计算。6 个位置子步、3 个速度轮。全 TGS 首步有 6 条普通行、6 条扩展行、1 条法向行，Bullet 关节行与接触行为零。混合首步加入 3 条 Bullet 关节行。原生 PCM 另检 PATCH 和零回退。接触在 link 上时，末轮 link 的 X 速度约为 `0.0107726`，已分离的端点可以重新靠近。用例同时核对三端位移、速度、总动量和流形反馈冲量。默认 CFM 残差单列解析递推，另有零 CFM 的闭式检查。调试构建曾发现取消后重开树引发旧块访问未分配位姿的问题，已在公共读取入口先验版本并检查数组范围。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-tgs-unified-20261214
"$C/cmake" --build "$B/double" -j6 --target Test_PhysXUnified Test_PhysXArticulationStateNative
"$C/ctest" --test-dir "$B/double" --no-tests=error -V -R '^PhysXUnified(Native)?_'
"$C/ctest" --test-dir "$B/float" --no-tests=error --output-on-failure -R '^PhysXUnified_'
ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 "$C/ctest" --test-dir "$B/sanitize" --no-tests=error --output-on-failure -R '^(PhysXUnified_|PhysXExtendedContactTgs_)'
```

完整配置、构建和过滤命令可在结果目录各组 `commands.txt` 查阅。整组复跑用结果目录中的 `reproduce.sh`。使用 4090 上固定版本的相邻 PhysX 工程及原有静态库哈希，不修改 SDK。单精度统一世界测试程序的动态依赖记录在 `float/unified-linkage.txt`。

## 源码地图和差异

以下相对 `bullet_p/src/BulletDynamics`。花括号表示同名头文件和实现文件。完整清单及摘要见结果目录 `changes.sha256`。

| 层次 | 文件 |
| --- | --- |
| 端点和刚体属性 | `Dynamics/btPhysXTgsBody.{h,cpp}`、`btPhysXTgsStep.h`、`btRigidBody.{h,cpp}` |
| 类别构建与坐标 | `ConstraintSolver/btTypedConstraint.h`、`btDistanceConstraint.h`、`btPhysXFixedConstraint.h`、`btPhysXRevoluteConstraint.h`、`btPhysXOrdinaryRigidJoint.h`、`btPhysXCouplingConstraint.{h,cpp}` |
| 1D 准备和求解 | `ConstraintSolver/btPhysXJointTgsCommon.h`、`btPhysXExtendedJointTgs.{h,cpp}`、`Dynamics/btPhysXTgsRigidJointBlock.h`、`btPhysXTgsDynamicsWorld.cpp` |
| 接触状态和调度 | `ConstraintSolver/btPhysXContactInput.h`、`btPhysXHardContactTgs.{h,cpp}`、`btSequentialImpulseConstraintSolver.cpp`、`Dynamics/btPhysXContactRouting.{h,cpp}`、`Featherstone/btPhysXArticulationTgs.h`、`btPhysXArticulationDynamicsWorld.{h,cpp}` |
| 构建与测试 | 本目录 `CMakeLists.txt`，`bullet_p/test/PhysXArticulationState/` 内的 `CMakeLists.txt`、`test_physx_unified.cpp`、`test_physx_articulation_native.cpp` |
| 文档 | `bullet_p/docs/physx-integration/` 内的 `HANDOFF.md`、`public-interfaces.md` 和本文 |

- 按固定源版 `DyTGSContactPrep.cpp` 的 `setupSolverConstraintStep`、`solveExt1DStep` 和 `writeBack1DStep` 处理扩展行。默认同树准备分端取响应，提交时两端冲量合并后作用于整树。可显式使用 `addTgsConstraint(joint, true)` 让准备也计入交叉项。这一选项属于项目扩展，源版对照用默认值。物理端反力依据原始世界 Jacobian，源版线／角反馈冲量按求解坐标及偏移计算。传动坐标以 `ExtGearJoint.cpp` 和 `ExtRackAndPinionJoint.cpp` 为准。
- Bullet 继续负责世界、宽相、岛、激活、外力和求解体批次，以及显式选择的 Bullet 行。统一世界使用共用的标量刚体 1D 内核，原有 `btPhysXTgsDynamicsWorld` 可单独开启源版 float 算术。整个统一世界没有复刻 PhysX 约束图分批、休眠稳定化、SIMD／GPU、完整事件和 sweep CCD。遇到不支持的场景几何仍要核查回退。
- 八类乘四种端点再乘两条路径的 64 个用例是项目内双路径功能测试。12 个独立 SDK 案例覆盖八类、四种 Fixed 端点及 Distance 弹簧，未对全部组合、任意驱动参数和长时闭环逐一做 SDK 轨迹对照。没有把所有用例等同于整套 `PxScene` 数值等价。未新增任意 connector 回调、原地换端点、场景断裂事件或整世界一键存档。本轮没有运行或改写 Kinova 协议与历史结果。
