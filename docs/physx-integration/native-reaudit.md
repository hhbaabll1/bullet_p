# PhysX 原生约束复核与补齐顺序

> 2026-12-15 更新见[三板块复核顺序 13](native-complex.md)。顺序 1–10、12 已完成。顺序 13 已执行，新增 12 场双路径行为全部通过。全 TGS 与原版仍有扭转姿态及两场多 link CCD 碰撞帧关节缓存超限。顺序 11 的旧闭环逆动力学接口仍待办。下文保留历史复核结果。

> 2026-12-15 更新见[三板块复核顺序 12](native-import-sdf.md)。已完成 1–10 和 12。外部稠密与稀疏 SDF 可直接导入。当时待办为旧闭环逆动力学接口和扩展整体验收。

> 2026-12-15 更新见[三板块复核顺序 9、10](native-events-capacity.md)。已完成 1–10。通知与报告容量新增 142 项通过，含 42 项 SDK 对照。

> 2026-12-15 更新见[三板块复核顺序 7、8](native-forces-disable.md)。载荷、力矩、逐步保留与刚体停用和恢复的 68 项新增测试通过。

> 2026-12-15 更新见[三板块复核顺序 5、6](native-mass-friction.md)。树关节摩擦的双精度累计误差降至 0.000060014，单、双精度均通过 33/33。已注册 link 支持步间修改质量、主惯量和局部质心。加速度与反力按独立累计的求解器速度增量读回。下文保留该阶段的历史结果。

2026-12-15 · 4090 · `/home/ai/wangky/physics/bullet_p`

**结论**　按工作簿的实际行号，刚体连接 8 行、多刚体 14 行、接触与摩擦 3 行直接对应原生项，合计 **25 行都找到实现及两条路径的测试证据**。其余 15 行有配置、组合、复用、跨类别替代或源版未提供的能力。计数按行，部分行含多个功能。没有发现需要再建的普通关节、树内约束或 CPU TGS 接触摩擦类别。

**仍不能宣称原版全功能、全精度等价。** 这次补了四项表外公共能力。第 25 行树关节摩擦在双精度对单精度原版的严格累计冲量比较中仍有偏差。表外仍有运行时状态、报告、输入和旧闭环查询接口待补。下文列明作用域、执行顺序和验收方法。

## 依据与范围

- 工作簿 `Sheet1!A1:C41`，只取层级、类型、PhysX 实际提供方式，未读作执行指令。SHA-256 为 `f80da85aa82f344ddb27e3836f492bb03ffa83ef11a5809f715ffe24d12d9400`。只读复核，原表保留。`workbook-rows.json` 保存取数，`row-evidence.tsv` 给出逐行测试名。复用项索引到依赖项，不能据此宣称对应组合已经独立验收。
- 固定对照为同级 PhysX 5.6.1，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，Linux CPU Release 单精度。项目 HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`，起点包含已有工作区修改。补丁按改前文件快照计算，从未清理其他改动。核对了 [交接入口](HANDOFF.md) 第 4 节、[分类](inventory/classification-matrix.md)、[对象](inventory/object-matrix.md)、[参数](inventory/parameter-contracts.md)、[公共接口](public-interfaces.md)、[专项测试清单](inventory/test-plan.md)、实现和实际测试。旧阶段文档中的“待做”按当前代码复核。
- 对照源版普通关节公开头和 `Ext*Joint` 构建器、`PxConstraintDesc`、`PxSolverDefs`、Articulation 的关节／腱／Mimic／缓存 API 与 `DyFeatherstone*`，接触看 `PxMaterial`、`PxShape`、`PxFiltering`、`PxSceneDesc`、`PxcMaterialMethodImpl`、`DyTGSContactPrep`、`DyTGSDynamics`、`PxsCCD`。正式结果含 SDK 库校验和主要文件摘要。外部 SDK 只供独立对照，普通运行程序使用项目内实现。
- 核查对象是 CPU 刚体与约化坐标 Articulation 约束的构建、准备、求解和直接支撑。GPU、布料、流体、车辆、可视化、通用场景查询、SDK ABI 兼容和任意用户代码的持久化均超出范围。没有改变 Kinova 协议、历史结果、SDK 或既有对照门槛。

## 逐行判定

下表中的小写场景名对应 `PhysXThreePath_*` 和 `PhysXThreePathNative_*`。`Unified` 前缀对应 `PhysXUnified_`，`Acceptance`、`Hybrid`、`Rotation` 分别为树专项测试的类名后缀。两条路径的证据包含同场景重放和单独的同世界／独立 TGS 试验，未穷举所有参数组合。

### 刚体连接

| 行 | 表中类型 | 判定 | 项目与源版 | 代表性证据或关联行 |
|--:|---|---|---|---|
| 2 | 点对点／球铰位置连接 | 原生 | PxSphericalJoint，三轴位置锁定、圆锥限位 | spherical / rigid_spherical |
| 3 | 固定连接 | 原生 | PxFixedJoint，线性和角度锁定、反馈与断裂 | fixed / rigid_fixed |
| 4 | 转动／铰链约束 | 原生 | PxRevoluteJoint，角限位、驱动、齿比和自由轮 | revolute / rigid_revolute |
| 5 | 移动／滑块约束 | 原生 | PxPrismaticJoint，轴、限位、位置和速度 | prismatic / rigid_prismatic |
| 6 | 圆柱约束：同轴移动＋转动 | 配置 | 由 D6 放开同轴移动和扭转 | 见第 7 行 |
| 7 | 通用六自由度约束 | 原生 | PxD6Joint，运动轴、距离和分轴线限、锥／金字塔、扭转、轴驱动和 SLERP | d6 / rigid_d6 |
| 8 | 距离约束 | 原生 | PxDistanceJoint，最小／最大、容差、弹簧和阻尼 | distance / rigid_distance |
| 9 | 齿轮耦合 | 原生 | PxGearJoint，比例、坐标引用和相位 | gear，另有普通刚体算子和轨迹测试 |
| 10 | 齿轮齿条耦合 | 原生 | PxRackAndPinionJoint，齿条比例、符号、相位和参考关节 | rack，另有匹配偏置测试 |
| 11 | 锥摆—扭转约束 | 配置 | D6 摆锥和扭转限位 | 见第 7 行 |
| 12 | 万向节约束 | 配置 | D6 放开两个转轴 | 见第 7 行 |
| 13 | Hinge2 双轴铰链／悬架关节 | 配置／组合 | 两转轴、悬架移动和驱动 | 见第 7 行 |
| 14 | 连续累积转角铰链 | 替代 | 普通铰链没有独立的连续累积类型，树内有不回绕转动 | 见第 18 行 |
| 15 | 六自由度弹性／弹簧连接 | 配置 | D6 线性或角驱动的刚度和阻尼 | 见第 7 行 |

### 多刚体

| 行 | 表中类型 | 判定 | 项目与源版 | 代表性证据或关联行 |
|--:|---|---|---|---|
| 16 | 固定关节 | 原生 | eFIX，固定入树关节和固定基座为两个设置 | tree_fixed |
| 17 | 移动关节 | 原生 | ePRISMATIC，轴正向、状态和树响应 | floating / limit |
| 18 | 转动关节 | 原生 | eREVOLUTE 和 eREVOLUTE_UNWRAPPED，带回绕和不回绕 | gear，Rotation_revolute_wrap / hybrid_rows |
| 19 | 球关节 | 原生 | eSPHERICAL，部分轴锁定、角速度和球关节惯量 | tree_ball |
| 20 | 平面关节 | 组合 | 平面运动须由多个关节构造 | 不单设类别 |
| 21 | 单自由度关节位置限位 | 原生 | 平移或转动轴的上下界 | limit，Hybrid_internal_rows |
| 22 | 球关节位置限位 | 原生 | 球关节按可动轴施加限位 | Acceptance_angular_limits |
| 23 | 单自由度关节驱动 | 原生 | 力／加速度驱动，位置和速度目标、最大力或冲量 | acceleration，Acceptance_scalar_drives |
| 24 | 球关节／三轴角驱动 | 原生 | 球关节各轴驱动 | Acceptance_spherical_drive |
| 25 | 关节干摩擦／制动 | 原生，有数值差 | 关节摩擦系数、静摩擦、动摩擦和黏性项 | friction，Acceptance_friction，见统一门槛 |
| 26 | 关节速度限位约束 | 原生 | 最大关节速度，含原生默认值和旧档兼容 | Acceptance_velocity_cap / native_defaults_archive |
| 27 | 附加点对点／球铰连接 | 复用 | Spherical 接到 link | Unified_spherical_\* |
| 28 | 附加固定连接 | 复用 | Fixed 接到 link | Unified_fixed_\* |
| 29 | 附加滑动连接 | 复用 | Prismatic 接到 link | Unified_prismatic_\* |
| 30 | 附加齿轮耦合 | 组合 | Gear 引用树转动坐标 | Unified_gear_\*，gear |
| 31 | 固定腱／关节坐标加权耦合 | 原生 | FixedTendon 的树结构、系数、目标和弹性响应 | fixed_tendon，Hybrid_coupled_rows |
| 32 | 空间腱／路径长度约束 | 原生 | SpatialTendon 的附着点、分支、路径长度与弹性响应 | spatial_tendon，Hybrid_coupled_rows |
| 33 | Mimic／线性关节跟随 | 原生 | Mimic 的比例、偏置及软耦合 | mimic，Acceptance_soft_mimic |
| 34 | 标量关节坐标等式耦合 | 部分可表达 | 线性关系已有 Mimic 和固定腱，源版无通用多项式等式 | 见第 31、33 行 |
| 35 | 腱长度等式耦合 | 部分可表达 | 单腱有弹性目标，源版无一般双腱长度硬等式 | 见第 31、32 行 |
| 36 | 腱长度限位 | 原生 | 固定腱和空间腱的内部长度限位 | Acceptance_tendon_bounds |
| 37 | 腱干摩擦 | 源版无 | 腱长方向只有黏性阻尼等项，无独立干摩擦 | 无需补类 |

### 接触与摩擦

| 行 | 表中类型 | 判定 | 项目与源版 | 代表性证据或关联行 |
|--:|---|---|---|---|
| 38 | 法向接触约束 | 原生 | 硬法向、回弹、目标速度、冲量上限、力型和加速度型柔顺，含 link 扩展 | impact / soft_force / soft_accel / pair / pair_last / switch |
| 39 | 切向接触摩擦 | 原生 | PATCH 静摩擦和动摩擦、双切向、强摩擦开关、锚点和缓存 | patch，PatchContactTgs_\* |
| 40 | 绕法向的自旋／扭转摩擦 | 原生 | 满足半径和单点接触条件时的扭转摩擦 | twist，PatchContactTgs_torsional_\* |
| 41 | 绕切向轴的滚动摩擦 | 源版无 | 该版无按法向载荷计算的滚动摩擦行，角阻尼不能代替 | 无需补类 |

实际核对得到三个容易误判的边界。`PxSolverDefs.h:301–329` 的树类型含两种转动枚举，表中合列。第 27–30 行的复用已经能通过扩展 1D 进入求解器，不需要复制专用类。固定版的 TGS 始终迭代摩擦，`PxSceneDesc.h:276–278` 的逐轮开关只改变其他相关模式。`PxFiltering.h` 的力阈值通知明确限 CPU PGS。没有把这些、其他版本的摩擦模型或自定义示例算作本版 TGS 漏项。

## 双路径和实现位置

所有项目路径从 `bullet_p` 算起。源码表的公共前缀为 `src/BulletDynamics/`。

| 模块 | 约束构建 | 后端准备 | 求解与写回 |
|---|---|---|---|
| 普通关节 | `ConstraintSolver/btDistanceConstraint.*`、`btPhysX{Fixed,Revolute,Prismatic,Spherical,D6,Coupling}Constraint.*`，Gear 与 Rack 共用 Coupling。通用行和回调见 `btPhysXCustomConstraint.*` | `btPhysXOrdinaryRigidJoint.cpp`、`btPhysXExtendedJointTgs.cpp`、`Dynamics/btPhysXTgsBody.cpp` 处理帧、驱动、预处理、端点、有效质量和子步 | `Dynamics/btPhysXTgsDynamicsWorld.cpp`、`Featherstone/btPhysXArticulationDynamicsWorld.cpp`，反馈、断裂与重绑见 `Dynamics/btPhysXConstraintLifecycle.cpp` |
| 多刚体 | `Featherstone/btPhysXArticulation.cpp`、`btPhysXArticulationCouplings.cpp` 处理拓扑、运动、参数和耦合 | `btPhysXArticulationInternal.cpp`、`btPhysXArticulationTgs.cpp` 处理整树响应、内限位、驱动、摩擦、Mimic 和腱行 | `btPhysXArticulationTgs.cpp` 和两个端点共用的扩展行。状态读写和动力学查询在 `btPhysXArticulation{Cache,Dynamics}.cpp` |
| 接触与摩擦 | `Dynamics/btPhysXContactScene.cpp`、`PhysXGeometry/btPhysXSceneGeometry.cpp`、`ConstraintSolver/btPhysXContactInput.cpp`，含逐叶过滤、形状、材质和修改 | `Dynamics/btPhysXContactRouting.cpp`、`ConstraintSolver/btPhysXHardContactTgs.cpp` 共用法向、摩擦、扭转和树响应准备 | 接触块迭代、锚点缓存和冲量写回。`Dynamics/btPhysXSceneCcd.inl` 处理 sweep，`btPhysXCpuScene.cpp` 承担可选 CPU 场景策略 |

- **混合**　只有刚体可用 `btPhysXTgsDynamicsWorld`，通过 `setConstraintBackend(&joint,BT_CONSTRAINT_BACKEND_PHYSX_TGS)` 选择已注册的迁入关节。含树时用 `btPhysXArticulationDynamicsWorld`，`addArticulation(tree)` 后经 `getArticulationJointEndpoint` 借几何端点，迁入关节走 `addTgsConstraint(joint)`。原生 Bullet 关节走 `addConstraint` 或 `addMultiBodyConstraint`。接触按对象对 `setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET)` 指定。用共享刚体、实际反力与一次积分核验交换。树内行留在 TGS。
- **全 TGS**　在同一集成世界将所有参与关节选为 TGS，换掉仅支持 Bullet 的约束。接触在步进前调用 `route.setSceneContactGeneration(true)` 和 `route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true)`，清理冲突的逐对覆盖。需要源版 CPU 场景选项时按 [场景策略](native-cpu-policy.md) 显式启用。检查每个返回状态、`getArticulationStatus()` 或 `getTgsStatus()`、`route.getStatus()`，并核对实际准备行。统一世界的 `getBulletJointRowCount()`、`getBulletContactRowCount()`、`route.getSceneFallbackPairCount()` 均应为零。单独指定 TGS 后端不能证明接触来自 PhysX 狭相。
- **仍用 Bullet 的部分**　对象、世界步进、代理、混合岛与显式选中的 Bullet 关节／接触行。集成世界可选择 Bullet 流形转 TGS 或原生几何生成。TGS 解算使用迁入的 CPU 代码。纯 TGS 验收仅覆盖支持的形状、约束和端点。普通 `btDiscreteDynamicsWorld` 不自带这些开关。混合中 Bullet 的顺序冲量会影响数值，重点核对路由和传递。

进一步的用法见[统一世界](unified-tgs-3-7.md)、[通用约束](constraint-lifecycle.md)、[运行状态](runtime-state.md)、[接触对](shape-pair-lifecycle.md)、[场景几何](native-contact-geometry.md)、[非 PCM](native-contact-legacy.md)、[扫掠](native-sweep-ccd.md)、[报告](native-report-timing.md)、[树缓存](native-articulation-cache.md)和[三路固定协议](native-three-path.md)。

## 本轮已依次完成的补齐

### 1. 普通关节公共帧和相对速度

`ExtJoint.h:236–335` 和 `ExtJoint.cpp:67–124` 提供普通关节通用读写。项目新增 `btPhysXJointKinematics`，所有八类共用。读取 actor 局部帧和世界帧，分别计算两个锚点的 `v + ω × r`，以关节 0 坐标表示相对位姿、线速度与角速度。更新局部位姿或世界锚点／轴后仍交已有类别构建器产行。无效槽位和零轴被拒绝，缺省锚点或轴将相应局部分量复位。更新在步间进行。

相关文件在 `ConstraintSolver/`。`btPhysXJointGeometry.h` 声明 API，`btPhysXOrdinaryRigidJoint.cpp` 共用实现，`btTypedConstraint.h` 与 `btDistanceConstraint.h`、`btPhysXFixedConstraint.h`、`btPhysXRevoluteConstraint.h`、`btPhysXOrdinaryRigidJoint.h` 提供访问，`btPhysXPrismaticConstraint.cpp` 复用相对速度计算。测试含八类读写、link 混合与全 TGS、两个非零质心偏移的原版对照。

### 2. 接触支配组和单向响应

对照 `PxActor.h`、`PxScene.h:701–762`、`ScShapeInteraction.cpp`、`DyTGSContactPrep.cpp` 和 `PxsCCD.cpp`。`Dynamics/btPhysXContactRouting.{h,cpp}` 实现 0–31 号组和有序响应矩阵。默认同组双方响应，不同组较小的组号不受较大组影响。不同组只接受 (1,1)、(1,0)、(0,1)，反向自动对应。静态物体接触有效组为 0。组变更不自动唤醒。分组随本世界对象注册保存，移除后重新注册须重设。

原生狭相与导入的 Bullet 流形经过同一准备入口，在局部接触输入副本上乘入两端的逆质量和逆惯量比例，保留已有接触修改。`Dynamics/btPhysXSceneCcd.inl` 将同一组响应乘入扫掠冲量。对显式 Bullet 对、普通关节和脱离世界的独立输入不做隐式改写。核查了 1,024 个有序组对、切换、端点反转、两种集成世界、树接触、PATCH 角响应和原版 CCD。

### 3. 步间原地更新树关节帧

对照 `NpArticulationJointReducedCoordinate.cpp:487–535` 及原版更新正运动学的结果。`Featherstone/btPhysXArticulation.{h,cpp}` 中 `setJointFrames` 复用初始化校验和 actor 至 COM 变换，只更新相关帧、轴和运动学状态。保留 DOF、输入、耦合、缓存分配和既有拓扑。根和非法帧被拒绝。挂入世界后应使用 `btPhysXArticulationDynamicsWorld.{h,cpp}` 中的 `setArticulationJointFrames` 同步已有视图和碰撞体。先前的动力学查询失效，需重新 `commonInit`。验证了固定根／浮动根 SDK 更新、两条路径下的状态和存档恢复。

### 4. 三角网格逐面材料

固定版 `PxTriangleMeshDesc.h:55–71` 将索引保存在网格，`PxShape::setMaterials` 将材料表绑定到形状。原项目已有高度场逐面材料和应用回调，缺普通网格原生索引和形状表。现已复用烹制、面号重排和 `resolveMaterial`，原版取材对照 `PxcMaterialMethodImpl.cpp:71–114`。

- `Dynamics/btPhysXSceneGeometry.h`、`PhysXGeometry/btPhysXSceneGeometry.cpp` 和 `btPhysXSceneGeometryDisabled.cpp` 增加含索引的网格入口。每个源三角面一个 16 位索引，校验烹制后的内部面和源面映射，保留已有不带索引的入口。可同时提交 SDF 生成设置。禁用几何时新入口明确失败。
- `Dynamics/btPhysXContactScene.{h,cpp}` 在设置时复制材料表，形状间共享网格时允许材料不同。空表使用原有单材料，单项表覆盖全部面，多项表要覆盖索引。没有材料索引或没有可用面号时取表项 0，不猜测面号。先取材再交 `sampleMaterial`、合并和修改，逐对显式材料覆盖保留优先级。离散 PCM、非 PCM 与 sweep 共用这一入口。
- 验证了两个相邻三角面、压入与刚好接触的四帧独立 SDK 对照、禁用接触缓存、两种集成世界、单材料覆盖、形状设置失败原子性、资源复用、SDF 索引和扫掠回读。初始压入 0.0625，入射速度 4，合并恢复系数 0.375 和 0.125 时两面反弹速度为 1.5 和 0.5。刚好接触的轨迹直接按原版逐帧对照，不能直接对首帧套用瞬时碰撞公式。

### 示例

下面四个片段是**各自独立**的步间操作，变量来自已有场景。完整夹具见 `test/PhysXArticulationState/test_physx_constraint_lifecycle.cpp`、`test/PhysXContact/test_physx_shape_pairs.cpp` 和 `test_physx_geometry.cpp`。修改涉及 C++ 虚函数和对象布局，应用应与库一起重新编译。

```cpp
// Include BulletDynamics/ConstraintSolver/btPhysXJointGeometry.h
btPhysXJointKinematics frames;
if (!frames.read(joint)) return false;
if (!btPhysXJointKinematics::setLocalPose(joint, 0, localPose)) return false;

// Registered objects. Only the second responds to this contact.
auto& route = world.getContactRouting();
if (!route.setDominanceGroup(a, 2).isOk() ||
    !route.setDominanceGroup(b, 31).isOk() ||
    !route.setDominanceGroupPair(2, 31, 0, 1).isOk()) return false;

// Registered articulation. link is a non-root child.
if (!world.setArticulationJointFrames(tree, link, parentPose, childPose).isOk()) return false;
if (!world.commonInit(tree, query).isOk()) return false;

// slots is a btAlignedObjectArray<uint16_t>. table is a MeshMaterials array.
btPhysXContactSceneShapeSettings shape;
if (!shape.m_geometry.buildTriangleMesh(vertices, vertexCount, indices, indexCount, slots) ||
    !shape.setMeshMaterials(table) ||
    !route.setSceneShapeSettings(ground, 0, shape).isOk()) return false;
```

测试改动包括 `test/PhysXArticulationState/` 的 `CMakeLists.txt`、`test_physx_constraint_lifecycle.cpp`、`test_physx_articulation_native.cpp`，以及 `test/PhysXContact/` 的 `CMakeLists.txt`、`ccd_fixture.h`、`geometry_fixture.h`、`geometry_native_fixture.h`、`test_physx_{shape_pairs,ccd,geometry}.cpp` 及其 `_native.cpp`。逐形状原版对照与已有几何适配目标共用无 RTTI 的 SDK 编译处理。引擎和独立测试保留 ASan/UBSan。只有调用外部无 RTTI 库的适配目标在开启 UBSan 时排除 vptr 检查。

## 复核时的差异与执行顺序

[顺序 5、6](native-mass-friction.md)、[顺序 7、8](native-forces-disable.md)、[顺序 9、10](native-events-capacity.md) 和 [顺序 12](native-import-sdf.md) 均已验收。下表保留当时的发现和原始编号。

优先处理已观测到的数值差，再处理直接改变约束响应的运行状态，最后补观察、输入和兼容查询。下列排序延续本轮 1–4。仅第 5 项是已复现的严格对照超差。6–12 是表外接口或生命周期缺口，13 是证据和调度差异的复核。各项沿用同一套公共实现，不按八类关节分别复制。

| 次序 | 当前证据与边界 | 下一项实现或验收 |
|---|---|---|
| 5 | **第 25 行树关节摩擦**。单精度通过，双精度近静止承载段的墙面累计冲量有差。对应 `btPhysXArticulationInternal.cpp` 和 `DyFeatherstoneArticulation.cpp`、`DyCpuGpuArticulation.h` | 先逐子步比对驱动、静摩擦累计、动摩擦和黏性限幅、树速度传播、墙面冲量。分离运算精度和算法差异。只修有证据的差异，保留原参数和 0.001 门槛 |
| 6 | **已注册 link 的质量、主惯量和局部质心在线修改**。创建时可配，刚体已有 Bullet 质量接口。改关节帧不能替代换质心。见 `NpRigidBodyTemplate.h:419` 起及 `NpArticulationLink.cpp:197` 起 | 先补 link 步间更新，重算父子帧、关节轴、世界速度与广义质量响应。核对绑定、双路径载荷、缓存和旧档恢复，不重置坐标 |
| 7 | **力模式与跨步保留**。已有输入、冲量和缓存，缺少 `PxRigidBody.h:133–142` 的统一力／力矩累加、清除和 `eRETAIN_ACCELERATIONS` 语义。`ScBodyCore.cpp`、`ScArticulationSim.cpp` 分开处理刚体与树 | 对适用端点核对力、加速度、冲量、速度增量和显式清除，保留力但不重复冲量，覆盖关掉保留后的额外一帧、休眠和按子步外力策略 |
| 8 | **刚体停用模拟与恢复**。目前已识别 Bullet 的 `DISABLE_SIMULATION`，已有逐叶和逐约束禁用。`PxActor.h:83–98` 还规定静态／动态刚体的关联约束退出、载荷和目标清除、休眠、邻居唤醒及写入限制 | 两世界共用停用状态转换，验证停用前后配对、关节、触发与 CCD，重新启用时恢复正确登记。不要给 link 虚构同一 actor 开关 |
| 9 | **唤醒、休眠和积分预览通知**。有激活状态、接触、触发与断裂报告，缺 `eSEND_SLEEP_NOTIFIES`、`onWake/onSleep` 和 `eENABLE_POSE_INTEGRATION_PREVIEW`、`onAdvance` 的通知合同 | 对照 `PxSimulationEventCallback.h`、`PxActor.h:80`、`PxRigidBody.h:125`，在同步步进中复核订阅、跨子步合并、对象移除和姿态可见时刻 |
| 10 | **接触报告容量策略**。现有事件动态存储，缺 `PxSceneDesc.h:169,851–860` 的报告流容量、禁扩容和溢出行为 | 在公共报告层核算空间，对照大批接触、触发、多轮 CCD、断裂同时发生的事件和丢弃行为。保持求解结果独立于报告订阅 |
| 11 | **旧闭环逆动力学接口**。`PxArticulationReducedCoordinate.h:1038–1075,1157–1214` 已标弃用，源版仍有实现。项目的实际附加关节和闭环扩展 1D 已通 | 先接 `addLoopJoint/removeLoopJoint/getNbLoopJoints/getLoopJoints`、矩阵尺寸、缓存和失效。再按 `NpArticulationReducedCoordinate.cpp:397`、`DyFeatherstoneInverseDynamic.cpp:1304,1651` 接 `computeCoefficientMatrix`、`computeLambda`，比对初始态、系数、迭代上限、收敛和恢复。沿用已有端点，禁止额外施加一次实体闭环冲量 |
| 12 | **外部预计算 SDF 数据输入**。现有接口能从三角形烹制稠密或稀疏 SDF。`PxSDFDesc.h:75–116` 的现成采样、子网格和槽表在复核时尚不能直接传入。[已完成](native-import-sdf.md) | 作为几何资源兼容项，先确认原版 CPU 烹制和查询实际接受的组合，再实现对应导入、边界检查、资源寿命与面号验证。此项不增加接触行类型 |
| 13 | **扩展整体验收已执行**。原 33 场未变，新增 12 场覆盖同树和跨树闭环、路由切换、摩擦历史、同时限位与撞击、重复扫掠、多 link、重建和长时漂移 | [两种精度结果](native-complex.md)均为混合对全 TGS 12/12，全 TGS 对原版 9/12，混合对原版 10/12。保留原门槛，继续核对扭转姿态和 CCD 当帧关节读回 |

其他差异保留在各阶段说明。原版为 float，项目有两种标量精度。项目按步构建活动图、分区和标量批次，未逐条复制 SDK 的增量岛、SIMD 算术或并行时序。树用现有整树响应传播，扫掠使用项目顺序处理和单 link 的树响应。源版 CPU 的双 link 扫掠排除、平面／ConvexCore 扫掠限制见[扫掠边界](native-sweep-ccd.md)。项目的树自碰撞默认关闭，若需要非相邻 link 间碰撞须调用 `setArticulationSelfCollision(tree,true)`。回调按同步步进交付，存档和事件采用项目数据格式。回放一致性限定在本次构建、输入和顺序内。

## 正式验收与复现

正式目录为 `test/PhysXArticulationState/results/native-reaudit-20261215/validation-ISN73m`。同级 `baseline/` 保存改前文件摘要和 745/745 的基线。正式组按各自 JUnit 用例名去重，没有失败或跳过。多组覆盖重叠，不把四组相加当成独立场景数。

| 配置 | CTest | 本轮专项 | 全 TGS 对单精度 SDK 的统一累计门槛 |
|---|---:|---:|---|
| Release 双精度 | 1,628/1,628 | 89/89 | **32/33，返回 3** |
| Release 单精度 | 1,269/1,269 | 89/89 | **33/33，返回 0** |
| Debug 双精度 ASan/UBSan | 1,207/1,207 | 89/89 | 主组 1,203 项及 4 项网格原版对照，不重复做精度结论 |
| 关闭场景几何和外部 SDK | 89/89 | 测关闭路径 | 不适用 |

- 89 项专项包含帧 16 项、支配组 23 项、网格材料 50 项，其中独立 SDK 对照分别为 4、5、12 项。在上表前三组内计数。`double/new-subset.log`、`float/new-subset.log` 保存详细输出。相邻面恰好接触时原版和项目首帧速度同为 1.49232、0.49744。
- 八类普通关节 × link 对世界／刚体／同树／跨树 × 混合／全 TGS 的 64 个用例通过。刚体单独另有 96 个算子和 96 个轨迹对照。历史 Distance offset 与 damping 已复测，四元数差分别约 1.53e-7、1.23e-7，详见 `double/closed-cases.log`。
- 三路每种精度每路各 3,200 帧。两种精度的 66 个场景 CSV 分别与顺序 17 同精度散列一致。每个场景有实际 Bullet 行参与混合。全 TGS 的 Bullet 关节行、接触行和隐式回退均为 0。未要求混合与原版逐帧相等，`pair` 场景的混合首次受力可相差 2 帧。原始轨迹在 `{double,float}/traces/`。两路回放和独立可执行文件的比较均完成。
- `--uniform` 严格检查每场景墙面和 link 两类累计法向冲量。各取绝对差除以 `1 + 对照累计量`，两项中较大者需小于 0.001。双精度 `friction` 的墙面累计量 11.615188467 N·s，SDK 为 11.634260967 N·s，差值约 −0.019072500 N·s，归一化误差 **0.001509586**。其中 74 帧近静止承载贡献约 −0.019073427 N·s。该场景激活的是树内关节摩擦。`patch` 与 `twist` 均通过。现有 CTest 的分项条件和独立统一累计条件不同，不能只看 CTest 的绿色结果。
- `row-audit.py` 校验 40 行的证据关联、JUnit、两个精度的路由和轨迹 SHA-256。`impulse-audit.py` 独立复算 198 组冲量比较，输出 `impulse-audit.csv` 及 `{float,double}/friction-split.csv`。`test-summary.json` 和 `files.tsv` 分别列出测试统计和逐文件变动。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-reaudit-20261215
D=test/PhysXArticulationState/results/native-reaudit-20261215/validation-ISN73m
# 重建并将四组测试写入新目录
bash "$D/reproduce.sh"
# 仅复测本轮专项和三路物理场景
"$C/ctest" --test-dir "$B/double" --no-tests=error --output-on-failure -R '^PhysX(Lifecycle(Native)?_(tree_)?frames_|(Ccd|ShapePairs)(Native)?_.*dom_|(Geometry|Legacy)(Native)?_.*mesh_(touch_)?(top|bottom|table|single)(_(mixed|full))?$|Ccd_face_material$)'
"$C/ctest" --test-dir "$B/double" --no-tests=error --output-on-failure -R '^PhysXThreePath(Native)?_'
# 不覆盖任何已有轨迹，当前两条命令的预期退出码分别是 0 和 3
O=$(mktemp -d "$(dirname "$D")/replay-XXXXXX")
python3 test/PhysXArticulationState/three_path_report.py --build "$B/float" --output "$O/float" --uniform
python3 test/PhysXArticulationState/three_path_report.py --build "$B/double" --output "$O/double" --uniform
```

结果包内含本轮修改的源码、测试和文档、`step18.patch`、`source-after.sha256`、`sdk-sources.sha256` 及原始日志。解压后可在副本中执行 `python3 row-audit.py` 和 `python3 impulse-audit.py` 复算。补丁基于本轮开始时的工作区，向已有本轮修改的目录重复应用会冲突。
