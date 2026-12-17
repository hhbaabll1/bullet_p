# 第3步：公共描述与Bullet接入接口

> 2026-12-15 更新。参见[顺序 16 · Articulation 缓存与动力学查询](native-articulation-cache.md)。使用 `btPhysXArticulationCache` 管理步边界数据，`btPhysXArticulationDynamics::commonInit` 准备动力学查询。注册树用世界的 `applyArticulationCache` 和 `commonInit`。精度、字段、载荷寿命与矩阵尺寸见专项说明。

完成日期：2026-10-14。生产代码仅依赖 Bullet，不包含 PhysX actor、scene、SDK 类型或库。

本步完成可编译的公共描述、参数、坐标读取协议、帧快照、数学辅助函数、描述图保存/加载、RB/MB硬行适配，以及非刚体独立算子接口。具体八类关节、mimic/tendon、接触策略、PBD/FEM算子的完整移植仍按后续步骤实施；分类描述可保存不表示其运行后端已经实现。

## 文件与职责

| 文件 | 已实现职责 |
|---|---|
| `src/BulletDynamics/ConstraintSolver/btConstraintExtension.h/.cpp` | 独立类别ID；6对象域、轴/运动模式；公共/限位/驱动/摩擦/envelope参数；坐标provider、帧快照、角unwrap、frame与冲量换算；测量/响应分离的行；描述图验证、事务加载、二进制codec；运行工厂协议 |
| `src/BulletDynamics/ConstraintSolver/btRowDescriptorConstraint.h/.cpp` | `btTypedConstraint`刚体适配：真实 `getInfo1/getInfo2`，复制并验证帧行数据 |
| `src/BulletDynamics/Featherstone/btMultiBodyRowDescriptorConstraint.h/.cpp` | `btMultiBodyConstraint`适配：真实 `createConstraintRows`，显式广义Jacobian与现有Bullet响应 |
| `src/BulletSoftBody/btConstraintElementOperator.h` | node/triangle/tet/rigid/world点、重心坐标检查、附件参数；独立算子和可批量回写的context接口 |
| `test/ConstraintInterface/` | 8个接口测试组，纳入 `BUILD_UNIT_TESTS`/CTest |

头文件随Bullet正常安装。新增源码纳入BulletDynamics；其C++最低要求为C++11。原有 Bullet 具体约束ID不变；追加 `ROW_DESCRIPTOR_CONSTRAINT_TYPE=13` 和 `MULTIBODY_CONSTRAINT_ROW_DESCRIPTOR=11`，各自MAX哨兵后移。公共描述的 `0x1001..0x8002` 类别ID属于独立schema，禁止强转为原求解器类型枚举。

## 参数与坐标合同

共享轴顺序是 X/Y/Z/TWIST/SWING1/SWING2；PhysX articulation的轴序不同，未来provider/构造器显式映射。参数使用btScalar。长度L、质量M、时间T、角rad；线速度L/T，角速度rad/T；线冲量ML/T，角冲量ML²/T。公开结构使用中性、确定的默认值，不能直接当作每个PhysX类的全部原生默认；后续类别构造器按[参数清单](inventory/parameter-contracts.md)赋值。

`btConstraintObjectRef` 保存应用分配的64位稳定ID、domain、link索引。ID=0仅表示world；MultiBody同一树的各link共用对象ID，base link=-1；禁止保存裸指针作为ID。坐标provider读出 actor/COM 世界变换、线角速度和广义q/v。Bullet刚体的world transform通常是COM变换，actor偏置由provider显式提供。

`btConstraintLocalFrame`明确COM、actor或world空间。所有刚体行的linear/angular Jacobian均为世界基、关于COM测量的速度。广义Jacobian顺序沿Bullet：base角速度3项、base线速度3项、joint DOFs。描述保留测量和施力响应两套Jacobian及各端局部质量/惯量缩放，供fixed tendon等模型使用；当前硬行适配拒绝不同响应或非1缩放，消费这些字段属于第4步。

行符号约定：`q = geometricError`，行计算 `J*v`；ERP模式目标为 `targetVelocity - ERP*q/dt`。适配器不预先再减一次Jv，Bullet求解器执行这个减法。force界乘dt恰好一次变成impulse界；传入impulse不再缩放。上下界是有限btScalar，`SIMD_INFINITY`使用Bullet的大有限哨兵，不接受IEEE NaN/Inf。

spring/restitution/bias、angular/outputForce、owner/row ID、累计冲量/帧号均在描述中保留。spring和restitution不能同时启用；原生硬行适配只接受无spring、无bounce、NO_BIAS/ERP_BIAS、固定bounds、零导入warmstart及对称响应。动态摩擦界、performance envelope消费、加速度式弹簧、逐行反馈和缓存迁移属于第4步。

## 每帧调用流程

1. 应用在安全步间更新参数，完成对象/引用有效性检查。
2. 用 `btConstraintFrameSnapshot::capture(step,dt,objects,provider)` 捕获只读状态。失败不修改旧快照；重复对象、无效frame/数值受控报错。
3. 类别builder根据快照生成行，并在此阶段更新持续角等状态。`btConstraintAngleTracker::prepare` 对同一step相同输入幂等；同step不同角或旧step报错。wrapped角unwrap要求相邻采样真实转角小于π；连续转动的大跨步坐标应直接由provider提供。
4. 对适配器调用 `prepare(frame,rows)` 并检查返回状态；成功后再加入world/执行step。每个接受的step必须递增。失败会禁用已准备行，不能继续把旧行当成功。
5. `getInfo1/getInfo2/createConstraintRows`只读已复制行；反复调用不修改角状态。求解dt不匹配时返回错误状态，不生成有效冲量。应用负责每次实际simulation step重新prepare；旧Bullet回调没有step ID，接口无法自动识别调用者重复模拟却未更新快照。
6. 在对象或拓扑移除前先移除适配器并invalidate；适配器不拥有body。调用者负责对象存活、ID解析、graph到world的注册和移除。

接口用法可直接参考 [测试源](../../test/ConstraintInterface/test_constraint_interface.cpp) 的 `testRigidWorld` 和 `runMultiBody`。其中对质量2、力上限2、dt=0.1的单行实际仿真，速度变化应为0.1；跨树两端反作用分别按质量缩放。

## 当前适配能力

| 输入/语义 | 第3步结果 |
|---|---|
| RB/RB、RB/world，对称硬标量行 | 可运行，现有Bullet SI求解；同一owner和统一反馈开关 |
| MB/world、不同MB树，显式广义硬行 | 可运行；维度校验、固定/浮动响应由Bullet提供 |
| RB/MB混合行、同MB树多端耦合 | 未开放；需第4步响应适配和同树交叉项，不能按两个独立体近似 |
| spring/bounce/KEEPBIAS、局部质量缩放、独立响应、动态bounds、导入累计冲量 | 当前适配明确返回UNSUPPORTED；描述和保存合同保留字段 |
| MB空间力反馈重建 | 未开放，outputForce=true受控拒绝；当前广义行不假装提供完整空间反馈 |
| PBD/FEM/附件 | 公共元素/附件数据及独立context/operator接口已建立；物理projector在第11步实施 |
| MLCP/批处理/多线程 | 本步未验收；以后按能力矩阵开放或明确fallback，不凭继承关系承诺支持 |

非刚体context的 `applyDeltas` 要先验证全部端点，再原子应用一批位置修正/冲量；必须实现重心分配和RB/MB反作用。operator是纯虚接口，不存在默认成功或空project实现。element point的通用校验只验证类型/权重，真实网格索引和topologyGeneration由context检查；11组支持与6组原生拒绝由后续附件factory按清单实施。

## 保存、加载与引用图

详见[二进制与引用规范](description-format.md)。`btConstraintDescriptionImporter`验证全图并事务复制/加载，不创建动力学对象。类别工厂通过 `canCreate/create/remove`明确宣告能力；未知或未实现payload不能静默忽略后创建成功。

新描述图是独立文件协议，不是旧 `.bullet` world快照。RB适配器的旧serializer只写合法的基类元数据和新type ID，避免零字节/空类型记录；不包含行和category payload，旧world importer不能重建新约束。要保存/恢复扩展必须使用描述图与应用的运行对象resolver；完整运行状态/类别payload codec在各类别实现中补齐。旧Bullet对象的序列化路径没有修改。

## 验证范围

清单/原源码验证与接口测试结果集中记录在[本次验证报告](validation/README.md)。接口测试包含格式版本/魔数/截断/非法引用/事务性、单位和坐标、帧重放、硬行实际求解、跨树反作用、明确拒绝和重心权重。它们不代替193项后续物理功能验收。

非刚体坐标补充：rigid/link点的m_localPoint使用COM/link局部坐标，world点使用世界坐标；actor局部点先经公共frame helper转换。triangle/tet由仿真网格重心权重定义，不把局部笛卡尔点混作重心坐标。

## 2026-11-18：普通刚体关节 TGS 扩展

以上第3步的限制描述当时通用硬行适配器，不是新 TGS 路径的能力拒绝表。当前四类普通刚体关节的具体 API、三阶段、混合/全关节 TGS、反馈与归档见 [ordinary-joints-tgs.md](ordinary-joints-tgs.md)。

`btTypedConstraint` 增加 `set/getPhysXTgsSettings`、`getPhysXTgsFeedback` 和 `onPhysXTgsFeedback`；行合同增加精确 hint、OUTPUT_FORCE、break 与 body0 offset。`btPhysXOrdinaryJointArchive`/`Factory` 为四类共用安全步间保存恢复、稳定对象解析、碰撞与引用生命周期。此 factory 的扩展 codec 供未来普通类别注册，当前不创建这些类别的真实物理对象。生产库仍可完全不链接 PhysX SDK。新类/虚方法改变 C++ ABI，应用需要重编译。

## Articulation 关节树与公共状态

`btPhysXArticulation` 提供固定／浮动关节树构建、五种树关节的活动轴和状态、父子 COM 帧、link 位姿及速度和步间归档。`getDofIndex` 按 link 和轴定位状态。`read` 实现共享的 `btConstraintCoordinateProvider`，用 `linkIndex - 1` 作为 MultiBody 引用索引。`getJointMotion` 提供在子 link COM 处表达的单位广义速度运动列。步间归档保留球形关节的部分锁轴姿态。 [关节树与公共状态](articulation-tree-state.md) · [转动和球形状态合同](articulation-rotation-phase4.md)

`btPhysXArticulationResponse` 为当前树帧准备质量响应，并支持整树批量冲量查询。`btPhysXArticulationTgs` 可一次步进，也可分为 `begin`、`startIteration`／`endIteration` 和 `finish`，迭代间可施加冲量。`evaluateState` 与正式状态写回复用运动学，用于读取暂存几何。步骤 2 的受支持关节和配置、单位及本地构建见 [Articulation 最小 CPU TGS](articulation-tgs-phase2.md)。

`setJointParameters` 配置 `FREE` 或 `LIMITED` 轴的驱动、摩擦、速度上界和位置限位。`getJointParameters` 读取有效参数。新树自动启用 PhysX 默认摩擦和速度上界，可用 `setUseNativeJointDefaults` 在步间调整。模式由归档版本保存。`setCouplings` 配置同一棵树的 Mimic 和两种腱。 [参数和归档使用](articulation-native-acceptance.md)

`btPhysXArticulationDynamicsWorld` 与 `btPhysXArticulationConstraintSolver` 接入同世界混合。用 `addArticulation` 注册树，`getArticulationView` 取 Bullet MultiBody 约束端点，`setLinkCollisionShape` 开启 link 碰撞，`getArticulationStatus` 查询结果。两种模式共用整树响应、TGS 位置／速度迭代、归档与回写。 [用法与边界](articulation-hybrid-phase3.md)

## 刚体与 Articulation 接触

`btBuildPhysXContactFrame` 将有序端点、固定步标识、距离参数、世界空间点流和有效材料整理为自包含输入。对象和步间状态沿用 `btConstraintObjectRef` 与 `btConstraintFrameSnapshot`。逐点冲量上限替换物体级默认值，零上限清除该点，`m_sourceIndices` 保留写回映射。可用 `btCombinePhysXContactMaterials` 处理形状／面材料，也可直接提交已解析的材料。

`btPhysXContactPatchCache` 提供步间存取和失效。准备阶段使用 `previousPatches` 取得相邻步的候选锚点，成功写回后使用 `commit` 发布可复用记录。持久锚点由独立 PATCH 算子和两个运行世界共用。 [接触公共合同与对照](contact-input-phase1.md)

`btStepPhysXHardContact` 接收公共接触帧和两个刚体的 COM 状态，执行单对标量 CPU TGS 硬法向步进。多对共享刚体可用 `btPhysXTgsRigidBody` 和 `btPhysXHardContactTgs` 的准备／逐轮接口，在每轮位置迭代后统一推进刚体。稀疏法向冲量保留源点索引和本帧分组。 [刚体硬法向 API 与调用顺序](contact-hard-normal-phase2.md)

场景接触使用 `getContactRouting().saveScenePatchCache(manifold, cache)` 复制已提交的 PATCH 历史。重建匹配的有序接触对后，在首次步进前调用 `restoreScenePatchCache(manifold, cache)`。缓存由应用单独持有。每个锚点的 `m_reusedAnchor` 表明实际复用。见[重建合同和逐帧验收](native-complex.md)。

两个运行世界通过 `getContactRouting` 共享接触路由。用 `setPairBackend` 配置逐对象对的后端和参数，用 `setDefaultBackend` 设置合格接触对的默认后端。流形适配入口从 Bullet 流形构建接触帧，TGS 冲量写回原流形索引。 [接触对配置和同世界调度](contact-hybrid-phase3.md)

`btStepPhysXPatchContact` 和分阶段 `preparePatch` 使用同一刚体法向块并添加 PATCH 约束。世界通过 `m_enablePatchFriction` 或 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)` 启用 PATCH，按流形查询逐锚点切向冲量。 [PATCH 用法、缓存和边界](contact-patch-phase4.md)

给端点配置 `m_torsionalPatchRadius` 或 `m_minTorsionalPatchRadius` 后，同一个 PATCH 入口会给合格的单锚点 patch 添加扭转行。`btPhysXPatchContactResult::m_torsionalImpulses`、`btPhysXHardContactTgs::getTorsionalImpulses()` 和世界路由器的 `getTorsionalImpulses(manifold)` 返回逐 patch 角冲量与有效半径。世界的 `getPreparedFrictionRowCount()` 统计切向和扭转总数，`getPreparedTorsionalRowCount()` 统计扭转子集。 [扭转摩擦参数、反馈与用法](contact-torsional-phase5.md)

`btStepPhysXNormalContact` 与 `prepareNormal` 接受同一帧的硬／柔法向点。力式使用负 `m_restitution` 和阻尼，加速度式另设 `BT_PHYSX_CONTACT_ACCELERATION_SPRING`。`btStepPhysXPatchContact` 和 `preparePatch` 同样接受这两种柔顺模式。运行世界通过 `m_overrideMaterial` 配置逐对的有效 PhysX 材料。 [刚体柔顺法向用法和源版系数](contact-compliant-phase6.md)

扩展接触固定输入用 `btPhysXTgsContactBody` 引用工作刚体或已开始的 `btPhysXArticulationTgs` 与树索引，传给 `prepareNormal` 或 `preparePatch`。逐轮 `solveIteration` 的 link 位置传空指针。同树 link 共享同一个树步骤。世界用 `getLinkCollider` 取端点，再走原有 `getContactRouting`。`setArticulationSelfCollision` 在步间启用同树流形并刷新相关碰撞算法。 [Articulation 扩展接触合同与示例](contact-articulation-phase7.md)

用 `setSceneContactGeneration(true)` 开启源版 CPU PCM。用 `setSceneShapeSettings` 配置单对象形状偏移、材料、触发器和投机 CCD。 `btPhysXContactSceneCallbacks` 支持按叶子过滤、面材料采样与逐点修改。 `getSceneEvents` 返回当前批的触发和接触事件，`getSceneContactFrame` 返回标记对应的完整帧，`getNormalImpulses` 返回原始点序冲量。 `getSceneFallbackPairCount` 报告选中但由 Bullet 处理的候选对。 [场景用法、参数优先级与差异](contact-scene-phase8.md)

要验证全 TGS 接触，可在启用场景构建后设置缺省 TGS 和 PATCH，逐步核对状态、实际 Bullet 行、原生反馈和回退计数。双路径测试覆盖同场景的混合配置、全 TGS 配置和步间后端切换。 [完整验收与复跑](contact-dual-acceptance-phase9.md)

## 2026-12-14 统一端点与扩展关节

`btPhysXTgsEndpoint` 统一世界、刚体和树端点。原有接触类型名作为别名保留。树根索引 0 对应 `btConstraintObjectRef` 的 link −1。帧读取核对树版本、迭代和姿态数组。刚体工作状态由每步序号与初始化版本识别。树使用应用提供的 ID，刚体场景接触仍使用碰撞代理身份，不要跨场景持久化代理编号。

`btPhysXExtendedJointTgs` 消费已有带符号的 1D 行。用 `btPhysXArticulationDynamicsWorld::getArticulationJointEndpoint` 取得关节几何视图，`addTgsConstraint` 显式选择 TGS，`addConstraint` 和 `addMultiBodyConstraint` 保留原生 Bullet 行。`bindCoupling` 支持树内及普通引用。步间先恢复应用对象及树，再重建绑定并恢复相位。 [完整用法、测试与限制](unified-tgs-3-7.md)

## 2026-12-14 通用约束接口与生命周期

两个世界通过 `getConstraintLifecycle()` 提供 `createConstraint`、`setActors`、COM／原点变化通知、断裂监听和残差开关。回调的第二端 Jacobian 沿用 PhysX 减号约定，公共层转成已有的带符号行。每次实际子步最多 20 行。自定义对象由场景拥有，应用负责 connector 与 listener 的寿命。普通工厂对象使用工厂的 `setActors`，继续保留原 ID 和存档能力。含 link 的行需选择 TGS。[使用方法与限制](constraint-lifecycle.md)

## 2026-12-14 刚体与 Articulation 运行状态

在两个集成世界用 `btRigidBody::setPhysXRuntimeSettings`、`setPhysXMotionSettings` 显式启用动态刚体运动、休眠和稳定化。运动学对象用 `setPhysXKinematicTarget` 提交世界 COM 目标。树用 `btPhysXArticulation::setRuntimeSettings`、`setLinkMotionSettings`，已注册树优先用世界的 `putArticulationToSleep`、`wakeUpArticulation`、`setArticulationFixedBase`。动态刚体可在步间捕获和恢复快照，启用运行策略的树写 `BTPXART6`。刚体布局及多体约束虚表已变化，使用方需重新构建。[参数优先级、混合与全 TGS 用法、复现和边界](runtime-state.md)

## 2026-12-14 逐形状设置与接触对生命周期

两个集成世界通过 `getContactRouting()` 使用 `getSceneShapeSettings(object,leaf,out)`、`setSceneShapeSettings(object,leaf,settings)` 和 `clearSceneShapeSettings(object,leaf)`。叶索引从零开始，按复合形状深度优先展开。开启场景几何后为目标对象对选择 TGS。注册 `setSceneFilter` 后由有状态过滤器决定检测、响应和报告，原 `setSceneCallbacks` 保留材料取样、修改和新增的 `onSceneEvents`。可按叶或整对象 `resetSceneFiltering`。接触对 ID 只在本场景有效。删除事件先检查移除掩码，读取速度及姿态前检查 `m_extraData`。库和调用方需重编。[代码示例、验收与限制](shape-pair-lifecycle.md)

## 2026-12-14 原生离散接触几何

`BulletDynamics/Dynamics/btPhysXSceneGeometry.h` 提供 `btPhysXSceneGeometry`。通过 `buildHeightField`、`buildConvexCore`、`buildCustom`、`buildTriangleMesh` 或 `buildSdf` 构建资源，赋给 `btPhysXContactSceneShapeSettings::m_geometry`，相对叶姿态由 `m_geometryPose` 指定。用 `setSceneShapeSettings` 绑定。用 `supportsPair` 判断响应组合，`supportsOverlap` 判断重叠查询组合。事件中 `m_geometryType` 表示实际原生类型，`m_shape` 保留 Bullet 代理。设置为空保留原转换方式。库和使用方需重编。[参数、混合和全 TGS 场景、源版差异与复现](native-contact-geometry.md)

## 2026-12-15 非 PCM 离散狭相与缓存

`btPhysXContactSceneParameters::m_narrowPhase` 的 `m_enablePcm` 默认 true，`m_disableContactCache` 默认 false。两位在启用场景时确定。传统狭相调用固定源版的 `g_ContactMethodTable`。禁用局部接触缓存只影响非 PCM 允许表，不影响 PCM 和 PATCH。用 `getSceneNarrowPhaseStatistics()` 查看最近一次检测，用 `resetSceneContactCache(object,leaf)` 清缓存并保留过滤决定与配对身份。直接几何查询可以传同一选项，缓存提供 `lastResult()`。库和调用方需重编。[四种配置、使用示例与验收](native-contact-legacy.md)

## 2026-12-15 PhysX CPU sweep CCD

`btPhysXContactSceneParameters::m_enableCcd` 默认关闭。场景、对象和接触对同时启用才会主动扫掠。在两个世界中通过 `getContactRouting().setSceneCcdBodySettings(object,settings)` 设置动态刚体或 link。默认过滤使用 `m_ccdPairFlags`，自定义过滤显式返回 `BT_PHYSX_SCENE_DETECT_CCD` 和需要的求解／通知位。逐对 Bullet 覆盖继续生效。

`btPhysXSceneGeometry::sweepCcd` 提供独立几何查询。场景中用 `modifyCcdContact` 修改扫掠接触。用 `getSceneCcdContacts()` 和 `getSceneEvents()` 读取本子步的命中和事件，`m_ccdContact` 为关联索引。库与使用方需一起重编。[两种使用方式、参数、支持边界与 SDK 验收](native-sweep-ccd.md)。

## 2026-12-15 接触与断裂报告

通过 `getConstraintLifecycle().setBreakListener` 注册断裂监听器。每个实际子步写回后先完成过滤结算，再逐条调用 `onConstraintBreak`。每次传一条记录。`getBreakEvents()` 保留本次外层步进已经完成的断裂，事件含子步序号和反馈快照。未启用原生几何时也能收到断裂。Bullet 流形回退的诊断仍由路由返回，不丢弃已成功完成的子步。

通过 `getContactRouting().setSceneCallbacks` 注册场景监听器，按需订阅 FOUND、PERSISTS、LOST、CCD、接触点和额外数据。触发批次走 `onTrigger`，随后每个 actor 对走一次 `onContact`。同步查询使用 `getSceneContactReports()`。`m_extraDataIndices` 给出各轮首次请求数据的形状对下标。`m_actorPose` 为世界 actor 帧，`m_eventPose` 为世界 COM 帧。`BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS` 打开点及法向冲量快照。`onSceneEvents` 最后收到原逐叶数据，同一事件只统计一次。库和调用方需重编。[可编译示例、时序和两种路径](native-report-timing.md)

## 2026-12-15 · CPU 场景与求解策略

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 共用 `getContactRouting().setCpuSceneSettings(const btPhysXCpuSceneSettings&)`。默认关闭，场景步外设置 `m_enabled=true` 后启用。后端选择、原生接触生成、刚体运行状态仍分别指定。`getCpuScene()` 提供 `settings()`、`statistics()`、`getBodyInfo(object,info)` 和 `activeActors()`。只读记录对应最后实际子步，零步清空，删除对象后不可继续使用旧指针。

`btPhysXTgsRigidBody::getIntegratedAngularMotion()` 输出世界角位移，`getIntegratedScaledAngularMotion()` 保留求解器惯量缩放。普通世界行与原生浮点行分别使用两者。`btRigidBody` 和路由等结构布局有变动，库和调用端需要同时重编。完整配置、按对混合、合格行全 TGS、诊断和源版差异见[顺序 15](native-cpu-policy.md)。
