# 顺序 10 · 逐形状设置和接触对生命周期

> 2026-12-15 更新见[三板块复核顺序 9、10](native-events-capacity.md)。配置接触报告的初始字节数和可否扩容时，使用创建原生场景时的参数。离散、丢失、移除和 CCD 报告共用容量，触发器独立分发。

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

> 2026-12-15 更新。原生 CPU 场景现支持 PCM 与非 PCM 两种狭相。创建选项、局部缓存失效及独立 SDK 对照见[缺项顺序 12](native-contact-legacy.md)。下文保留原阶段记录。

> 2026-12-14 更新。原生高度场、ConvexCore、Custom、SDF 网格与双路径验收见[缺项顺序 11](native-contact-geometry.md)。下文保留原阶段的验收记录。

2026-12-14，4090 服务器 `bullet_p`。源版固定为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。沿用 [场景接触构建](contact-scene-phase8.md)、[双路径验收](contact-dual-acceptance-phase9.md) 和 [运行状态](runtime-state.md)。本轮覆盖离散形状对和现有投机距离路径。保留原场景的默认后端、原有回调和历史实验。本轮不涉及 Kinova。

## 约束构建

在 `src/BulletDynamics/Dynamics/btPhysXContactScene.{h,cpp}` 扩展形状、过滤和事件合同。原版对照位置为 `physx/include/PxShape.h`、`PxFiltering.h`、`PxSceneDesc.h`、`PxScene.h` 及 `physx/source/physx/src/NpShape.cpp`。

- 碰撞对象仍可配置整组默认值。普通形状索引为 0，复合形状按深度优先展开，跳过空形状。两个位置复用同一个形状指针时仍有独立的叶子 ID、材料、偏移、过滤数据和缓存。新重载按叶子完整覆盖，清除后继承对象配置，未配置时使用场景默认和 Bullet 材料。推荐先获取当前值，再修改所需字段。
- 每叶支持接触／静止偏移、扭转半径及最小值、材料、Trigger、启用状态、四个 32 位过滤字和已有端点参数。有效接触偏移非负且严格大于静止偏移，半径非负。无效设置返回失败，保留旧值。逐对材料覆盖、逐面取样及修改回调仍沿用原有优先级。源版属于 actor 的强制运动学通知、投机距离开关在此适配层也可按叶子设置。
- 对象宽相包围盒按所有启用叶子的最大扩张距离保守扩张，候选再按各叶包围盒和接触距离筛选。PCM 使用各自偏移之和。投机距离按叶计算。Trigger 走几何 overlap，不产生响应行、持续报告或额外速度数据。Trigger 对 Trigger 和禁用叶子直接排除。
- 修改网格顶点、重排复合子形状后在步间调用 `invalidateSceneGeometry(object)`，使旧叶 ID、配对、缓存和逐叶覆盖失效，再按新索引设置。对象级默认值保留。用 `setLinkCollisionShape` 替换 link 几何时保留 link 和逐对后端选择。形状移除和 actor 移除区分报告。

## 后端准备与过滤

公共入口为 `Dynamics/btPhysXContactRouting.{h,cpp}` 及 `btPhysXContactScene.cpp`。原版对照为 `physx/source/simulationcontroller/src/ScFiltering.cpp`、`ScNPhaseCore.cpp`、`ScShapeInteraction.cpp` 和 `ScScene.cpp`。两个世界复用同一份过滤和生命周期代码。

| 操作 | 行为 |
|---|---|
| `setSceneFilter` | 注册借用的 `btPhysXContactSceneFilter`。过滤器优先于旧的逐次 `filterPair`。旧接口的材料取样和接触修改仍可使用。传空指针解除注册。 |
| `filterShader` | 形状包围盒建立重叠时运行。可读对象、叶子、四字过滤数据和 static／dynamic／kinematic／link／trigger 属性。通过引用指定检测、求解、修改和报告标志。 |
| `BT_PHYSX_FILTER_CALLBACK` | 请求 `pairFound` 决定过滤结果。初建 Trigger 依固定版 `createTriggerElementInteraction` 只执行 shader，初次重叠不执行 `pairFound`。 |
| `BT_PHYSX_FILTER_NOTIFY` | 从 `pairFound` 返回时保留跟踪。形状包围盒退出、重过滤、重置或移除时发送 `pairLost`。过滤跟踪与实际触碰是两层状态，正间隙下也可有前者。 |
| `BT_PHYSX_FILTER_SUPPRESS` | 暂停检测与响应。过滤数据或属性变化时可重新评估。可与 NOTIFY 一起保持跟踪。 |
| `BT_PHYSX_FILTER_KILL` | 本次重叠期间忽略数据变化。分离后重入或显式重置才重新建立。与 SUPPRESS 同时给出时按源版采用 SUPPRESS。 |
| `statusChange` | 实际步求解后循环查询，直到返回 false。只能指定已跟踪的 ID，并给出完整 pair/filter 标志。要继续跟踪需保留 NOTIFY。转为抑制时同一子步可先收到 PERSISTS 再收到 LOST。 |
| `resetSceneFiltering(object, leaf)` | 在步间清除指定叶子配对和缓存，唤醒对象，按原订阅补发 LOST。下一检测允许重新 FOUND。省略 leaf 则处理整个对象。 |

创建场景时可独立选择 `m_staticKinematic` 和 `m_kinematicKinematic`，默认 SUPPRESS。KEEP 允许进入过滤和报告，KILL 忽略当前重叠。运动学强制通知由 `m_forceStaticKinematic` 和 `m_forceKinematicKinematic` 控制。无动态响应端点时只报告，不构建求解行。Bullet 的 broadphase group/mask、碰撞禁用和树自碰撞规则仍是前置条件。运动学对测试显式设置相容的 group/mask。

## 求解和回写

`Dynamics/btPhysXTgsDynamicsWorld.cpp` 和 `Featherstone/btPhysXArticulationDynamicsWorld.cpp` 在运行策略准备前采样动态刚体速度，在实际子步求解与回写后完成报告。树通过已有 link 速度接口读取。硬法向、两种柔顺法向、切向 PATCH、扭转和扩展接触行继续复用原求解器。

- `getSceneEvents()` 返回最近一次检测的事件。一次步进包含多个物理子步时，可实现 `btPhysXContactSceneCallbacks::onSceneEvents` 收到每个有事件子步的批次。只调用离散检测时可直接读取 FOUND／PERSISTS／LOST 和检测时的有效数据，缺少实际求解时没有 POST。
- `m_pairId` 是本场景内的配对身份。报告含两个叶子 ID、actor 对首次和最后触碰标志。删除时在下一次检测发出订阅的 LOST，`m_removedShapeMask` 和 `m_removedActorMask` 的位 i 对应端点 i，移除的指针清空。两端在同一步间移除也不会保留悬空指针。LOST 无流形和输入帧。
- 用 `BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY`、`BT_PHYSX_SCENE_POST_SOLVER_VELOCITY`、`BT_PHYSX_SCENE_CONTACT_EVENT_POSE` 请求数据，按 `m_extraData` 有效位读取线角速度及世界 COM 位姿。接触帧保留完整点流，响应反馈可通过现有冲量查询接口取得。事件、帧及流形都是借用视图，请在下一次检测或改变场景之前复制所需数值。过滤器、回调对象需活到解除注册。回调期间只读世界，变更在步间提交。

## 用法

两个世界使用同一接口。以下示例中的对象已注册，`compound` 至少有两个叶子。先用 CMake 启用 `BUILD_PHYSX_SCENE_GEOMETRY=ON`。场景参数、事件结构及回调虚表已改变，库和调用方都需重编。

```cpp
auto& route = world.getContactRouting();
btPhysXContactSceneParameters params;
params.m_staticKinematic = BT_PHYSX_PAIR_KEEP;
if (!route.setSceneContactGeneration(true, params).isOk()) return false;

// 全 TGS 模式下按默认后端处理所有合格对象对。
if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;

btPhysXContactSceneShapeSettings leaf;
if (!route.getSceneShapeSettings(compound, 0, leaf).isOk()) return false;
leaf.m_endpoint.m_contactOffset = btScalar(.06);
leaf.m_endpoint.m_restOffset = btScalar(.01);
leaf.m_endpoint.m_torsionalPatchRadius = btScalar(.025);
leaf.m_filterData.word0 = 7;
if (!route.setSceneShapeSettings(compound, 0, leaf).isOk()) return false;

if (!route.getSceneShapeSettings(compound, 1, leaf).isOk()) return false;
leaf.m_trigger = true;
if (!route.setSceneShapeSettings(compound, 1, leaf).isOk()) return false;

// 混合模式下为另一对对象保留 Bullet 接触。
if (mixed && !route.setPairBackend(otherA, otherB, BT_CONSTRAINT_BACKEND_BULLET).isOk())
    return false;
```

若需要跟踪过滤生命周期，可参考 `test/PhysXContact/test_physx_shape_pairs.cpp` 中的 `Filter` 和 `Recorder`。用 `route.setSceneFilter(&filter)` 注册有状态过滤器，`route.setSceneCallbacks(&recorder)` 接收报告。应用需要为普通接触显式设置 NOTIFY 标志。若默认后端为 Bullet，则用 `setPairBackend` 将需要此功能的对象对交给 TGS，PATCH 用 `btPhysXContactPairSettings::m_enablePatchFriction` 打开。树先用 `world.getLinkCollider(tree, link)` 取得碰撞对象。检查 `getStatus()`、`getSceneFallbackPairCount()`、`getPreparedNormalRowCount()` 和实际流形归属。

## 验收和复现

改动前场景构建／接触验收基线在 `test/PhysXContact/results/native-shape-pairs-20261214/run-nXXaq5/`，25/25 通过。改前工作树快照保存于 `build/native-shape-pairs-20261214/before.tar`，包含顺序 9 完成后的既有修改。正式独立结果在 `test/PhysXContact/results/native-shape-pairs-20261214/validation-M8WFYi/`，对应 `files.tsv`、`source-after.sha256`、`step10.patch`、`reproduce.sh`、`test-summary.json`、各组命令与 XML。补丁以实际工作树为基线，使用前核对已有修改。

| 构建 | 新项目用例 | 新 SDK 对照 | 含历史选定回归 |
|---|---:|---:|---:|
| Release 双精度，CPU PCM | 53 | 14 | 723/723 |
| Release 单精度，CPU PCM，另建普通关节 SDK 对照 | 53 | 0 | 552/552 |
| Debug 双精度，CPU PCM，ASan／UBSan 和泄漏检查 | 53 | 0 | 300/300 |
| Release 单精度，关闭场景几何及独立 SDK | 0 | 0 | 58/58 |

计数按每个构建内 CTest 名字去重。双精度包含统一接口与本轮专项 271、普通关节 97、树 47、接触 63、既有树及接触 SDK 51、普通关节算子与轨迹 192、齿条 2。各构建有重复用例，不跨构建累加。单精度和检查构建本轮均开启场景几何，覆盖范围与顺序 9 有差异。未执行仓库全部 Bullet 测试。

- `test/PhysXContact/CMakeLists.txt` 注册测试。`contact_scene_fixture.h` 从旧的 `test_physx_contact_scene.cpp` 提取共用场景，保留原有用例。`test_physx_shape_pairs.cpp` 对两个世界各跑 25 项，另有树碰撞叶混合、全 TGS、替换共 3 项。覆盖两个叶子复用同一球体、正间隙、材料与偏移、半径、Trigger、禁用、首次／最后接触、过滤切换、逐叶重置、移除、运动学及多子步通知。
- `test_physx_shape_pairs_native.cpp` 创建独立 `PxScene` CPU TGS。逐步比较触碰事件序列和整个场景的过滤回调次数、首次／最后标志次数以及删除标记。普通与带重力冲击还比较指定方向上的求解前后速度和事件位置，容差 2e−5。结果见 `double/shape-pairs-native.log`。F、P、L 表示进入、持续、离开。每个竖线代表一步，斜线分隔本项目及 SDK。status 用例为 `|F|PL|`，即第二步先持续后离开。loaded 用例速度由 −1 变为 0，事件位置为 1。

在服务器项目根目录执行，前两条命令复用现有双精度构建。最后一条在 4090 使用固定版 SDK 和已有基线，创建新的独立结果目录。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-shape-pairs-20261214/double
R=test/PhysXContact/results/native-shape-pairs-20261214/validation-M8WFYi
"$C/cmake" --build "$B" --target Test_PhysXShapePairs Test_PhysXShapePairsNative -j6
"$C/ctest" --test-dir "$B" --output-on-failure --no-tests=error -R '^PhysXShapePairs(Native)?_'
bash "$R/reproduce.sh"
```

## 源版差异和边界

1. 默认由 Bullet 负责对象、宽相、预过滤、世界步进和显式选中的原生 SI 行。启用顺序 15 后，PhysX 对的原生场景宽相见下节。后端按对象对选择，叶子控制该对内的检测、报告和响应。同一个对象对不能把一片叶子派给 Bullet、另一片派给 TGS。显式 Bullet 对不经过本轮 PhysX 形状过滤。需要 Trigger 或禁用叶子时须将所属对象对路由至原生场景路径。
2. 受保护的 Trigger、禁用叶子和有状态过滤对遇到不支持的几何时返回错误，避免整对回退产生错误响应。普通不受保护的对沿用旧回退策略。全 TGS 验收限于支持的几何与端点。
3. 使用场景内顺序 ID 和同步 C++ 回调。`onContact` 按 actor 对分组并按轮次索引额外数据，`onSceneEvents` 继续提供逐叶数据。`m_eventPose` 保留世界 COM 帧，`m_actorPose` 提供世界 actor 帧。数据生命周期和多轮采样见[顺序 14](native-report-timing.md)。未实现 SDK 二进制事件流、跨场景持久化过滤 ID、原生并行回调调度或完整岛系统。
4. 本轮无 sweep CCD、多 pass／resweep、CCD 修改或碰撞时刻报告。投机距离仅扩展离散候选。固定版 `PxFiltering.h` 将力阈值通知限定在 CPU PGS，因此没有为 TGS 新造该功能。原生高度场及其他未支持几何保留原边界。

## 2026-12-15 · CPU 场景候选

见[顺序 15](native-cpu-policy.md)。同时启用 CPU 策略和原生接触生成后，逐叶离散候选可来自 PABP、ABP、SAP 或 MBP。MBP 空区域不产生原生对，区域外扫掠按共同区域过滤。配对仍经过组、掩码、过滤和既有后端选择。显式 Bullet 对继续走 Bullet。可选平均点在修改回调前生成。重配策略会重建宽相，原有触碰生命周期仍按实际叶对结算。
