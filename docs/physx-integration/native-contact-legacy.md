# 顺序 12 · 原生非 PCM 狭相和缓存选项

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

2026-12-15，4090 上的 `bullet_p`。源版为 PhysX 5.6.1 CPU，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。本轮在[逐叶设置与接触对生命周期](shape-pair-lifecycle.md)和[原生离散接触几何](native-contact-geometry.md)之上增加传统离散狭相。已有场景默认使用 PCM。C++ 公开类型布局及几何查询签名有变化，重新编译库和调用方。

## 如何使用

开启 `BUILD_PHYSX_SCENE_GEOMETRY=ON`。两个集成世界 `btPhysXTgsDynamicsWorld`、`btPhysXArticulationDynamicsWorld` 都通过 `getContactRouting()` 使用相同选项。这里的 PCM 指持久接触流形。它决定如何生成接触点，求解仍由各接触对的后端决定。

| `m_enablePcm` | `m_disableContactCache` | 源版场景标志 | CPU 离散接触 |
|---|---|---|---|
| true | false | 默认 `eENABLE_PCM` | 既有 PCM 流形与缓存策略 |
| true | true | 同时设置 `eENABLE_PCM` 和 `eDISABLE_CONTACT_CACHE` | PCM 仍生效。源版只在非 PCM 分支读取局部点缓存开关 |
| false | false | 两位均清除 | 调用非 PCM 分派表，允许表中指定的几何对复用局部接触 |
| false | true | 仅 `eDISABLE_CONTACT_CACHE` | 每次调用非 PCM 内核，不保存或命中局部点缓存 |

以下示例放入返回 bool 的函数中。先启用场景，再注册形状设置和过滤回调。`a`、`b` 为已经加入世界的碰撞对象引用。

```cpp
auto& route = world.getContactRouting();
btPhysXContactSceneParameters params;
params.m_narrowPhase.m_enablePcm = false;
params.m_narrowPhase.m_disableContactCache = false;
if (!route.setSceneContactGeneration(true, params).isOk()) return false;
if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
if (mixed && !route.setPairBackend(a, b, BT_CONSTRAINT_BACKEND_BULLET).isOk())
    return false;
world.stepSimulation(btScalar(1) / 64, 0);
auto stats = route.getSceneNarrowPhaseStatistics();
return route.getStatus().isOk() && route.getSceneFallbackPairCount() == 0;
```

- **全 TGS** 需要清除已有 Bullet 对覆盖，为关节另行选用相应 TGS 入口。**混合** 可保留选定的 Bullet 对和 Bullet 关节。非 PCM 与 PCM 的选择以原生接触场景为单位，Bullet／TGS 选择以对象对为单位，几何和过滤设置以叶为单位。显式 Bullet 对不计入回退。
- 按 `PxSceneDesc.h` 的场景创建语义，这两位不可热改。重复启用时若不同则返回错误并保留原配置。确需切换时，在步间先调用 `route.setSceneContactGeneration(false)`，再用新参数启用。重建会释放原生场景里的叶设置、配对、回调注册和缓存，需要重新配置。
- `getSceneNarrowPhaseStatistics()` 返回最近一次检测的 `m_pcmPairs`、`m_legacyPairs`、`m_contactCacheHits`、`m_contactCacheMisses`。单位是实际完成狭相的叶对，包括生成零个点的对。Trigger、过滤跳过和 Bullet 对不计入。命中与未命中只统计启用局部缓存且在源版允许表中的对。检查真实求解还应查看 `getPreparedNormalRowCount()`、`getSceneContactFrame()`、`getNormalImpulses()` 及速度写回。
- 直接查询可给 `btPhysXSceneGeometry::generate` 的末参数传 `params.m_narrowPhase`，省略时沿用 PCM。每个有序几何对独占一个 `btPhysXSceneGeometryCache`。通过 `lastResult()` 读取 `Pcm`、`LegacyUncached`、`LegacyMiss` 或 `LegacyHit`，未生成、失败或重置时为 `NotGenerated`。直接查询切换模式或几何资源时重建对应缓存。

## 约束构建

`src/BulletDynamics/Dynamics/btPhysXSceneGeometry.h` 定义两种入口共用的狭相选项和查询结果。`Dynamics/btPhysXContactScene.h`、`btPhysXContactRouting.h` 与 `btPhysXContactScene.cpp` 负责场景参数、缓存寿命和计数。沿用顺序 11 的几何资源、局部位姿、材料、过滤和形状身份。轴对齐平面采用 `GuBounds.cpp` 对应的半空间包围盒筛选叶对，避免超出接触范围时提前缓存空结果。Bullet 仍提供对象宽相。

`PhysXGeometry/btPhysXSceneGeometry.cpp` 负责统一参数检查和接触点映射。PCM 走已有的 `PxGenerateContacts`。新增的 `PhysXGeometry/btPhysXGeometryLegacy.{h,cpp}` 复用内置固定版本的 `g_ContactMethodTable`。按几何类型排序后调用真正的非 PCM 内核，返回时恢复路由顺序的法线、面号和端点。相同类型在非 PCM 路径按源版动态／静态、link 规则选取顺序，Actor ID 以 Bullet 代理 ID 近似。直接查询保留输入顺序。触发器仍走 overlap。已有的支持组合和自定义回调约束见[顺序 11](native-contact-geometry.md)。

## 后端准备

源版对照为 `physx/source/lowlevel/common/src/pipeline/PxcNpBatch.cpp`、`PxcContactMethodImpl.cpp` 和 `PxcContactCache.cpp`。局部点缓存使用原表 `g_CanUseContactCache`。对当前九种 CPU 几何类别，40 种支持的无序几何组合中有 19 种启用这一缓存。每对在表中只列一次。

| 源版类型 | 可复用局部接触的对方类型 |
|---|---|
| Sphere | Capsule、ConvexMesh、TriangleMesh、HeightField |
| Plane | Capsule、Box、ConvexMesh |
| Capsule | Capsule、Box、ConvexMesh、TriangleMesh、HeightField |
| Box | Box、ConvexMesh、TriangleMesh、HeightField |
| ConvexMesh | ConvexMesh、TriangleMesh、HeightField |

- 未命中时调用该对的源版内核，保存两侧原始位姿、接触点、法线和分离距离。有面号时保留面号，共用法线只存一次。支持空结果。缓存内容位于材料合并及接触修改之前。禁用局部点缓存不清除 Box–Box 的 SAT 特征提示，也不关闭 PATCH 强摩擦历史。
- 以最近一次实际生成时的相对位姿为基准。相对平移最大分量变化严格小于 `0.01 × lengthScale`，四元数最大分量变化严格小于 `0.01` 才命中。命中时保留生成帧法线，把原接触点分别经两个端点的局部空间移到当前世界，取中点并按两点差在法线上的投影更新分离距离。连续命中不移动基准。
- 每个场景叶对拥有独立缓存。替换几何、改变偏移、重置过滤、触发器切换、叶失效、后端切换和移除均会按配对生命周期处理旧状态。仿真步间的非运动学对象外部位姿变化、复合叶局部变换改变会清除对应的狭相和摩擦历史。比较时使用上一子步积分后的位姿，正常推进允许复用缓存。参考 `ScShapeSimBase.cpp`、`ScShapeInteraction.cpp`。
- 独立调用 `performDiscreteCollisionDetection()` 保留原有逐帧输入行为。手动瞬移、运动学对象跳变或需要保留形状身份的显式失效，可调用 `route.resetSceneContactCache(body,leaf)`，省略叶索引则处理此对象的所有叶。该接口保留过滤决定与形状、配对 ID。只重置直接几何查询时调用 `cache.reset()`。要重新过滤仍用 `resetSceneFiltering`，需要重建隐式烹制几何时用 `invalidateSceneGeometry`。

## 求解和边界

两种狭相结果进入同一个 `btBuildPhysXContactFrame`、刚体／Articulation 扩展准备和 TGS 子步，复用 PATCH、扭转摩擦、冲量和报告。两种路径均可与 Bullet 对共享一个刚体，后端由对象对决定。没有额外的非 PCM 求解器。

- 适配层复用源版缓存规则和压缩字段，在项目的单对对齐缓冲区内保留生成帧。源版每帧 16 KiB 内存池、线程流分配、冻结对资源复制和并行任务调度未照搬。统计口径为当前检测中的实际狭相调用。缓存命中只说明接触点复用，不能作为求解成功的唯一依据。
- Bullet 负责世界、对象宽相、岛和代理，以及选定的 Bullet 碰撞和约束。关闭 `BUILD_PHYSX_SCENE_GEOMETRY` 时仍可使用既有 Bullet 和固定输入求解。原生多次 sweep CCD、CCD 报告、GPU、完整 SIMD 批次及场景查询不在这一阶段。Kinova、既有实验协议及历史结果保持不变。

## 验收与复验

新增专项由 `test/PhysXContact/test_physx_legacy.cpp`、`test_physx_legacy_native.cpp` 及复用的 `test_physx_geometry*.cpp` 组成。缓存与狭相用例名称以前缀 `PhysXLegacy_`、`PhysXLegacyNative_` 区分。

| 检查 | 范围及结果 |
|---|---|
| 项目双路径 | 15 个场景 × 2 个世界 × 混合／全 TGS × 非 PCM 缓存开／关，共 120 项。另有 4 类真实 link × 2 种路径 × 两种缓存配置，共 16 项。包含共享刚体两侧分别由原生与 Bullet 求解。 |
| 项目边界 | 19 项覆盖严格阈值、长度尺度、旋转、空结果、输入顺序、重置、失效、替换、回调和后端切换。共 155 项项目测试。 |
| 独立非 PCM 表 | 固定版 SDK 的 `g_ContactMethodTable` 和 `g_CanUseContactCache`。40 对 × 双顺序 × 4 帧 × 两种缓存配置，共 640 次查询，1,600 个点。点、法线与分离最大误差 6.06e-8 以内，核对高度场面索引。自定义配对用同规则回调验证调度，不代表任意自定义算法。 |
| 独立 SDK 连续缓存 | 盒体、球对高度场、从接触范围外进入、瞬移和带载滑动。5 个场景 × 4 种标志组合 × 6 帧。与 SDK `nbDiscreteContactPairsWithCacheHits` 比较。开启非 PCM 局部缓存的自然运动场景各命中 3 次，逐帧瞬移为 0。关闭局部缓存或使用 PCM 时此计数为 0。带载场景另核对法向总冲量及速度，三次命中均有响应。 |
| 独立 SDK TGS 轨迹 | 两种非 PCM 配置各 6 个刚体场景，步长 1/64 秒，4+1 迭代，连续 4 帧。位置、线速度、角速度最大向量差分别小于 1.61e-7、5.08e-7、1.37e-6。判据为 2e-5。以上三组共 34 项 SDK 用例。 |

本轮独立 SDK 场景使用刚体。link 的混合和全 TGS 响应由项目测试核对。四个配置的用例范围不同，各自按 CTest 名称去重。几何和缓存专项已计入各组，不能再叠加。对照测试链接固定的外部 SDK。其 Linux 发布库用 `-fno-rtti` 构建，两份几何对照驱动需要同时创建 Bullet 对象，因此保留 RTTI，使用 UBSan 时只对这两份驱动的编译单元关闭 vptr 检查。项目库及独立项目测试保留完整的 ASan、UBSan 和泄漏检查。

正式回归在 4090 项目相对路径 `test/PhysXContact/results/native-contact-legacy-20261215/validation-oVSZYh/`。双精度 1015/1015，单精度 785/785，ASan＋UBSan（含泄漏检查）567/567，关闭原生几何 59/59。覆盖本项目选定的普通关节、多刚体、接触与公共支撑测试。改动前的 182 项相关基线在同级 `baseline/`。本轮独立的几何缓存专项在双精度中 189/189。

在 4090 项目根目录执行。前两条针对已有双精度构建，最后一条在独立结果目录完成四组构建和测试。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-contact-legacy-20261215/double
"$C/cmake" --build "$B" --target Test_PhysXGeometry Test_PhysXLegacy Test_PhysXGeometryNative Test_PhysXLegacyNative -j6
"$C/ctest" --test-dir "$B" -R '^PhysXLegacy(Native)?_' --no-tests=error --output-on-failure -j6
bash test/PhysXContact/results/native-contact-legacy-20261215/validation-oVSZYh/reproduce.sh
```

正式目录含各组 `commands.txt`、构建与 CTest 日志、JUnit、`double/legacy-native.log`、`test-summary.json`、`source-after.sha256`、`files.tsv` 和 `step12.patch`。补丁相对于本轮开始前的服务器工作树。`float/legacy-linkage.txt` 与 `float/legacy-symbols.txt` 记录单精度独立测试的外部依赖。
