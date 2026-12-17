# 顺序 13 · PhysX CPU sweep CCD

> 2026-12-15 更新见[三板块复核顺序 13](native-complex.md)。固定根且无内部耦合时按根子分支分别推进。两个独立滑块在同一帧分别获得 200 的冲量，重复反弹每帧命中三次。碰撞帧的原版关节缓存与实际 link 状态有时序差异。此次未改变同对双 link 排除策略。

2026-12-15，4090 上的 `bullet_p`。源版为 PhysX 5.6.1 CPU，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。代码沿用项目私有命名空间里的 Gu 扫掠函数。独立 SDK 仅用于原版对照。默认仍关闭 sweep CCD。公共结构和回调虚表有改动，库和 C++ 调用方都要重新编译。

## 两条路径怎么用

启用 `BUILD_PHYSX_SCENE_GEOMETRY=ON`。`btPhysXTgsDynamicsWorld` 与 `btPhysXArticulationDynamicsWorld` 共用下面的设置。示例中 `moving` 是已加入世界的动态刚体或 `world.getLinkCollider(tree,link)` 返回的碰撞对象所指的 link。`otherA` 和 `otherB` 是希望保留 Bullet 求解的对象，可与高速物体共享端点。每个设置函数都返回 `btConstraintStatus`。

```cpp
bool configureCcd(btPhysXContactRouting& route, btCollisionObject& moving,
                  btCollisionObject& otherA, btCollisionObject& otherB, bool mixed)
{
    btPhysXContactSceneParameters p;
    p.m_enableCcd = true;
    p.m_ccdMaxPasses = 2;
    p.m_ccdPairFlags = BT_PHYSX_SCENE_DETECT_CCD | BT_PHYSX_SCENE_NOTIFY_FOUND |
                       BT_PHYSX_SCENE_NOTIFY_CCD;
    if (!route.setSceneContactGeneration(true, p).isOk()) return false;
    if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
    if (mixed && !route.setPairBackend(otherA, otherB, BT_CONSTRAINT_BACKEND_BULLET).isOk())
        return false;
    btPhysXCcdBodySettings body;
    body.m_enableCcd = true;
    body.m_enableCcdFriction = true;
    return route.setSceneCcdBodySettings(moving, body).isOk();
}
```

- **混合**。在新世界用 `mixed=true`。保留的 Bullet 对仍生成原来的流形和冲量。也可保留默认 Bullet，只把需要的对象对通过 `setPairBackend` 指向 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`。
- **合格接触对全 TGS**。用 `mixed=false`，已配置过的世界还需清除之前的 Bullet 逐对覆盖。用 `world.getContactRouting()` 取得路由。离散接触使用选定的 PCM 或非 PCM、原有 PATCH 准备与 TGS。CCD 紧接离散积分，在子步回调之前修正运动。这个设置只选择接触后端，不改变普通关节的后端。
- **三个启用条件**。场景打开 CCD，至少一侧动态对象打开 CCD，形状对允许 `BT_PHYSX_SCENE_DETECT_CCD`。`m_ccdPairFlags` 仅用于内置过滤。设置了 `filterShader` 或 `filterPair` 的应用在其返回的配对位中自行加入 CCD。通常保留 `BT_PHYSX_SCENE_CONTACT_DEFAULT`，只检测时去掉 `BT_PHYSX_SCENE_SOLVE`。`BT_PHYSX_SCENE_DETECT` 单独控制离散检测。
- **结果检查**。调用 `stepSimulation` 后检查世界和 `route.getStatus()`，查看 `getSceneFallbackPairCount()`、`getSceneNarrowPhaseStatistics()` 和 `getSceneCcdContacts()`。没有离散重叠时可以只有 CCD 记录，没有流形。`performDiscreteCollisionDetection()` 独立调用只负责离散检测。记录属于最近一个子步，下次检测前复制所需数据。

## 约束构建 → 后端准备 → 求解

| 层次 | 本轮改动 | 固定源版依据 |
|---|---|---|
| 约束构建 | `Dynamics/btPhysXContactScene.{h,cpp}`、`btPhysXContactRouting.h`、`btPhysXSceneGeometry.h`。复用形状 ID、叶子姿态、碰撞掩码、逐对后端、过滤、材质和事件。首末包围盒联合后按 X 轴筛选候选，覆盖离散宽相没有重叠的高速穿越。触发器和关闭的叶子跳过。 | `PxSceneDesc.h`、`PxRigidBody.h`、`PxFiltering.h`、`ScCCD.cpp` |
| 后端准备 | `PhysXGeometry/btPhysXSceneGeometry.cpp` 对两形状排序，计算形状阈值与相对运动。先按包围盒或网格／高度场估计，再调用 `Gu::SweepShapeShape`。统一法向从槽 1 指到槽 0，回映网格面号。`btPhysXSceneGeometryDisabled.cpp` 提供关闭几何时的接口。 | `PxsCCD.cpp` 的 `computeCCDThreshold`、`sweepEstimateToi`、`sweepFindToi`，以及 `GuCCDSweepPrimitives.cpp`、`GuCCDSweepConvexMesh.cpp` |
| 求解和写回 | `Dynamics/btPhysXSceneCcd.inl` 由 `btPhysXContactScene.cpp` 包含。两个世界在积分后共用最早命中、响应、截断、多次推进和动态对重扫。`btPhysXTgsDynamicsWorld.cpp` 接刚体。`Featherstone/btPhysXArticulationDynamicsWorld.{h,cpp}` 同步树状态、碰撞体和刚体视图。 | `PxsCCDPair::sweepAdvanceToToi`、`PxsRigidBody::advancePrevPoseToToi`、`advanceToToi` |

固定版 CPU TGS 先完成离散求解和积分。扫掠阶段按命中时刻处理线性冲量，不再创建第二套 TGS 法向行。形状原点速度含角速度贡献。法向响应考虑恢复系数、初始穿透偏置、有效逆质量和冲量上限。CCD 摩擦按静摩擦能否消除切向速度切换到动摩擦。刚体不额外施加撞击点力矩。最后一次推进在命中处截断，保留响应速度。允许更多次推进时，根据响应速度重建剩余轨迹，再搜索下一次撞击。

## 参数、修改和事件

| 对象 | 参数或入口 | 含义 |
|---|---|---|
| 场景 | `m_ccdMaxPasses`、`m_disableCcdResweep` | 默认 1 次，至少 1 次。后者默认 false，控制同轮轨迹改变后的动态对重扫。关闭重扫仍允许多轮。 |
| 场景 | `m_ccdThreshold`、`m_ccdMaxSeparation` | 默认 `FLT_MAX` 和 `0.04 * lengthScale`。前者为正数，限制形状阈值之和。后者非负，传入离散接触帧，沿用固定版 TGS 的处理，不用作扫掠半径。 |
| 动态对象 | `setSceneCcdBodySettings`、`getSceneCcdBodySettings` | `m_enableCcd`、`m_enableCcdFriction`、`m_enableCcdMaxContactImpulse` 默认关闭。启用限幅时复用叶子端点 `m_maxContactImpulse`。`m_minAdvanceCoefficient` 默认 0.15，范围 [0,1]，用于初始重叠。 |
| 形状 | `m_speculativeCcd` | 单独开启时扩大离散候选。对象同时开启 sweep 时只保留角向投机膨胀。运动学目标可作对端，不能主动开启 sweep。主动对象不能同时启用 Bullet 运动阈值裁剪。 |
| 修改 | `BT_PHYSX_SCENE_MODIFY` 和 `modifyCcdContact` | 每次传入一个 CCD 接触，可改点、法向、摩擦、恢复系数。显式设置 `m_hasMaxImpulse=true` 后用 `m_maxImpulse` 覆盖上限，0 表示不截断、不施加冲量。过滤和修改阶段禁止重入。 |
| 事件 | `BT_PHYSX_SCENE_NOTIFY_CCD`、`getSceneEvents()`、`onSceneEvents` | 同时订阅 FOUND 和 CCD，首次 CCD 接触的 `m_eventFlags` 含两位，再次命中为 TOUCH_CCD。仅有 CCD 通知位不能在固定版 CPU 建立报告对。分组报告在配置的最后一轮按源版记录零碰前速度，真实值可查 `getSceneCcdContacts()` 和逐叶兼容事件。详见[顺序 14](native-report-timing.md)。`m_ccdContact>=0` 索引本子步的记录，离散事件为 −1。CCD 事件不借用离散流形和帧。订阅 LOST 时在脱离或移除后经原有生命周期报告。 |
| 记录 | `btPhysXCcdContact` | `m_pass` 从 0 开始，`m_fraction` 相对当前扫掠段。另有初始穿透、额外推进、点、面号、撞击位姿、前后线速度、法向和切向冲量、是否响应及是否截断。 |
| 统计 | `m_ccdPasses`、`m_ccdSweeps`、`m_ccdResweeps`、`m_ccdUnsupported` | 分别计入有快速运动的轮次、查询、重扫和被排除的几何或双 link 候选。离散回退计数单独统计。 |

## 支持边界和源版差异

- 直接查询 `btPhysXSceneGeometry::sweepCcd` 返回 false 表示不支持或输入无效。返回 true 时再检查 `m_hit`。球、胶囊、盒、凸包支持互扫，以及对三角网格和高度场的扫掠。SDF 网格用三角面。自定义几何需实现 `btPhysXCustomContactGeometry::sweep`，返回世界坐标点、单位法向、沿相对方向的距离和可选面号。
- 固定版 CPU 扫掠表不处理平面、ConvexCore 或网格／高度场之间的互扫。ConvexCore 可用投机接触。薄壁测试使用有厚度的盒。CPU 选择逻辑跳过两侧均为 Articulation link 的扫掠。其离散接触仍走原路径。
- Bullet 仍负责世界、对象注册、代理、离散宽相、岛、明确选定的 Bullet 对和关节，以及未由 TGS 接管的自由积分。普通 Bullet 自带的 CCD 保持原行为。项目使用本地扫掠候选和按时间排序的串行处理，没有移植 PhysX 整个场景任务图、并行分岛、GPU 或场景查询。多体同时撞击的排序及复杂重扫轨迹未证明与 SDK 逐项等价。
- 单 link 对刚体或静态物体复用项目树的广义质量响应、armature 与广义坐标回写，单轮按整棵树同步。原版低层按参与碰撞的刚体核心处理。本轮实测固定基座滑动关节、动态对端和同世界混合。任意球关节树的旋转插值、同树多 link 同轮撞击及内部极限与撞击同时激活尚无逐帧 SDK 等价结论。
- 事件采用项目结构体和记录索引。原版位标记和压缩接触流没有按字节复刻。原版几何计算为 float。数值对照针对下列场景，不代表全场景逐位相同。

## 验收与复现

独立正式结果目录为 `test/PhysXContact/results/native-sweep-ccd-20261215/validation-5qqjOz/`。原顺序 12 和 Kinova 结果、实验协议保持原样。

| 范围 | 通过数 | 说明 |
|---|---:|---|
| 改动前基线 | 371/371 | 本轮目录 `baseline/pre.xml` |
| CCD 专项 | 93/93 | 63 个项目用例，30 个独立 PhysX 5.6.1 CPU TGS 对照。已含在下列对应组中 |
| Release 双精度 | 1108/1108 | 含普通关节、Articulation、接触、混合与原版对照 |
| Release 单精度 | 848/848 | 项目独立构建及既有对照组。独立 CCD 可执行文件不链接外部 SDK |
| ASan 和 UBSan | 660/660 | 开启泄漏检查。外部 SDK 无 RTTI，SDK 对照驱动沿用关闭 vptr 的选项，项目库保留检查 |
| 关闭原生几何 | 59/59 | 旧入口回归，原生 sweep 不可用 |

`test/PhysXContact/` 的 `ccd_fixture.h` 共享场景，`test_physx_ccd.cpp` 核对几何、过滤、错误、同刚体混合、两种世界和真实 link。`test_physx_ccd_native.cpp` 与 `geometry_native_fixture.h` 创建独立原版场景。`CMakeLists.txt` 注册两组测试。

30 个原版场景每个都对照末位姿中的位置和线速度。位置向量绝对误差上限为 2×10⁻⁴，线速度向量上限为 2×10⁻³。实测最大值分别为 **8.71964×10⁻⁸** 和 **3.01003×10⁻⁶**。步长 1/64 秒，高速球从 x = −1 以 256 前进时首次 TOI 比例 0.1875，单轮停在 −0.25。双壁三轮反弹终点 −0.25，速度 −256。事件对照中原版记录三个 CCD 接触点，项目保留三次命中。修改回调将冲量限制到 11 后两者速度均为 245。

在服务器 `bullet_p` 根目录复验，以下命令复用本轮构建目录。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-sweep-ccd-20261215/double
"$C/cmake" --build "$B" --target Test_PhysXCcd Test_PhysXCcdNative -j6
"$C/ctest" --test-dir "$B" --no-tests=error -R '^PhysXCcd(Native)?_' --output-on-failure
"$B/test/PhysXContact/Test_PhysXCcdNative" event_stream
bash test/PhysXContact/results/native-sweep-ccd-20261215/validation-5qqjOz/reproduce.sh
```

最后一条命令会复跑四组并创建新的 `validation-*` 结果目录。正式证据包包含 `commands.txt`、JUnit、构建日志、`double/ccd-native.log`、`float/ccd-linkage.txt`、`float/ccd-symbols.txt`、`test-summary.json`、`source-after.sha256`、`files.tsv` 和 `step13.patch`。补丁以本轮开始前的服务器工作树为基准。
