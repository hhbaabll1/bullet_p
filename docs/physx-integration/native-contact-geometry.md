# 顺序 11 · 原生 CPU 离散接触几何

> 2026-12-15 更新见[三板块复核顺序 12](native-import-sdf.md)。保留 `buildSdf` 生成模式，设置 `btPhysXSdfSettings::m_precomputed` 可直接提供外部稠密或稀疏数据。两个入口共用网格烹制、逐叶材料与求解。

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

> 2026-12-15 更新。原生 CPU 场景现支持 PCM 与非 PCM 两种狭相。创建选项、局部缓存失效及独立 SDK 对照见[缺项顺序 12](native-contact-legacy.md)。下文保留原阶段记录。

2026-12-14，4090 服务器 `bullet_p`。固定 PhysX 5.6.1，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。本轮接入专用高度场、六种 ConvexCore、Custom 和带 SDF 的三角网格。沿用 [顺序 10 的形状和接触对合同](shape-pair-lifecycle.md) 和 [接触双路径验收](contact-dual-acceptance-phase9.md)。旧场景和 Kinova 实验保持原协议。更改了 C++ 形状设置和回调数据的布局，请同步重新编译库和调用方。

## 使用

开启 `BUILD_PHYSX_SCENE_GEOMETRY=ON`。对外包含 `BulletDynamics/Dynamics/btPhysXSceneGeometry.h` 和已有的世界头文件。两个世界分别是 `btPhysXTgsDynamicsWorld`、`btPhysXArticulationDynamicsWorld`。先注册刚体或设置 link 的碰撞形状，再在步间调用。下面代码可以放在返回 bool 的函数中，`body` 为已注册对象的引用。使用 link 时传 `*world.getLinkCollider(tree,index)`。

```cpp
auto& route = world.getContactRouting();
if (!route.setSceneContactGeneration(true).isOk()) return false;
if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;

btPhysXContactSceneShapeSettings cfg;
if (!route.getSceneShapeSettings(body, 0, cfg).isOk()) return false;
btPhysXConvexCore cylinder(btPhysXConvexCore::Cylinder,
                          btVector3(.8, .3, 0), btScalar(.1));
if (!cfg.m_geometry.buildConvexCore(cylinder)) return false;
cfg.m_geometryPose.setIdentity();
if (!route.setSceneShapeSettings(body, 0, cfg).isOk()) return false;

// Optional mixed path. Leave this out for TGS on every eligible pair.
if (mixed && !route.setPairBackend(body, other, BT_CONSTRAINT_BACKEND_BULLET).isOk())
    return false;
world.stepSimulation(btScalar(1) / 64, 0);
return route.getStatus().isOk() && route.getSceneFallbackPairCount() == 0;
```

- `true` 开启 PATCH 摩擦。全 TGS 路径需将所有待求解接触选为 TGS，取消已有的 Bullet 逐对覆盖，关节仍使用相应的 TGS 注册接口。混合路径可以让同一刚体与不同对象分别走两个后端。后端按对象对选择，原生几何按叶选择。显式选 Bullet 的对使用原本的 Bullet 形状和求解器，不算回退。
- 路由状态和回退数用于查错。验收还要检查实际流形的 `getSceneContactFrame`、`getNormalImpulses`、`getPreparedNormalRowCount` 以及速度响应。Bullet 岛标记中的点数受 `MANIFOLD_CACHE_SIZE` 限制，完整输入和冲量在接触帧及结果数组。触发器、孔洞及被过滤的对没有响应行。
- 普通叶索引为 0。复合形状按深度优先展开。局部姿态按对象世界变换、叶变换、`m_geometryPose` 依次相乘。几何为空时继续用旧转换，已有 Bullet 地形仍按三角网格烹制。原生高度场需要显式选择，避免改变旧场景的坐标、对角线及材料。
- 几何对象按值复制，共享已构建的资源。构建失败保留旧资源。烹制完成后无需保留输入数组。更新高度、网格或自定义参数时构建新资源并重新绑定。更换资源使旧形状 ID、PCM 与摩擦缓存失效，按订阅产生旧对丢失和新对建立。只改局部姿态沿用形状身份。清空 `cfg.m_geometry` 后写回可保留叶级其他设置，`clearSceneShapeSettings(body,0)` 则恢复整组继承。

## 约束构建

入口在 `src/BulletDynamics/Dynamics/btPhysXSceneGeometry.h`，实现在 `src/BulletDynamics/PhysXGeometry/btPhysXSceneGeometry.cpp`。SDK 对象和头文件留在私有构建目标中。

| 入口 | 参数与行为 | 源版参照 |
|---|---|---|
| `buildConvexCore` | Point、Segment、Box、Ellipsoid、Cylinder、Cone。尺寸分别为无、X 轴长度、三边全长、三轴半径、X 轴高度与半径、X 轴高度与半径。独立 margin 按 SDK 校验。 | `PxConvexCoreGeometry.h`、`GuContactConvexCore*.cpp` |
| `buildHeightField` | S16_TM 格式。至少 2×2，样本下标为行号乘列数加列号。原点在第一个样本，行沿 X、列沿 Z、高度沿 Y，三轴缩放独立。支持高度、三角剖分位、每格两面材料索引、孔洞 127、边界边开关及凸边阈值。 | `PxHeightFieldDesc.h`、`PxHeightFieldSample.h`、`GuPCMContact*HeightField.cpp` |
| `buildTriangleMesh`、`buildSdf` | 传顶点、顶点数、三角形索引、索引总数。SDF 也可由 Bullet 三角网格生成。设置正的网格间距、子网格边长、8/16/32 位精度、窄带、可选边界、构建线程数及投影偏好。子网格边长 0 为稠密，正值为稀疏，`getSdfDimensions` 查询构建结果。 | `PxSDFDesc.h`、`PxTriangleMeshDesc.h`、`GuContactMeshMesh.cpp`、`GuContactPlaneMesh.cpp` |
| `buildCustom` | 传入共享持有的 `btPhysXCustomContactGeometry`。实现局部包围盒、接触生成和 overlap，可选 PCM 失效距离。自定义回调必须自行实现所需的配对算法。 | `PxCustomGeometry.h`、`GuContactCustom*.cpp`、`GuOverlapTests.cpp` |

下面三种写法分别替换示例中的几何构建步骤。高度场应赋给静态或运动学端点。

```cpp
btPhysXHeightFieldDesc h;
h.m_rows = 4;
h.m_columns = 5;
h.m_samples.resize(20);
h.m_rowScale = btScalar(.8);
h.m_columnScale = btScalar(.6);
h.m_heightScale = btScalar(.025);
h.m_materials.resize(2);
h.m_materials[1].m_values.m_restitution = btScalar(.4);
h.m_samples[6] = btPhysXHeightFieldSample(2, 1, btPhysXHeightFieldSample::Hole, true);
if (!cfg.m_geometry.buildHeightField(h)) return false;
```

```cpp
btPhysXSdfSettings s;
s.m_spacing = btScalar(.1);
s.m_subgridSize = 4;
s.m_bitsPerPixel = 16;
if (!cfg.m_geometry.buildSdf(vertices, vertexCount, indices, indexCount, s)) return false;
```

```cpp
// CustomBall is the reference implementation in test/PhysXContact/geometry_fixture.h.
auto ball = std::make_shared<CustomBall>();
ball->persistent = true;
if (!cfg.m_geometry.buildCustom(ball)) return false;
```

自定义接触回调收到自身与对方的世界变换、对方几何、接触距离、网格余量及长度尺度。用 `out.add(worldPoint,unitNormal,separation,otherFace)` 提交点，法线由对方指向自身，缺省面号为 -1。有点返回 true，无点返回 false。非有限数、非法法线、超过 256 点或返回值与点数冲突会使本次生成失败。回调与几何可以被多个形状共享，应用需保证回调状态符合并发使用要求。

## 后端准备

- 两个世界共用 `Dynamics/btPhysXContactScene.cpp`。宽相保留 Bullet 代理包围盒，再涵盖启用的原生几何包围盒、接触偏移和已有的投机距离。几何可以超出或偏离代理。对象对进入 TGS 后，按叶生成形状 ID、过滤数据和源版缓存，原生类型由 `m_geometryType` 报告，Custom 另有 `BT_PHYSX_SCENE_CUSTOM`。事件中的形状指针仍指 Bullet 代理。
- 复用项目内置的 `PxCreateHeightField`、`PxCreateTriangleMesh`、`PxGenerateContacts` 和 `PxGeometryQuery::overlap`。响应表和触发器表分别看 `PxcContactMethodImpl.cpp`、`GuOverlapTests.cpp`，网格过滤看 `ScFiltering.cpp`。显式选择原生几何的对象对若包含无法处理的重叠叶对，会返回不支持，阻止整个对象对误用 Bullet 代理产生响应。原有未显式设置几何的兼容回退规则保留。
- 异类由源版按几何类型分派。同类型显式几何参考 `ScNPhaseCore.cpp::shouldSwapBodies`，动态体在静态体前，活动 link 在普通动态体前。相同类别用 Bullet 代理 ID 代替 SDK actor ID。该顺序影响 SDF 选点。返回后将法线与两侧面号还原到路由端点顺序，保持外部报告和冲量槽位不变。
- 原生高度场使用 SDK 三角面索引。材料索引 127 表示孔洞。空材料表的索引 0 继承叶材料。提供面号时按高度场材料表取样，再调用已有 `sampleMaterial`、材料合并和接触修改。对象对直接指定合并材料时沿用该覆盖。普通网格根据烹制重排表映射回原始面和子部件。SDK 未返回面号的接触保留未知值，尤其是 ConvexCore 与高度场／网格以及 SDF 网格对，不推断逐面材料。
- 原生高度场、平面与不带 SDF 的显式网格响应只接受静态或运动学端点。高度场和网格不能自身作为 Trigger。网格对网格响应至少一侧带 SDF。平面对网格有响应内核，缺少重叠查询。ConvexCore 与 Custom 可以自定义触发器重叠，缺少直接响应内核。平面对平面以及高度场对平面、高度场、三角网格均无直接响应内核。

## 求解与边界

接触构建后复用 `btBuildPhysXContactFrame`、既有刚体和 Articulation 扩展接触准备与 TGS 子步、PATCH 摩擦、冲量写回和事件。没有按形状增加求解器。几何部分沿用源版单精度，Bullet 可选单精度或双精度。应用负责给出匹配的质量和惯量、注册形状与后端，恢复场景时重新绑定资源。普通程序不需要外部 SDK。关闭场景几何时构建入口返回失败，已有 Bullet 和固定输入求解仍可用。

Bullet 仍承载世界、宽相、岛、代理、显式选择的 Bullet 接触及约束。形状覆盖只作用于离散原生场景接触和触发器。Bullet 查询仍看到代理。自定义几何仅移植接触相关回调，未提供完整 SDK 类型、质量计算、可视化、射线或 sweep 查询。本阶段的 SDF 从网格生成。外部体素导入后来在[三板块复核顺序 12](native-import-sdf.md)中补齐。未接入 PhysX 多次 sweep CCD、GPU、完整 SIMD 批处理或完整 PxScene。固定源版接触内核不覆盖所有几何组合。

本轮修正了内置副本 `PhysXGeometry/upstream/physx/source/geomutils/include/GuConvexSupport.h`。ConvexCore 与高度场接触时，含指针的 PointsCore 需要自然对齐。对内部缓冲区加 `alignas(ConvexCore::PointsCore)` 后，原来报错的两个 link 高度场用例通过 ASan 和 UBSan。独立 SDK 源码与库未改。

## 验收与复现

新增 `test/PhysXContact/test_physx_geometry.cpp`、`test_physx_geometry_native.cpp` 和 `geometry_fixture.h`。与已有场景测试共享 `contact_scene_fixture.h` 中的分配器和记录器。几何专项在双精度配置 **103/103**。

| 验收 | 结果 |
|---|---|
| 两个世界、混合与全 TGS | 15 个场景 × 2 个世界 × 2 种路径。包含共享刚体双墙测试，同一刚体在两种几何下分别产生深度 0.07 和 0.02 的接触，两个法向均有冲量。 |
| 真实 link 及资源 | 4 类场景 × 2 种路径验证 link 速度与冲量。另有 10 项数据、边界、触发器、缓存和替换测试。共 78 项项目用例。 |
| 独立 SDK 几何 | 19 组 × 2 种端点顺序 × 6 个姿态，共 228 次查询、880 个接触点。数量及适用的高度场面号一致。世界点、法线、分离距离的最大差值为 0。附加比较 Custom 回调次数。 |
| 独立 SDK CPU TGS | 6 个无重力、无摩擦的刚体场景，每个 4 帧，步长 1/64 秒，迭代 4+1。覆盖圆柱核心、高度场、自定义球、SDF 对平面、两侧 SDF 和单侧 SDF。位置、线速度、角速度的最大向量差分别为 1.61e-7、5.08e-7、1.37e-6 以内，判据均为 2e-5。 |
| 回归 | 双精度 826/826，单精度 630/630，ASan＋UBSan 含泄漏检查 378/378，关闭场景几何 59/59。各配置按 CTest 名去重。覆盖选定的普通关节、树、接触和公共支撑测试，各配置的范围不同。 |

这些结果限于本次测试矩阵。独立场景对照使用刚体。link 测试在项目世界核对扩展响应和两种后端。SDK 对照程序用 `BUILD_PHYSX_CONTACT_ORACLE=ON` 并显式链接固定版 SDK，另检查独立构建的单精度几何程序的外部依赖。

4090 项目根目录为 `/home/ai/wangky/physics/bullet_p`。正式结果在 `test/PhysXContact/results/native-contact-geometry-20261214/validation-zpwvYo/`。目录内含逐配置命令、日志与 JUnit、`double/geometry-native.log`、`test-summary.json`、`source-after.sha256`、`files.tsv`、`step11.patch` 和 `reproduce.sh`。补丁相对于本轮开始前的服务器工作树。旧日志和基线保留。下面前两条构建和测试命令用于已配置的双精度目录，末条命令从固定 SDK 配置起重跑四组，在独立目录输出。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-contact-geometry-20261214/double
"$C/cmake" --build "$B" --target Test_PhysXGeometry Test_PhysXGeometryNative -j6
"$C/ctest" --test-dir "$B" -R '^PhysXGeometry(Native)?_' --no-tests=error --output-on-failure -j6
bash test/PhysXContact/results/native-contact-geometry-20261214/validation-zpwvYo/reproduce.sh
```
