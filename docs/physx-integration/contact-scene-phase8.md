# 接触实施顺序 8 · 从场景打通原生接触构建

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

> 2026-12-15 更新。原生 CPU 场景现支持 PCM 与非 PCM 两种狭相。创建选项、局部缓存失效及独立 SDK 对照见[缺项顺序 12](native-contact-legacy.md)。下文保留原阶段记录。

> 2026-12-14 更新。逐叶设置和过滤见[缺项顺序 10](shape-pair-lifecycle.md)，原生高度场、ConvexCore、Custom、SDF 网格与双路径验收见[缺项顺序 11](native-contact-geometry.md)。下文保留原阶段的验收记录。

2026-12-14 更新。本文记录原阶段的协议与结果。后续新增的逐叶设置、接触对重过滤、删除标记和事件时序见 [缺项顺序 10](shape-pair-lifecycle.md)。

4090 上的两个运行世界可以从已注册的刚体和 Articulation link 形状直接生成 PhysX CPU 接触点。场景功能在运行时按世界开启。默认后端和逐对象对覆盖仍决定走 Bullet 还是 TGS。PhysX 基准为 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [源版](https://github.com/NVIDIA-Omniverse/PhysX/tree/7845321d31fa3619917ebe127ab5e08e73de0bdb) · [验收报告](../../test/PhysXContact/results/contact-scene-phase8-20261203-v2/report.md)

## 构建、后端准备和求解

| 层次 | 实现和入口 |
|---|---|
| 约束构建 | [btPhysXContactScene.cpp](../../src/BulletDynamics/Dynamics/btPhysXContactScene.cpp) 扩张 Bullet 候选 AABB，按后端和场景标志分流。每个实际叶形状对使用 [btPhysXSceneGeometry.cpp](../../src/BulletDynamics/PhysXGeometry/btPhysXSceneGeometry.cpp) 与 [btPhysXGeometryPcm.cpp](../../src/BulletDynamics/PhysXGeometry/btPhysXGeometryPcm.cpp) 的源版 CPU 几何分派、PCM 和接触距离。材料抽样和逐点修改完成后交给公共帧。 |
| 后端准备 | [btPhysXContactInput.cpp](../../src/BulletDynamics/ConstraintSolver/btPhysXContactInput.cpp) 接收完整点流，保留顺序、帧、材料、冲量上限、质量与惯量缩放及形状身份。 [btPhysXContactRouting.cpp](../../src/BulletDynamics/Dynamics/btPhysXContactRouting.cpp) 将同一帧交给既有刚体或 Articulation 扩展块。Bullet 的最多四点标记使接触参与岛调度，求解行数取自完整帧。 |
| 求解与反馈 | 硬法向、两种柔顺法向、PATCH 切向及扭转共用顺序 2–7 的 TGS 块和子步时钟。混用时与 Bullet 行逐轮交换速度。全流法向冲量经 `getNormalImpulses` 按原始点序索引读取，PATCH 和扭转沿用既有反馈 API。可见标记回写最多四个保留点的法向冲量。 |

源版用两端接触距离之和生成狭相点，用两端静止偏移之和作为求解目标。接触距离在狭相之前进入候选和 PCM，允许几何表面尚未相交时生成正间隙接触。刚体或迁入 link 的 `m_speculativeCcd` 还可把当前线速度、角速度与源版世界 AABB 半对角线长度用于该子步的距离扩张。接触帧保留形状原始偏移及额外扩张量。 [PhysX 接触与 CCD 文档](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/AdvancedCollisionDetection.html) · [ScCCD.cpp](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/simulationcontroller/src/ScCCD.cpp#L64)

支持球、盒、胶囊、平面、凸包、三角网格和缩放三角网格。复合形状按叶子拆分，每个叶对有独立身份与 PCM。Bullet 高度场保留原三角形拓扑后走 PhysX 网格路径。凸包使用 Bullet 的缩放顶点作 PhysX cooking 输入，Bullet 凸包专用 margin 未加进几何。胶囊和面法线方向通过局部位姿转换。网格材料回调拿到 cooking 之前的原 Bullet part 与三角形索引。

## 两种用法

运行世界使用 `btPhysXTgsDynamicsWorld` 或 `btPhysXArticulationDynamicsWorld`，Articulation 碰撞体用 `setLinkCollisionShape` 登记，再用 `getLinkCollider` 取对象。添加对象后可为每个对象设置 `btPhysXContactSceneShapeSettings`。形状参数、默认后端和回调在步间配置，并检查设置函数返回的状态。

```cpp
auto& contacts = world.getContactRouting();
contacts.setSceneContactGeneration(true);

// 混合。只把 bodyA 和 bodyB 这一对交给 PhysX CPU PCM 与 PATCH TGS。
contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET);
btPhysXContactPairSettings pair;
pair.m_enablePatchFriction = true;
contacts.setPairBackend(bodyA, bodyB, BT_CONSTRAINT_BACKEND_PHYSX_TGS, pair);
```

```cpp
auto& contacts = world.getContactRouting();
contacts.setSceneContactGeneration(true);
contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true);
// 已配置的逐对覆盖仍有效。按需用 clearPairBackend 清除。
world.stepSimulation(dt, 0);
// 检查 getStatus() 和 getSceneFallbackPairCount()。
```

`btPhysXContactSceneParameters` 按场景长度和速度给出默认偏移、mesh margin 与 solver 参数。显式配置的对象使用形状端点偏移、扭转半径、冲量与去穿透上限。形状设置适用于所属对象的每片叶子。载入面材料时可按叶子和 part/face 返回单独的源参数，使用公共 PhysX combine 规则。没有显式配置的对象从 Bullet 的摩擦和回弹字段取单形状值，再用 PhysX 默认平均模式组合。逐对设置可覆盖有效材料、目标速度、局部逆质量／逆惯量乘数、solver 参数及 PATCH 开关。

`btPhysXContactSceneCallbacks` 提供逐叶对的检测、求解、报告和修改标志。场景同时应用 Bullet broadphase mask、显式碰撞禁用与 Articulation 自碰撞关系。Trigger 使用几何 overlap，报告进入与离开。遇到未支持的 Trigger 几何对，路由返回 `BT_CONSTRAINT_UNSUPPORTED` 并抑制接触响应。普通接触可订阅进入、持续和离开。修改回调可设置位置、法线、分离、材料、目标速度、逐点冲量上限及两端质量／惯量缩放。用 `ignore(i)` 忽略第 i 点。回调由调用线程执行，调用期间不要修改世界。事件、帧及反馈是短期视图，下一次检测、子步或删除对象前读取。修改网格顶点或复合拓扑后调用 `invalidateSceneGeometry`。

## 源版差异和保留的 Bullet 部分

- Bullet 负责世界、宽相、掩码、岛、睡眠、未选接触对和 Bullet 约束。选中且受支持的原生离散接触对跳过 Bullet 狭相，使用源版 CPU PCM 分派和迁入的标量 TGS。
- 启用 Bullet sweep CCD 的端点、不支持的响应、几何或 cooking 失败仍使用 Bullet 接触，可以从 `getSceneFallbackPairCount()` 识别。PhysX 多次 sweep CCD、原生高度场专用 narrowphase、ConvexCore、自定义几何、GPU、源版 SIMD 求解块及完整的 `PxScene` filter shader / 报告调度尚未接入。
- 场景通知按检测批次可轮询。移除对象时清掉相关视图与缓存。源版的删除对象事件标志和异步回调调度留在后续范围。
- PhysX geometry 和 PCM 使用源版单精度。在 Bullet double 构建中，公共帧和求解以 `btScalar` 运算。独立 SDK 仅用于对照测试。 [编译模块与授权](../../src/BulletDynamics/PhysXGeometry/README.md)
- 内置网格引用计数补丁修正源版向下转换。原有存储位置、原子增减和释放时机保持一致。 [实现说明](../../src/BulletDynamics/PhysXGeometry/README.md)

## 复跑

```bash
cd /home/ai/wangky/physics/bullet_p
cmake -S . -B build/contact-scene-recheck \
  -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON \
  -DBUILD_PHYSX_SCENE_GEOMETRY=ON -DBUILD_UNIT_TESTS=ON \
  -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
  -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF
cmake --build build/contact-scene-recheck --target Test_PhysXContactScene -j6
ctest --test-dir build/contact-scene-recheck -R '^PhysXContactScene_' --output-on-failure
```

SDK PCM 对照需要配置 `BUILD_PHYSX_CONTACT_ORACLE=ON` 和 `PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX`，构建 `Test_PhysXContactSceneNative` 后运行 `ctest -R '^PhysXContactSceneNative_'`。验收目录含完整命令、日志、JUnit 和源代码摘要。 [验收记录](../../test/PhysXContact/results/contact-scene-phase8-20261203-v2/report.md)
