# 三板块复核顺序 12 · 外部预计算 SDF 直接导入

2026-12-15，4090 的 `bullet_p`。本项扩展三角网格的几何输入。调用方已有的有符号距离场（SDF）经原版烹制器直接复制，保留原网格、材料、投影偏好和场景路由。原先从三角形生成 SDF 的调用不用改。实验目录与顺序 9、10 分离，未改 Kinova 数据、原版 SDK 或测试门槛。

## 约束构建

在 `src/BulletDynamics/Dynamics/btPhysXSceneGeometry.h` 查看 `btPhysXSdfBuffer`、`btPhysXSdfData` 与 `btPhysXSdfSettings::m_precomputed`。实现位于 `src/BulletDynamics/PhysXGeometry/btPhysXSceneGeometry.cpp` 的 `sdfParameters`、`importSdf` 和 `State::cook`。所有公开入口共用一次校验和一次同步烹制。

### 使用

以下两个代码段分别演示紧密存放的稠密场、带 16 位细网格的稀疏场。坐标和距离在输入三角网格的局部空间，单位与顶点一致。示例与 `test/PhysXContact/sdf_import_fixture.h` 使用同一套尺寸。调用方提供顶点、索引和原生字节序的数据数组。

```cpp
#include "BulletDynamics/Dynamics/btPhysXSceneGeometry.h"

// dense 使用 std::vector<float>，共 16*20*24 个采样。
btPhysXSdfData grid;
grid.m_meshLower = btVector3(-1, -1.25, -1.5);
grid.m_dims[0] = 16;
grid.m_dims[1] = 20;
grid.m_dims[2] = 24;
grid.m_sdf = {dense.data(), dense.size() * sizeof(float)};

btPhysXSdfSettings settings;
settings.m_spacing = btScalar(0.125);
settings.m_precomputed = &grid;
btPhysXSceneGeometry geometry;
if (!geometry.buildSdf(vertices, vertexCount, indices, indexCount, settings))
    return false;
```

使用稀疏场时，保留上述原点、尺寸和间距。将下面的设置放在同一个构建调用之前。

```cpp
settings.m_subgridSize = 4;
settings.m_bitsPerPixel = 16;
grid.m_sdf = {coarse.data(), coarse.size() * sizeof(float)};
grid.m_startSlots = {slots.data(), slots.size() * sizeof(uint32_t)};
grid.m_subgridTextureBlocks[0] = 6;
grid.m_subgridTextureBlocks[1] = 5;
grid.m_subgridTextureBlocks[2] = 4;
grid.m_subgrids = {textureBytes.data(), textureBytes.size()};
grid.m_subgridsMinSdfValue = -1.f;
grid.m_subgridsMaxSdfValue = 2.f;
```

- `buildSdf(bulletMesh, settings)` 接受已有的 Bullet 三角网格形状。缩放后的网格顶点和外部采样必须在同一空间。
- 带逐三角形材料时调用 `buildTriangleMesh(vertices, vertexCount, indices, indexCount, materialIndices, &settings)`，再按 [逐形状合同](shape-pair-lifecycle.md) 设置叶材料表。`indexCount` 是索引数，每个原始三角形给一个材料索引。
- `m_precomputed == nullptr` 保持生成模式。导入模式使用 `m_spacing`、`m_subgridSize`、`m_bitsPerPixel` 和 `m_preferProjection`。构建线程数、窄带、自动或指定生成边界仅用于生成模式。声明导入后缺采样或校验不通过会返回 `false`，不会重采样或替换已持有的资源。
- `settings` 借用描述符，描述符借用三个缓冲区。调用返回后资源独立持有 SDK 网格，调用方可立即释放数据。再次使用同一份设置时要更新指针，或清空 `m_precomputed` 回到生成模式。复制几何句柄共享原资源。替换已绑定的叶时需要重新调用 `setSceneShapeSettings`。

### 缓冲区合同

三个视图均为 `{首字节指针, 可读字节数, 字节步幅}`。每个视图只描述本数组，步幅省略或为 0 时取元素宽度。对 N 个宽度为 W 的元素，有效步幅 L 至少为 W，可读字节数在 `(N-1)*L+W` 与 `N*L` 之间。允许首地址未对齐，末元素可省尾部填充。未使用的视图保持默认空值。数据的实际可读性和存活期由调用方保证。

| 内容 | 尺寸与编码 |
|---|---|
| 坐标 | X 最快，线性下标为 `x + nx*(y + ny*z)`。步长 h 为正。双精度工程也传 32 位 float 采样，坐标和 h 转到原版单精度后校验。 |
| 稠密 | s 即 `m_subgridSize` 为 0。D 即 `m_dims` 表示采样点数，每轴至少 2。主数组长 `Dx*Dy*Dz`，采样坐标为 `lower + (i+0.5)*h`。不传纹理和槽表。 |
| 稀疏背景 | s 为正。D 表示细网格单元数，各轴为 s 的正整数倍。令 `C=D/s`，背景长 `(Cx+1)*(Cy+1)*(Cz+1)`，节点坐标为 `lower + i*s*h`。示例为 210 个 float。 |
| 槽表 | 每个粗单元一个 uint32，示例共 120 个。值为 `x \| (y<<10) \| (z<<20)`，三轴是纹理内块坐标，各占 10 位。最高两位保留。`UINT32_MAX` 选择背景插值。全部为该值时可令三个纹理块数为 0，纹理视图为空。 |
| 纹理 | `m_subgridTextureBlocks` 是三轴块数 B，每轴最多 1024。纹理各轴长 `B*(s+1)`，块内含两侧边界节点。块坐标乘以 `s+1` 加块内节点坐标得到纹理坐标。按整个三维纹理的 X、Y、Z 步幅寻址。示例为 30×25×20 个像素，即 30,000 字节。 |
| 像素 | 8 位和 16 位是无符号归一化整数，按 `min + q*(max-min)/(2^bits-1)` 还原。32 位为原生 float 距离。`m_subgrids` 的元素始终是单个字节，步幅也作用于每个字节。 |

## 后端准备

固定参考为相邻 `PhysX/physx` 5.6.1，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

| 原版位置 | 本次落实的语义 |
|---|---|
| `include/cooking/PxSDFDesc.h:75–138`、`source/geomutils/src/cooking/GuCookingSDF.cpp:405–416` | 设置 `sdf.data` 后原版直接使用采样。仍用 `PxCreateTriangleMesh` 构建三角形资源和加速结构。 |
| `GuSDF.cpp:68–122`、`cooking/GuCookingTriangleMesh.cpp:912–963` | 分配尺寸由网格描述决定。稠密复制按尺寸，稀疏三段按各自 count 复制。适配层从维度推导 count，先检查乘法、字节长度、步幅、数值、量化区间和所有槽坐标，原版再按步幅复制。 |
| `contact/GuCollisionSDF.h:79–120,190–285` | 沿用 SDK 的稠密半格位置、粗细网格选择、三线性插值和梯度。为匹配 CPU 插值，本接口会拒绝任一轴只有一个采样点的稠密数据，尽管描述符本身只要求非零。 |
| `contact/GuContactMeshMesh.cpp:211–283` | 投影和接触约简保持原逻辑。网格对网格没有可用原始三角面号，保留未知值。球对网格有面号时仍走烹制重排表还原原始面号和材料。 |

关闭 `BUILD_PHYSX_SCENE_GEOMETRY` 时，沿用原有禁用实现，构建返回 `false`。直接导入要求三角网格及匹配的有符号场。调用方负责空间覆盖、符号、单位和表面一致性。此接口不解析磁盘文件格式，不支持独立无网格体素形状，也不接管 GPU 数据。原版网格烹制可能清理三角形并计算质量属性，调用方应提供物理上有效的网格与采样。

## 求解与双路径

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 共用原有路由。先添加对象或登记 link 并设置碰撞代理，再启用场景构建、绑定到相应叶。下例在启用全 TGS 后，可选择为另一对指定 Bullet。

```cpp
auto& route = world.getContactRouting();
if (!route.setSceneContactGeneration(true).isOk() ||
    !route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk())
    return false;
btPhysXContactSceneShapeSettings cfg;
if (!route.getSceneShapeSettings(body, 0, cfg).isOk()) return false;
cfg.m_geometry = geometry;
if (!route.setSceneShapeSettings(body, 0, cfg).isOk()) return false;
if (mixed && !route.setPairBackend(body, floor, BT_CONSTRAINT_BACKEND_BULLET).isOk())
    return false;
```

全 TGS 指合格对走现有原生场景接触、法向与摩擦准备和 TGS 求解。混合时指定的 Bullet 对使用代理形状。步后检查路由状态、`getSceneFallbackPairCount()`、接触帧和冲量。动态三角网格需要 SDF，网格对网格至少一侧需要 SDF。Bullet 继续提供世界、代理、岛、默认宽相及显式选择的 Bullet 约束和接触。导入没有引入新的行类型、迭代规则或通用 SDF 查询接口。原有 [CPU 场景策略](native-cpu-policy.md)、[非 PCM 分派](native-contact-legacy.md) 和 [CCD 支持表](native-sweep-ccd.md) 不变。

## 专项验收

`test/PhysXContact/CMakeLists.txt` 注册独立用例。测试代码在同目录的 `sdf_import_fixture.h`、`geometry_fixture.h`、`geometry_native_fixture.h`、`test_physx_geometry.cpp` 和 `test_physx_geometry_native.cpp`。稠密、8／16／32 位稀疏和仅背景五组数据均来自解析立方体距离函数，固定网格，使用 16×20×24 的非等长尺寸。稀疏块在纹理中交换 X 和 Z 排列。原版对照单独填充 `PxSDFDesc`，直接调用 SDK 烹制，并比对原版 `getSDF()` 的主数组。

| 项目 | 实测 |
|---|---|
| 证明直接读取 | 仅改变采样，双精度下最深分离距离从 −0.0443749 到 −0.075625。16 位稀疏场固定背景，仅改纹理，得到 −0.0443762 和 −0.0756182。各格式的带填充、非对齐输入和 Bullet 网格入口均与紧密输入一致。 |
| 错误处理与寿命 | 各完整配置内 157 次非法输入均被拒绝。覆盖长度与乘法溢出、步幅、非有限值、无效体素尺寸、槽坐标、纹理格式与数量。覆盖释放原数组、复制句柄和运行中重新绑定。失败保留资源与配对，成功替换时旧对退出、新对建立。 |
| 材料及双路径 | 球对导入网格还原原面 10、11，速度分别为 1.5、0.5。刚体世界、树世界和真实 link 均跑混合与全 TGS。另验同一动态体与静态网格做 SDF 响应、同时与地面走 Bullet 代理响应。相关场景检查零意外回退。 |
| 5 项原版离散几何对照 | 60 次查询含交换端点和分离姿态，共 1,150 个接触点。位置、法向与分离距离最大差 0。 |
| 15 项原版 CPU TGS 场景 | 每种输入各跑 PCM、非 PCM、非 PCM 关局部缓存。每项 4 帧，步长 1/64 秒，迭代 4+1。对照位置、线速度、角速度，门槛均为 2e−5。双精度最大向量差依次为 1.99728e−7、6.27868e−7、5.66335e−7，单精度为 1.78814e−7、1.6392e−7、5.22232e−7。 |

上述原版数值对照针对独立的原版 CPU 几何和全 TGS 小场景。混合场景按实际分派、冲量和速度验收。它们包含 Bullet 求解，不能据此宣称整条轨迹等于原版。

## 回归与复现

以 4090 改前工作区为准，HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`，含之前阶段的未提交改动。先用顺序 9、10 的双精度构建复跑所选 1,738 项，全部通过。随后新建独立构建和结果目录。

| 配置 | 通过 / 执行 | 本次新增 |
|---|---:|---:|
| 双精度 Release | 1,968 / 1,968 | 65 项项目 + 20 项 SDK |
| 单精度 Release | 1,722 / 1,722 | 65 项项目 + 20 项 SDK |
| 双精度 Debug，ASan／UBSan | 1,563 / 1,563 | 65 项项目 + 20 项 SDK |
| 关闭原生几何和 SDK 对照 | 169 / 169 | 5 项禁用验证 |

沿用项目对无 RTTI 预编译 SDK 的 vptr 检查例外。各配置用例有重合。独立三路回归仍使用原有 33 个场景，混合、全 TGS 和原版每路 3,200 帧。单精度和双精度均无超限，66 份 CSV 的 SHA-256 与顺序 9、10 一致，198 次累计冲量复算均通过。该回归负责检查旧场景，外部采样另由上面的专项验证。

在 4090 的 `bullet_p` 根目录运行以下命令。复现脚本使用本次的构建路径，每次以 `mktemp` 新建结果目录，读取同级 `baseline/` 作为上轮对照。保留历史结果。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-import-sdf-20261215
D=test/PhysXArticulationState/results/native-import-sdf-20261215/validation-xqWFJX
"$C/cmake" --build "$B/double" --target Test_PhysXGeometry Test_PhysXGeometryNative -j12
"$C/ctest" --test-dir "$B/double" --no-tests=error -R '^PhysXGeometry(Native)?_import_' --output-on-failure
bash "$D/reproduce.sh"
```

- 正式结果在 `$D`，其中 `test-summary.json` 汇总各配置，`new-tests.tsv` 保存专项输出，`diagnostics/new-only.log` 为独立重跑。各配置的 `commands.txt`、日志与 JUnit XML 记录实际命令和测试明细。
- `double/traces/` 与 `float/traces/` 保存轨迹，`impulse-audit.log` 记录独立复算。改前状态和上轮轨迹在 `$D/../baseline/`。
- `modified-files.tsv` 为本轮文件清单及前后哈希，`step12.patch` 基于改前工作区。旧闭环逆动力学接口属于复核顺序 11，扩展整体验收属于复核顺序 13，两项仍单列待办。
