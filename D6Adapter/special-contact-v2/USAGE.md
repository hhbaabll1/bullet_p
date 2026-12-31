# D6S V2 特殊接触使用方法

## 独立包

目标为 Linux x86_64，沿用顺序 13 的宿主和 C++ ABI。解压后保留 sdk/tree/install 与 sdk/deps 的相对位置。执行下列命令验证，不依赖 D6、bullet_p 源码或服务器绝对路径。需要 CMake 3.21+、C/C++17 编译工具链和兼容的运行库。

```bash
mkdir d6s && cd d6s
tar -xzf ../D6S-Linux-x86_64.tar.gz
bash replay.sh
```

生成独立 verification.* 目录，里面的 results 保存 24 个测试的输出。再次执行会生成新目录。tests/fixtures/loaded.cpp 是关闭选项的原始场景，tests/CMakeLists.txt 仅替换它的 step 调用并加入诊断断言，生成 enabled.cpp。tests/scene.hpp 和 tests/angular.cpp 演示如何建立场景、传入选项和读取反馈。tests/gyro.cpp 演示不同速度准备策略。

## 在使用 D6X 的程序中接入

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/absolute/path/to/sdk/tree/install
```

```cmake
find_package(D6Construction 2 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE D6B::Host_double)
```

单精度链接 D6B::Host_float。整个进程使用同一套配套的静态库，清理旧程序的链接缓存后重链。不要同时链接两份 libBulletDynamics.a。运行时 api.open 指向本包 sdk/tree/install/lib/libD6Build.so.2。仅替换动态库无法启用这些选项。

方式二把外部 D6 的 backend 设为 D6X_TGS，接触对选 BT_CONSTRAINT_BACKEND_PHYSX_TGS 并开启 PATCH。方式三 B 在同一世界另加 d6::addBulletPGS 建立的原生约束。两种方式均使用下述入口。已有 h、world、body、floor 和 tick 由原 D6X 流程获得，tick.dt 是每个物理子步的时长。场景材料示例见 tests/fixtures/tgs_settings.hpp 中的 migrated::patch。

```cpp
#include <d6s/host.h>
// h is D6XHostV2. world is the bound D6XHandle.
body.setFriction(.5f);
floor.setFriction(1);
body.setRollingFriction(.25f);
body.setSpinningFriction(.125f);
floor.setAnisotropicFriction(btVector3(2,1,.5f),
    btCollisionObject::CF_ANISOTROPIC_FRICTION |
    btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
body.setFlags(body.getFlags() | BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY);
D6SReportV2 report{};
const auto rc = d6s_step(&h, world, &tick, sizeof tick,
    D6S_SLIDE | D6S_TORSION | D6S_ROLLING | D6S_GYRO | D6S_COLD,
    &report, sizeof report);
// Check rc, report.reason, TGS/contact status and actual pair routing.
```

| 参数 | 语义 |
| --- | --- |
| D6S_SLIDE | 允许切向各向异性。由接触对两端局部材料和姿态确定变换。三个系数都要正且有限。 |
| D6S_TORSION | 读取 Bullet 的 rolling、spinning 和 friction。合成 rolling 大于零才创建自旋与候选滚动行。原有 PhysX PATCH 的半径扭转摩擦仍单独生效。 |
| D6S_ROLLING | 额外允许各向异性滚动，必须和 D6S_TORSION 同开。滚动单独启用时允许零分量。 |
| D6S_GYRO | 按刚体标志使用显式、隐式世界或隐式刚体增量。刚体可能默认启用了隐式刚体标志。只需要单一模式时，先清除已有的三种陀螺位再设置目标位，其他标志照旧。 |
| D6S_COLD | 每次准备跳过上一帧的 PATCH 锚点输入，仍生成新锚点。此位不清除关节缓存，不切换到 TwoPhasePGS。 |
| D6S_ALL | 上述五位。材料和刚体标志仍由用户设置。 |

两个各向异性模式共享同一系数向量，setAnisotropicFriction 会替换旧掩码。若同时需要两个模式，在同一次调用中按位或。各向异性与非零传送带目标并用会被拒绝。全一向量恢复各向同性。PATCH 的静、动摩擦由场景形状材料设置。滑动轴变换后不重新单位化，PATCH 在两个行冲量坐标中限制合力，因此世界冲量模长不一定等于摩擦系数乘法向载荷。

## 返回值和边界

- h.step 或 d6s_step 的 flags=0 保留旧路径。方式一、三 A 继续使用 D6T 的原 PGS 接口。调用方必须主动把目标对路由给 TGS，并检查实际后端。接口不会替用户把普通 Bullet 对迁往 TGS。
- 非零 flags 在当前线程一次 h.step 期间生效，包含 tick.substeps。不同物理子步清空临时角向行，关节构行、通用缓存和反馈使用原接口。报告计数是此次调用的总数，peak 值是迭代过程中出现的最大绝对行冲量或角速度增量，不能当作最终帧净力矩。
- 输出结构按 sizeof 传入。检查 rc 和 report.reason。长度、空指针和 ABI 预检失败时报告可能未写入。非法掩码返回 D6_INVALID。缺少许可、方向泄漏、近共线、非法材料、无有效响应或不支持端点返回 D6_UNSUPPORTED。就地修改材料后下一次调用重新生成方向。
- 受测对象为已路由的普通刚体 PATCH。扩展 link 上的新材料行被拒绝。原有 link、CCD、传送带、缓存、原版 PGS 等接口保持原有适用范围。失败沿用宿主错误处理，不保证多子步整体回滚。需要逐步确定提交点时用单子步并检查返回值。
