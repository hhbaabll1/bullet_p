# 顺序 15　外部 D6 的接触、摩擦、分岛和运动学

服务器目录为 `/home/ai/wangky/physics/D6Adapter/contact-v2`。本工程沿用顺序 14 的接口和构建链。D6、bullet_p 和前序工程保持只读。应用需要使用本轮配套的 Host 和 Dynamics。构建时会在新目录生成带扩展的宿主副本，[生成脚本](src/overlay.py) 和构建产物 `contact.patch` 记录具体改动。没有替换服务器上原有库。

## 选择求解方式

| 使用方式 | 外部关节 | 其余参与者 | 步进 | 本轮接触由谁求解 |
| --- | --- | --- | --- | --- |
| 一 | D6X_PGS | addBulletPGS | D6THostV2.step | Bullet SI，D6 双阶段 |
| 三 A | D6X_PGS | addBulletPGS 与 addPhysXTGS | D6THostV2.step，增加 D6T_INTERLEAVED | Bullet SI，和迁入的 TGS 关节交错 |
| 二 | D6X_TGS | 迁入的关节或接触 | D6XHostV2.step | 迁入的 PhysX TGS |
| 三 B | D6X_TGS | 另有活跃的 Bullet PGS 行 | D6XHostV2.step | 迁入的 PhysX TGS，和 SI 共享速度 |

表中列出本轮验证的接触路由。原有普通步进继续可用。独立原版 TwoPhasePGS 仍通过 `D6X_EXT_ORIGINAL` 调用。混用时由宿主维护世界、状态和接触，不能对同一世界再调用一次独立求解器。

用 `find_package(D6Construction 2 CONFIG REQUIRED)` 选择 `D6B::Host_float` 或 `D6B::Host_double`，加载配套的 `D6B::Provider`。还需对应精度的 bullet_p 头文件、BulletCollision 和 LinearMath。只链接一份本轮 Dynamics。安装包示例在 `share/d6k/example/motor.cpp`。以下片段沿用其中的高级会话、已绑定的 d6x::World、世界句柄 w、关节和错误检查宏。用 [头文件](include/d6f/host.h) 中的版本函数检查链接。没有改变 V2 表的大小与归档格式。

### 方式一和三 A

令外部 D6 的 backend 为 `D6X_PGS`。通过 `d6::addBulletPGS` 添加原生关节。三 A 还需要 `d6::addPhysXTGS` 添加迁入的关节并生成有效行。若会话已有 phases 表，复用即可。

```cpp
#include <d6f/host.h>
REQUIRE(d6f_contact_version() == D6F_CONTACT_V2);
D6THostV2 phases{};
OK(api.extension(session, D6T_EXT_HOST, D6T_ABI_V2, sizeof phases, &phases));
auto& si = sim.getSolverInfo();
si.m_splitImpulse = false;
si.m_globalCfm = si.m_frictionCFM = 0;
si.m_solverMode = SOLVER_USE_2_FRICTION_DIRECTIONS |
    SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION |
    SOLVER_ENABLE_FRICTION_DIRECTION_CACHING;
D6TOptionsV2 opt{D6T_ABI_V2, sizeof opt, 32, 32,
    unsigned(D6T_NATIVE) | D6T_CONTACTS | D6T_RESTART, 0};
si.m_numIterations = 64;
if (threeA) {
    opt.flags |= D6T_INTERLEAVED;
    sim.setTgsIterations(32, 32);
}
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0 / 128};
OK(phases.step(w, &opt, sizeof opt, &tick, sizeof tick));
```

根据场景在步进前添加许可。许可只开放相应能力，材料、目标和姿态仍由应用提供。

| 标志 | 使用方法 |
| --- | --- |
| D6T_KINEMATIC | 运动学关节锚点，另一端为动力学刚体 |
| D6T_KINEMATIC_CONTACTS | 零质量、零逆惯量、无外载荷的运动学平台。逐步更新运动状态，可平移和转动 |
| D6T_CONTACT_MOTION | 在接触回调中写入单位正交切向、方向已初始化标志与 m_contactMotion1/2。方向符号按接触端点顺序调整 |
| D6T_TORSION | 通过 setRollingFriction 和 setSpinningFriction 配置滚动和自旋。保留 Bullet 对滚动系数的开行条件 |
| D6T_ANISOTROPIC | 用 setAnisotropicFriction 指定局部滑动张量。每步重算切向，校验法向泄漏、方向退化和实际质量响应 |
| D6T_ANISOTROPIC_ROLLING | 同时启用 D6T_TORSION，用 CF_ANISOTROPIC_ROLLING_FRICTION 指定局部滚动系数。允许零轴，拒绝负值 |

原版接触桥按刚性冷启动处理。新增许可和三 A 接触需要 NATIVE、CONTACTS、RESTART，禁止 D6T_WARM、SI 热启动、随机顺序、外部 split impulse、非零 CFM 和不兼容的自定义接触。原版不支持滑动各向异性与非零传送带目标叠加。方式一保留已有普通硬接触的兼容入口。通过 [摩擦用例](tests/friction.cpp) 查看完整回调、载荷、陀螺与错误分支。

[分岛用例](tests/islands.cpp) 检查接触导致的合岛、分离和再次碰撞。方式一沿用 Bullet 岛调度，非 D6 岛保持本身的 SI 迭代预算。三 A 采用统一的交错预算，按动态岛限制接触校验、重启和冲量写回。共用静态地面或运动学平台不合并动态岛。三 A 不提供每个岛各自设置交错轮数的功能。中断后丢弃未完成的缓存记录，已完成的物理子步仍有效。

### 方式二和三 B

令 backend 为 `D6X_TGS`。三 B 还需通过 `d6::addBulletPGS` 加入实际产生行的原生约束。下面仅展示一次接触配置与步进。启用 PCM 时应为两个形状填写各自的材料，实际示例见 [场景程序](tests/routing.cpp)。

```cpp
auto& routing = sim.getContactRouting();
btPhysXContactSceneParameters setup;
setup.m_narrowPhase.m_enablePcm = true;
REQUIRE(routing.setSceneContactGeneration(true, setup).isOk());
btPhysXContactPairSettings pair;
pair.m_enablePatchFriction = true;
REQUIRE(routing.setPairBackend(ball, floor, BT_CONSTRAINT_BACKEND_PHYSX_TGS, pair).isOk());
OK(host.step(w, &tick, sizeof tick));
```

硬接触与两种柔顺法向、PATCH 和扭转、运动学目标、传送带、sweep CCD 走宿主已有的 PhysX 接触通路。三 A 的显式双阶段入口不同时开启 TGS 接触路由或 CPU 场景调度。需要这些能力时可选方式二或三 B。TGS 的 D6 行历史和摩擦 PATCH 缓存独立管理。[缓存用例](tests/boundary.cpp) 单独对稳定支撑、等行数换接触端点、撤除及再接触检查实际注入。接触变化以外，质量、基底、策略等原有条件仍可使缓存失效。

## 在 4090 复跑

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/contact-v2"
sha256sum --quiet -c SOURCE.sha256
id="contact-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
    bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^contact_'
```

使用新目录，保留旧实验。完整重建依赖服务器前序冻结工程、原版 D6、bullet_p 和已有 SDK 对照数据。安装包可解压到新目录，以该目录作为 CMAKE_PREFIX_PATH 运行示例。原始测试记录见同批次的 REPORT.md。
