# Articulation 原生默认值与双路径验收报告

2026-12-02，4090 服务器。对应《约束分类_标红.xlsx》Sheet1 的 PhysX 原生多刚体 14 个条目。基准为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [工具链及源码摘要](environment.txt)

| 构建 | 通过 | 范围和记录 |
|---|---:|---|
| 双精度 Release | 144/144 | Articulation、普通 PhysX 关节、公共接口、原生 Bullet 动力学回归。[逐项输出](double/ctest.log) · [命令](double/commands.log) |
| 单精度 Release | 47/47 | Articulation 各阶段和双路径专项。[逐项输出](float/ctest.log) · [命令](float/commands.log) |
| ASan／UBSan Debug | 73/73 | Articulation、公共接口和普通关节 TGS。启用泄漏检测与 UBSan 遇错停止。[逐项输出](sanitizer/ctest.log) · [命令](sanitizer/commands.log) |
| PhysX CPU SDK 对照 | 30/30 | 状态、整树响应、独立 TGS、转动、内部行、耦合与默认值。[逐项输出](native/ctest.log) · [命令](native/commands.log) |

每组目录还包含 `configure.log`、`build.log` 和 `ctest.xml`。结果与此前阶段分别保存在独立目录。

## 双路径专项

| 用例 | 验收结果 |
|---|---|
| `native_defaults_archive` | 新树隐式默认摩擦为 0.05，逐轴速度上界为 100。V5 保存恢复后 140 被限制至 100，旧 V1 读取为兼容模式并保持 140。模式切换使已准备的步失效。 |
| `angular_limits` | 回绕、连续转动以及球形 X/Y/Z 角轴各测试上下界，共 10 种配置。独立与混合均将从边界继续外推的速度制停。 |
| `scalar_drives` | 平移、回绕转动、连续转动分别测试六种设置，共 18 种配置。覆盖力式、加速度式、力界换算、冲量界，以及执行器速度斜率和速度相关阻力。实际 Bullet 速度与解析响应一致。 |
| `spherical_drive` | 三轴同时驱动。独立速度匹配四元数误差和轴惯量解析值，混合速度匹配带偏置锚点刚体的三维等效角惯量。 |
| `friction` | 默认关节级摩擦、每轴动与黏性摩擦、静摩擦制停分别与解析结果比较。 |
| `velocity_cap` | 由 Bullet 刚体通过外部点约束注入速度。兼容模式得到 ±106，原生模式在两端收敛至 ±100。 |
| `soft_mimic` | 有限频率及阻尼比的软行匹配位置阶段解析冲量。Bullet 加载时三个参与坐标最终速度为 0.257143。 |
| `tendon_bounds` | 固定腱和空间腱分别测试下界、上界与区间内，静止长度弹簧刚度为零。混合 Bullet 端速度依次为约 0.0330579、−0.0165289、0。 |

V1–V4 的归档回归保留。V5 新增空耦合、显式参数与三类耦合同时存在、部分球形姿态残余、截断拒绝和步间续跑检查。

原版默认值对照没有调用关节摩擦或限速设置。以 ±1 和 ±140 为起始速度，在固定基座正交载荷下各运行 10 步。末速度分别为 ±0.804688 和 ±99.8047。日志中位姿、线角速度及关节坐标的最大差值均为 0，断言容差为 `2e-5`。

## 修改文件

| 目录与层次 | 文件 |
|---|---|
| `src/BulletDynamics/Featherstone/` 构建与状态归档 | `btPhysXArticulation.h`、`btPhysXArticulation.cpp` |
| `src/BulletDynamics/Featherstone/` 后端准备 | `btPhysXArticulationInternal.cpp` |
| `test/PhysXArticulationState/` 专项、原版对照和共用夹具 | `test_physx_articulation_acceptance.cpp`、`test_physx_articulation_native.cpp`、`articulation_hybrid_fixture.h`、`articulation_state_fixture.h`、`CMakeLists.txt` |
| `test/PhysXArticulationState/` 原有回归与旧档兼容 | `test_physx_articulation_state.cpp`、`test_physx_articulation_tgs.cpp`、`test_physx_articulation_hybrid.cpp`、`test_physx_articulation_rotation.cpp`、`test_physx_articulation_internal.cpp`、`test_physx_articulation_couplings.cpp` |
| `docs/physx-integration/` 接手及接口说明 | `HANDOFF.md`、`articulation-native-acceptance.md`、`articulation-internal-phase5.md`、`articulation-coupling-phase6.md`、`public-interfaces.md`、`description-format.md` |

## 复现

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/articulation-native-acceptance-20261202-v2
"$CTEST" --test-dir "$BUILD/double" -V -R '^PhysXArticulationAcceptance_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXArticulationInternalNative_native_defaults$' --no-tests=error
```

混合场景的外部约束、碰撞和接触由 Bullet 处理。标红范围外的外部复用、组合及源版差异见 [接入说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/articulation-native-acceptance.md)。
