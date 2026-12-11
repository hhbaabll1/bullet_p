# 接触同世界混合验收

2026-12-02，4090。独立构建与结果目录为 `contact-hybrid-phase3-20261202-v1`。原版对照固定 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [工具链与被测文件摘要](environment.txt)

| 构建 | 通过 | 验证范围 |
|---|---:|---|
| 双精度 Release | 162/162 | 9 项同世界接触专项与顺序 2 的 153 项旧回归。 [CTest](double/ctest.log) · [命令](double/commands.log) |
| 单精度 Release | 65/65 | 9 项同世界接触专项与顺序 2 的 56 项旧回归。 [CTest](float/ctest.log) · [命令](float/commands.log) |
| ASan／UBSan Debug | 91/91 | 9 项同世界接触专项与顺序 2 的 82 项旧回归。 [CTest](sanitizer/ctest.log) · [命令](sanitizer/commands.log) |
| PhysX CPU SDK 对照 | 38/38 | 8 项接触固定输入与 30 项关节树对照回归。 [CTest](native/ctest.log) · [命令](native/commands.log) |

三组生产构建关闭 SDK 桥接和对照。各目录有配置、编译和 CTest 日志及 JUnit XML。已逐组比对顺序 2 的旧测试名称。新场景和旧回归分别写入本轮独立构建及结果目录。

## 同世界接触专项

| 用例后缀 | 检查值 |
|---|---|
| `rigid_pairs` | 普通刚体世界按对选择 TGS。Bullet 地面法向冲量 2，TGS 上方接触法向冲量 3。共享刚体末法向速度 −1，Bullet 摩擦将切向速度从 1 降至 0.2。另测 Bullet split impulse 将下方刚体高度从 0.45 修正至 0.46，末速度仍为零。 |
| `articulation_world_pairs` | Articulation 世界的默认 TGS 加逐对 Bullet 覆盖重现同样的冲量、速度与 split impulse。与接触无关的受力刚体按 Bullet 积分，末横向位移为 (2.5/64)。 |
| `all_tgs_pairs` | 两个刚体流形共用一个中间动态体，生成两条 TGS 法向行，Bullet 接触行数为零。逐体法向速度变化等于重力与两对冲量的和，横向位移为一个完整时间步。 |
| `two_substeps` | 一次调用执行两个固定子步。每步法向冲量上限为 1，末速为 −1，高度为 0.4765625。核对重力、冲量及位姿每步各应用一次。 |
| `ordinary_joints` | 同一计时下同时准备三条 Bullet 原生点对点行、一条迁入 Distance 行和一条 TGS 硬法向行。接触向地面写回法向冲量 1。 |
| `articulation_bridge` | TGS 刚体接触经 Bullet MultiBody 点对点行传递到迁入的浮动树，树末法向速度为 −1。另一树 link 接触保留 Bullet 法向冲量 3。 |
| `switch_backend` | 同一流形执行 Bullet → TGS → Bullet。TGS 期间应用 0.75 冲量上限并清除切向冲量。切回 Bullet 后将求解迭代设为 0，核对没有遗留 warm start。移除并重新加入刚体后恢复默认路由。 |
| `kinematic_params` | 运动学速度 2，给定相对目标 0.5，叠加有序 rest offset 及逆质量缩放。动态体末法向速度 2.5，法向冲量 14。 |
| `eligibility` | 无响应对象不进入求解。静态 `btCollisionObject` 恢复正常响应后可进入 TGS。显式选择的动体后来打开 CCD 时给出不支持状态并保留原响应，默认 TGS 下高速 CCD 仍由 Bullet 钳位。 |

SDK 回归继续用顺序 2 的固定输入比较迁入标量法向核。本轮的 Bullet/TGS 世界混合用解析冲量、速度、位姿和行数验收。 [源版固定输入对照](../contact-hard-normal-phase2-20261202-v1/report.md)

## 修改文件及层次

| 层次 | 文件 |
|---|---|
| 构建与共享接触路由 | `src/BulletDynamics/Dynamics/btPhysXContactRouting.h/.cpp`。复用 `btPhysXContactInput` 构建公共帧。 |
| 后端准备与求解调度 | `src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h/.cpp`、`src/BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h/.cpp`。路由共用顺序 2 的 `btPhysXHardContactTgs`。 |
| 状态推进及公共接口 | `src/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h/.cpp` 复用原刚体积分来推进剩余刚体。`src/BulletDynamics/ConstraintSolver/btConstraintExtension.h` 共用后端枚举。 |
| 编译注册及专项 | `src/BulletDynamics/CMakeLists.txt`、`test/PhysXContact/CMakeLists.txt`、`test/PhysXContact/test_physx_contact_hybrid.cpp`。 |
| 接手与用法 | `docs/physx-integration/` 下的 `contact-hybrid-phase3.md`、`contact-input-phase1.md`、`contact-hard-normal-phase2.md`、`public-interfaces.md`、`inventory/classification-matrix.md`、`HANDOFF.md`，以及本报告。 |

## 复现

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-hybrid-phase3-20261202-v1
"$CTEST" --test-dir "$BUILD/double" -V -R '^PhysXContactHybrid_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXContactNative_hard_normal_match$' --no-tests=error
```

默认 Bullet 行继续使用原生接触准备和求解。迁入的刚体法向使用 Bullet 供给的流形和世界调度。PATCH 摩擦、扭转、柔顺、树 link 接触和原版几何／PCM 及 CCD 由后续阶段接入。 [配置接口与源版差异](../../../../docs/physx-integration/contact-hybrid-phase3.md)
