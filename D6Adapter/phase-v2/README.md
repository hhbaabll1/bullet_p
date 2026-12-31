# 顺序 11 · D6 双阶段 PGS 与速度重启

4090 的独立工程位于 `/home/ai/wangky/physics/D6Adapter/phase-v2`。本版在顺序 10 的公共缓存之上增加 [D6THostV2](include/d6t/host.h)。应用显式调用 `step` 才切换到双阶段。既有 `D6XHostV2.step`、`D6KHostV2.step` 和独立原版进程入口继续沿用各自的调度规则。

## 适用范围

用本入口求解由高级接口创建的外部 D6 刚体约束。整个世界采用同一组位置和速度迭代预算，支持世界锚点、动态端点及显式许可的运动学锚点。当前要求活动约束均为已登记的外部 D6，路由为 Bullet SI，世界无接触流形。分裂冲量、Bullet 自带热启动、随机排序、单关节覆盖迭代数、原生反馈指针及原生断裂阈值均不兼容。受约束动态端点使用全轴响应并关闭 CCD。位置和速度轮数各至少 1，合计不超过 INT_MAX。

本轮没有把该调度打开到原生 Bullet 关节、TGS、混合交错、Articulation link 或接触组。混用继续调用原有接口。普通路径经过回归，不能据此认为这些组合已拥有双阶段重启语义。严格入口会拒绝不满足条件的配置，调用者必须检查返回值。若在求解中途失败，丢弃本步未提交的历史和反馈。失败不表示用户回调、已提交的子步、所有刚体及其他世界副作用已回滚，不能直接把失败的帧无条件再推进一次。

## 如何调用

使用本次成套安装目录重新编译，CMake 采用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按精度链接 `D6B::Host_float` 或 `D6B::Host_double` 并加载 `D6B::Provider`。还需匹配的 bullet_p 头文件、BulletCollision 和 LinearMath。进程只链接本包的一份 Dynamics。完整示例见安装目录 `share/d6k/example/motor.cpp` 的 PGS 分支，另见 [原版逐项对照](tests/oracle.cpp)。

设已申请 `D6X_ADVANCED` 会话，通过 `d6x::World::bind` 和 `track` 绑定世界、登记刚体，已填写普通单位倍率的 `D6XJointV2 desc`。下例假设已取得 `D6XHostV2 host`。实际应用在循环之外创建、配置和销毁对象。

```cpp
#include <d6t/host.h>
D6KHostV2 k{};
D6RHostV2 r{};
D6CHostV2 cache{};
D6THostV2 t{};
D6Status rc = api.extension(session, D6K_EXT_HOST, D6K_ABI_V2, sizeof k, &k);
if (!rc) rc = api.extension(session, D6R_EXT_HOST, D6R_ABI_V2, sizeof r, &r);
if (!rc) rc = api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof cache, &cache);
if (!rc) rc = api.extension(session, D6T_EXT_HOST, D6T_ABI_V2, sizeof t, &t);
if (rc) return rc;

sim.getSolverInfo().m_solverMode = 0;
sim.getSolverInfo().m_splitImpulse = false;
desc.backend = D6X_PGS;
D6XHandle j = 0;
rc = k.create(session, world, &desc, sizeof desc, 0, &j);
if (rc) return rc;
rc = r.set_stored(world, 1);
D6COptionsV2 c{D6C_ABI_V2, sizeof c, D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
if (!rc) rc = cache.configure(world, j, &c, sizeof c);

D6TOptionsV2 o{D6T_ABI_V2, sizeof o, 4, 2, D6T_RESTART | D6T_WARM, 0};
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0 / 128};
for (int frame = 0; frame < 2 && !rc; ++frame) {
    rc = t.step(world, &o, sizeof o, &tick, sizeof tick);
    D6TTraceV2 sample{};
    if (!rc) rc = t.read(world, j, &sample, sizeof sample);
    // 按 sample.count 查看 rows[i] 的两套初值、累计冲量和 RHS。
}
D6Status release = host.destroy(world, j);
return rc ? rc : release;
```

每个物理子步只需调用一次推进入口。设置 `substeps=N` 时，`dt` 为每个子步的时长，读数对应最近完成的有效样本。未产生样本可返回 `D6X_NO_SAMPLE`。断裂样本保留至修复，恢复运行还需重新启用。

| 控制项 | 实际含义 |
| --- | --- |
| 不设 D6T_RESTART | 保存位置阶段的积分速度，切换到速度 RHS，延续本步累计冲量和速度增量。 |
| D6T_RESTART | 先保存积分速度，再清零本组累计冲量和约束引起的速度增量。保留基准速度及本步外力、力矩贡献。 |
| D6T_WARM | 与各关节 D6C_APPLY 同时开启后，按顺序 10 的准入规则注入。重启时可独立使用速度历史，延续时沿用位置终值。 |
| r.set_stored | 独立选择顺序 9 的 StoredImpulseDelta，开启重启不会隐式切换它。 |
| D6T_ALLOW_SCALED | 有质量倍率的组如需重启或热启动，须开启 D6T_WARM 并允许倍率，复用还需单关节 D6_REUSE_ALLOW_SCALED。 |
| D6T_KINEMATIC | 要求分岛、零逆质量及逆惯量、无外载荷的运动学端点配动态端点。求解时临时缩小批量，结束后恢复。复用另需 D6_REUSE_KINEMATIC_ANCHORS。 |

## 实现与排查

1. **约束构建**。沿用外部 D6 构行和预处理、源行映射。每步每关节准备一次，两个阶段共享行和求解体。严格调用使用 [会话](src/session.inc) 跟踪当前世界、约束、每行历史及每个动态刚体的两套速度。
2. **后端准备**。[调用入口](src/api.inc) 校验世界、策略及迭代预算。[构建脚本](src/overlay.py) 校验原版 `btPhysXTwoPhase.h/.cpp` 摘要，提取重启函数体和位置阶段速度采集表达式，在独立构建副本中接入准备行与公共缓存。状态键包含严格入口及策略标志，避免错用旧记录。位置和速度候选分别按当前行上下限处理。
3. **求解**。[阶段循环](src/solve.inc) 调用同一 Bullet SI 池中的原版 PGS 行更新。按指定轮数跑完位置阶段，记录基础速度、外力贡献和约束增量之和，替换 RHS，按上述选项延续或清零并注入速度初值，再跑完速度阶段。[积分](src/integration.inc) 在宿主唯一一次位姿积分期间临时使用前一份运动速度，随即恢复最终线速度、角速度，再执行后续回调。
4. **反馈与断裂**。[反馈提交](src/feedback.inc) 仅使用速度阶段终值。[原版反馈桥](src/force.cpp) 调用原项目的 `PhysXForceFeedback.cpp`，遵守输出掩码和锚点力矩口径。模长严格超过阈值乘 dt 才断裂。普通宿主反馈的力矩围绕质心，不能直接当作锚点力矩。反馈桥沿用原版 FP32，双精度宿主仍有舍入边界。
5. **检查**。`integrated` 按端点置位，值 2 表示仅 B 积分。两个 `*_seed_rows` 为注入的行位图，数值为零也可能置位。实际初值见 `rows[i]`。延续时速度初值可非零且无独立注入标记。公共缓存 `report.seed` 反映位置侧，`nonzero_seed_rows` 为两阶段并集。结合 [回调观察](tests/audit.cpp)、[异常及跨步检查](tests/transition.cpp)、[反馈检查](tests/feedback.cpp) 可重现实测。

原始 TwoPhasePGS 的独立执行和逐项参照仍由顺序 4 提供。宿主使用本版配套的 Bullet SI 调度和世界积分，保留原版的阶段语义和行算法，未把两个 Bullet 运行时链接到同一进程。原仓和前序工程均只读。切勿把本版的静态宿主库与旧版本 Dynamics 交叉链接。

## 在 4090 重跑

依赖原版、宿主和各阶段冻结输入。脚本创建新的末级目录，遇到同名目录会停止。每次测试均从新构建目录生成副本。正式编译的头文件、库和消费示例位于对应构建目录的 `install`。

```bash
set -eu
A=/home/ai/wangky/physics/D6Adapter
cd "$A/phase-v2"
sha256sum --quiet -c SOURCE.sha256
id="step11-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
    bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^phase_'
```

完整命令见测试目录 `commands.log`，所有阶段测试结果见 `results.xml`。单测 CSV 文件名为 `phase_{oracle,feedback,transition,audit}_{float,double}.csv`。构建时产生的 `phase.patch` 用于审查副本改动，勿对原仓应用。正常构建会额外运行安装示例和 V1 重链接回归。消毒构建仅覆盖带检测选项的组件，原版独立进程及冻结依赖按其自身构建运行。
