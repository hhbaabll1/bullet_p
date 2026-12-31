# 顺序 12 · 外部 D6 与 Bullet 原生 PGS 同岛求解

服务器独立工程位于 `/home/ai/wangky/physics/D6Adapter/mode-one-v2`。全部新增实现由该工程在独立构建副本中生成。原仓 D6、bullet_p 和顺序 1 至 11 的冻结源码均保持原状。

## 选择入口

| 场景 | 调用 | 实际后端 |
| --- | --- | --- |
| 普通方式一 | `D6XHostV2.step` | Bullet SI 统一调度，原生关节、接触和摩擦使用 Bullet 行，外部 D6 的高级行使用顺序 9 内核 |
| 同岛双阶段续算 | `D6THostV2.step`，指定 `D6T_NATIVE` | 共用同一 Bullet SI 行池和求解体池。位置阶段后切换到速度方程，沿用累计冲量和速度增量 |
| 同岛双阶段重启 | 另加 `D6T_RESTART` | 先保留积分速度，重置该岛约束冲量及约束造成的速度增量，保留外力和力矩，按许可单独注入速度初值 |
| 双阶段原生接触 | `D6T_NATIVE \| D6T_CONTACTS \| D6T_RESTART` | 普通刚性法向及各向同性切向摩擦。关闭热启动。去掉重启标志可选用宿主扩展的冷续算 |

未设 `D6T_NATIVE` 时沿用顺序 11 外部 D6 专用准入。原生关节沿用真实类实例及原生行算法。原版独立进程只接受注册的 P2P 包装对象与 D6 同组，仍拒绝裸 Bullet P2P。本版在宿主副本中扩展该能力。没有把原版第二套 Bullet 世界链接到应用。

**普通 SI** 可沿用 Bullet 的默认求解器策略。推荐在向世界登记关节前调用一次 `sim.enablePgsCache()`，使用已有 CacheSolver。对高级 D6 设置 D6C 公共缓存后，旧缓存不会重复播入相同的行。实际热启动由该关节的 `D6C_APPLY` 控制。普通 SI 的原生接触热启动仍由 Bullet 的 `SOLVER_USE_WARMSTARTING` 控制。

**双阶段** 使用分岛和固定阶段预算。只对存在启用的高级外部 D6 的岛执行双阶段，其余原生岛按世界原有 SI 迭代预算运行。求解期间临时指定最小批量为 1，返回时恢复。禁用随机重排、Bullet 全局热启动和 split impulse。单关节覆盖预算不适用于双阶段组。D6 的缓存注入同时要求 `D6T_WARM` 和 `D6C_APPLY`。两个阶段初值分别按当前上下界限幅，续算时不会再次注入速度冲量。切换入口或策略后先重新建立历史。

## 接入示例

使用本次配套安装目录。CMake 采用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按精度链接 `D6B::Host_float` 或 `D6B::Host_double` 并加载 `D6B::Provider`。进程只链接一份本版 Dynamics。另需匹配的 bullet_p 头文件、BulletCollision 和 LinearMath。仅替换动态库无法升级宿主调度。

安装目录 `share/d6k/example/motor.cpp` 是已编译运行的完整示例。下列片段展示核心调用，使用已有的高级 `D6X_ADVANCED` 会话、`D6XHostV2 host`、`d6x::World sim`、刚体 `a`、`b` 和填好的 `D6XJointV2 d`。先在空世界调用 `sim.enablePgsCache()`，再执行 `sim.bind(w)`、加入刚体并用 `sim.track` 填好 D6 的端点。设外部 D6 的一端为 a，另一端为世界锚点。示例中的 OK 要求返回 D6_OK。实际应用应在错误分支解除已完成的登记。

```cpp
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>

D6KHostV2 k{};
D6RHostV2 r{};
D6CHostV2 c{};
D6THostV2 t{};
OK(api.extension(session, D6K_EXT_HOST, D6K_ABI_V2, sizeof k, &k));
OK(api.extension(session, D6R_EXT_HOST, D6R_ABI_V2, sizeof r, &r));
OK(api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof c, &c));
OK(api.extension(session, D6T_EXT_HOST, D6T_ABI_V2, sizeof t, &t));

d.backend = D6X_PGS;
D6XHandle j = 0;
OK(k.create(session, w, &d, sizeof d, 0, &j));
btVector3 zero(0, 0, 0);
btPoint2PointConstraint point(a, b, zero, zero);
btJointFeedback reaction{};
point.setJointFeedback(&reaction);
OK(d6::addBulletPGS(sim, point, true));

D6COptionsV2 cache{D6C_ABI_V2, sizeof cache, D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
OK(c.configure(w, j, &cache, sizeof cache));
OK(r.set_stored(w, 1));
D6XStepV2 step{D6X_ABI_V2, sizeof step, 1, 0, 1.0/128};
OK(host.step(w, &step, sizeof step));          // 普通 SI 的一个子步

sim.getSolverInfo().m_solverMode = 0;
sim.getSolverInfo().m_splitImpulse = false;
D6TOptionsV2 opts{D6T_ABI_V2, sizeof opts, 4, 2,
    unsigned(D6T_NATIVE) | D6T_RESTART | D6T_WARM, 0};
for (int frame = 0; frame < 2; ++frame) {      // 接下来两个子步改用双阶段
    OK(t.step(w, &opts, sizeof opts, &step, sizeof step));
    D6TTraceV2 sample{};
    D6CReportV2 report{};
    OK(t.read(w, j, &sample, sizeof sample));
    OK(c.report(w, j, &report, sizeof report));
}
sim.removeConstraint(&point);
OK(host.destroy(w, j));
```

每个物理子步只选一个入口。观察数据可只开 `D6C_SNAPSHOT | D6C_CACHE`。实际注入见 `report.nonzero_seed_rows`、`sample.position_seed_rows`、`sample.velocity_seed_rows` 和每行初值。若有可复用历史但组级热启动关闭，注入位均为零。原生力反馈读 `reaction`，外部反馈读 `host.info`。双阶段只用速度阶段终值计算反馈，位置阶段运动速度用于一次位姿积分。锚点力矩和质心力矩有不同的参考点。

## 运行边界与复用

- 接受 Point2Point、Hinge、Slider、Fixed 和 Generic6Dof 的实际类型。对无法确认行语义的派生类、旧式 P2P 或旧式 Generic6Dof 分支拒绝配对。保留原生 CFM、驱动、反弹、行界、反馈和断裂行为。StoredImpulseDelta 与质量倍率控制外部 D6 行，原生行仍由 Bullet 计算。
- 启用分岛。没有 D6 的纯原生岛不执行阶段重置。独立岛也需符合入口的世界级关节类型及刚体倍率、CCD、求解器约束。双阶段不接受迁入 TGS 关节、交错求解、CPU 场景和迁入接触请求。旧方式二、三 A、三 B 继续使用已有路径。
- 双阶段共享接触只接纳常规动态刚体与静态或动态端点的硬接触和各向同性滑动。D6T_CONTACTS 要求同时开启 D6T_NATIVE，并关闭 D6T_WARM。原版接触模式要求冷重启。宿主另外支持冷续算。非零全局或摩擦 CFM、接触运动、自定义柔顺、滚动、自旋、各向异性、运动学接触及 CCD 需另行处理。不能据本阶段结果推断这些组合已通过。
- 允许顺序 11 的运动学关节锚点和质量倍率许可。独立的 `D6T_KINEMATIC`、`D6T_ALLOW_SCALED` 及对应 `D6_REUSE_*` 准入仍有效。原版允许的带接触倍率冷重启仅适用于实际存在法向行的组。 
- 同一高级关节的 SI 缓存同时核对当前组的启用对象、端点、类型、流形端点与点数。组变化先冷启动。该记录限当前运行的对象身份，应用在同一地址替换对象或原地改变依赖参数时，可显式调用 `c.clear(w, j)` 清理历史。未承诺跨进程地址身份或世界级事务回滚。拒绝时检查错误码，勿盲目重跑已经积分的子步。

## 复现和维护

- [公共入口](include/d6m/host.h) 与 [安装示例增量](src/example.inc)。
- [生成脚本](src/overlay.py) 和 [目标速度采集](src/btModeOneTargets.h) 在独立副本中记录速度项。构行时不重复调用 getInfo2。原生法向的 ERP 与速度项由 Bullet 分开准备。原版切向外载修正和失去法向支撑后的回撤逻辑来自摘要固定的 btPhysXTwoPhase.h。[接触检查](src/contact.inc) 位于碰撞检测后、求解写回前。
- [传力矩阵](tests/transmission.cpp) · [初值和逐轮检查](tests/seeds.cpp) · [原版包装对照](tests/p2p.cpp) · [原生电机与反馈](tests/motors.cpp) · [限位、拓扑和准入](tests/policy.cpp)。
- [构建配置](CMakeLists.txt) 对应 4090 的冻结依赖。[测试脚本](tools/test.sh) 为每批申请独立结果和构建目录。使用新目录重新构建。不要对原仓应用生成的 mode-one.patch。

```bash
set -eu
A=/home/ai/wangky/physics/D6Adapter
cd "$A/mode-one-v2"
sha256sum --quiet -c SOURCE.sha256
id="mode-one-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
    bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^one_'
```

完整命令和测试结果分别在每批的 `commands.log` 和 `results.xml`。专项明细为 `one_{transmission,seeds,p2p,motors,policy}_{float,double}.csv`。传力表的 policy 及限位表的 path 为 0 普通、1 续算、2 重启。seeds 的 mode 为 −2、−1 时分别表示普通 SI 关、开差分，0 至 7 的三个位从低到高为重启、热启动、差分。cache 列的 0、1、3、7 分别表示关闭、快照、观察、允许实际注入。short 为 1 表示每个阶段各一轮。
