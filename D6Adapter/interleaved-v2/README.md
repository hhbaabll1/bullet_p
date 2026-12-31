# 顺序 13　外部 D6、原生 Bullet 关节和迁入 PhysX 关节同世界求解

服务器目录为 `/home/ai/wangky/physics/D6Adapter/interleaved-v2`。工程从冻结的顺序 12 生成独立宿主构建副本，保留原项目源码与配置。新增的 [d6i/host.h](include/d6i/host.h) 只定义一个选项位，复用 D6T、D6C、D6K、D6R 的 V2 接口和原有对象。应用需要重链接这套配对的 Host 与 Dynamics。单独更换 D6 构行动态库不能更新交错调度。

## 运行哪个入口

| 需要的行为 | 设置 | 本步对 D6 冲量的处理 |
| --- | --- | --- |
| 按已有世界策略普通交错 | `D6XHostV2.step` | 按宿主原有调度走，不激活本次显式阶段控制 |
| 指定 SI 轮数的单阶段 | `D6T_NATIVE` 和 `D6T_INTERLEAVED`，位置轮数 0，速度轮数 N ≥ 1 | 全程使用单阶段方程。允许一次初值，记录在 velocity 字段 |
| 双阶段续算 | 同上，位置轮数 P ≥ 1，速度轮数 V ≥ 1 | 切换速度方程，沿用位置阶段末的累计冲量和速度响应 |
| 双阶段重启 | 双阶段再加 `D6T_RESTART` | 只撤回外部 D6 的位置冲量贡献，按许可注入速度阶段初值 |

全部入口共用一个 `d6x::World`。外部 D6 和原生关节走临时 Bullet SI 求解器的同一行池、刚体池。D6 的高级行使用外部准备与原版行更新内核。迁入关节由 bullet_p 的 PhysX TGS 解算。没有起第二个世界，也没有用独立 TwoPhasePGS 进程推动任何一个共享刚体。

显式双阶段要求 P 与每步生效的 TGS 位置轮数相同，含刚体级覆盖。SI 与 TGS 的速度阶段可以有不同轮数。每轮先由 SI 发布速度，再由 TGS 更新并送回 SI。两侧都活跃时重叠轮数为 `min(P+Vsi, P+Vtgs)`，余下轮次只执行未用尽的一侧。位置阶段按每轮 `dt/P` 积分，速度阶段只修正速度。示例采用 SI 4+2、TGS 4+1，前五轮重叠，最后一轮只执行 SI。世界原有 SI 迭代设置不受覆盖。

## 接入示例

用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按宿主精度选 `D6B::Host_float` 或 `D6B::Host_double` 并加载 `D6B::Provider`。进程只链接一份本版 Dynamics。另需匹配的 bullet_p 头文件、BulletCollision 与 LinearMath。完整示例随安装目录提供，见 `share/d6k/example/motor.cpp`。以下只展示接线与步进，假设已获取 `D6X_ADVANCED` 会话。空世界可以先调用 `sim.enablePgsCache()`，再 `sim.bind(w)`、登记刚体并用 `sim.track` 填写 D6 端点。刚体 a、b、c 从同一位置开始且关闭相互碰撞，D6 连接世界与 a。OK 要求返回 D6_OK。

```cpp
#include <d6i/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>

D6KHostV2 k{};
D6CHostV2 cache{};
D6THostV2 t{};
OK(api.extension(session, D6K_EXT_HOST, D6K_ABI_V2, sizeof k, &k));
OK(api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof cache, &cache));
OK(api.extension(session, D6T_EXT_HOST, D6T_ABI_V2, sizeof t, &t));
d.backend = D6X_PGS;
D6XHandle j = 0;
OK(k.create(session, w, &d, sizeof d, 0, &j));
const btVector3 zero(0, 0, 0);
auto id = btTransform::getIdentity();
btPoint2PointConstraint point(a, b, zero, zero);
btPhysXFixedConstraint fixed(a, c, id, id);
OK(d6::addBulletPGS(sim, point, true));
OK(d6::addPhysXTGS(sim, fixed, true));

sim.getSolverInfo().m_solverMode = 0;
sim.getSolverInfo().m_splitImpulse = false;
sim.setTgsIterations(4, 1);
D6COptionsV2 co{D6C_ABI_V2, sizeof co, D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
OK(cache.configure(w, j, &co, sizeof co));
D6TOptionsV2 o{D6T_ABI_V2, sizeof o, 4, 2,
    unsigned(D6T_NATIVE) | unsigned(D6T_INTERLEAVED) | D6T_WARM | D6T_RESTART, 0};
D6XStepV2 step{D6X_ABI_V2, sizeof step, 1, 0, 1.0/128};
for (int i = 0; i < 2; ++i) {
    OK(t.step(w, &o, sizeof o, &step, sizeof step));
    D6TTraceV2 tr{};
    OK(t.read(w, j, &tr, sizeof tr));
    // Read tr.rows, position_seed_rows and velocity_seed_rows here.
}
sim.removeConstraint(&fixed);
sim.removeConstraint(&point);
OK(host.destroy(w, j));
```

每次调用只选一个步进入口。退出时按登记逆序注销刚体，解绑世界，再释放会话和库。切换 D6 到 TGS 后改用普通入口。不要在同一个物理步再次调用 stepSimulation。

## 接口语义和范围

- 首次运行及缓存不匹配时冷启动。只有阶段选项 `D6T_WARM` 和关节选项 `D6C_APPLY` 同时启用才允许显式注入。只开快照或只做预测不会改变轨迹。D6R 的 `set_stored` 控制 D6 行的 StoredImpulseDelta。重启时原生 SI 行保持累计冲量，TGS 逐次保留实际雅可比产生的速度增量。详情见 [重启边界](src/boundary.inc)。
- D6T 的 `position_linear`、`position_angular` 是最后一个 TGS 位置轮结束时的速度。位移由各个位置轮累计，不能直接拿最后的速度乘整步时长。`final_linear`、`final_angular` 记录最终速度。成功后发布反馈，回调中止后的下一次求解须重新建立缓存。
- 允许 Point2Point、Hinge、Slider、Fixed、Generic6Dof 的真实类。显式入口要求存在启用的外部 PGS D6 以及实际产生行的普通刚体 TGS 关节。允许为对照移除原生关节。临时 SI 在世界范围共用预算，不承诺原版逐岛调度顺序。设置分岛，禁用 split impulse、随机顺序、全局 SI 热启动和关节单独迭代覆盖。
- 运动学关节锚点须开 `D6T_KINEMATIC` 并满足零质量、零逆惯量、无载荷等检查。缓存还需独立的 `D6_REUSE_KINEMATIC_ANCHORS`。非单位 D6 响应倍率下的重启需显式开启阶段热启动和 `D6T_ALLOW_SCALED`，缓存应用还需 `D6_REUSE_ALLOW_SCALED`。刚体的线性和角度 factor 保持单位。陀螺试验覆盖由 SI 准备的 D6 端，TGS 管理端保持宿主的力和角速度准备规则。
- 显式路径拒绝有响应的接触、迁入接触请求、CCD 端点和 CPU 场景。普通入口既有能力保留。涉及接触合岛、三 B 的 TGS 外部行和跨子步完整事务时，需分别执行后续专项验收。遇到前置拒绝，检查返回码，避免误读上次成功记录。已经完成的前序子步和外部回调副作用不会自动回滚。

## 复现

在已安装冻结依赖的 4090 上执行。每次使用新目录。需要保证用户 CMake 在 PATH 中。

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/interleaved-v2"
sha256sum --quiet -c SOURCE.sha256
id="cross-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
  bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^cross_'
```

[交错逐轮对照](tests/exchange.cpp)　[贡献重放](tests/restart.cpp)　[缓存](tests/seeds.cpp)　[拒绝和切换](tests/guards.cpp)　[端点与倍率](tests/endpoints.cpp)　[真实原生关节](tests/native.cpp)　[复用顺序 12 限位测试](tests/limits.py)。世界与 SI 的具体改动由 [生成脚本](src/overlay.py) 输出至本轮结果的 interleaved.patch。
