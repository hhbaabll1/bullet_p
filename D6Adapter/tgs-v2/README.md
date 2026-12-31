# 顺序 14　外部 D6 使用 TGS 的方式二和方式三 B

服务器工程位于 `/home/ai/wangky/physics/D6Adapter/tgs-v2`。从顺序 13 的冻结工程生成配套宿主构建副本。原 D6、bullet_p 和前序工程均为只读依赖。

## 选择路由

| 路由 | 外部 D6 | 迁入关节 | Bullet 原生关节 | 步进入口 |
| --- | --- | --- | --- | --- |
| 方式二 | D6X_TGS | addPhysXTGS | 无 | D6XHostV2.step |
| 方式三 B | D6X_TGS | addPhysXTGS | addBulletPGS | D6XHostV2.step |

方式三 B 可在仍有外部 D6 和原生 Bullet 行的情况下移除独立的迁入关节。求解器根据本步实际准备出的行确定路由。没有活动 SI 行时，D6C 报告方式二。已有方式一、三 A 的接口沿用顺序 13。三 B 不需要 D6T_INTERLEAVED，该标志只给方式三 A 的显式 SI 阶段控制使用。

应用通过 `find_package(D6Construction 2 CONFIG REQUIRED)` 选择 `D6B::Host_float` 或 `D6B::Host_double`，配套加载 `D6B::Provider`。进程只链接一份本次安装包内的 Dynamics，另需匹配的 bullet_p 头文件、BulletCollision、LinearMath。新 [版本查询](include/d6g/host.h) 检查宿主 TGS 缓存能力。既有 V2 表、行合同与归档格式保持不变。请同时更新 Host 与 Dynamics。

## 最小接入

完整可运行程序位于安装目录 `share/d6k/example/motor.cpp`。以下片段假设已按示例打开高级会话，取得 api、host、session，在空的 d6x::World sim 上调用 sim.bind(w)，加入不相互碰撞且初始重合的刚体 a、b、c，并通过 sim.track 填好连接世界和 a 的外部 D6 参数 d。OK 检查 D6_OK。示例从方式二切到方式三 B。

```cpp
#include <d6g/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>

REQUIRE(d6g_tgs_history_version() == D6G_TGS_HISTORY_V2);
D6KHostV2 k{};
D6CHostV2 history{};
OK(api.extension(session, D6K_EXT_HOST, D6K_ABI_V2, sizeof k, &k));
OK(api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof history, &history));
d.backend = D6X_TGS;
D6XHandle j = 0;
OK(k.create(session, w, &d, sizeof d, 0, &j));
auto id = btTransform::getIdentity();
btPhysXFixedConstraint fixed(a, b, id, id);
OK(d6::addPhysXTGS(sim, fixed, true));
sim.setTgsIterations(4, 2);
sim.getSolverInfo().m_numIterations = 5;
sim.getSolverInfo().m_solverMode = 0;
sim.getSolverInfo().m_splitImpulse = false;

D6COptionsV2 options{D6C_ABI_V2, sizeof options,
    D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
OK(history.configure(w, j, &options, sizeof options));
D6XStepV2 step{D6X_ABI_V2, sizeof step, 1, 0, 1.0/128};
D6CReportV2 report{};
auto advance = [&] {
    OK(host.step(w, &step, sizeof step));
    OK(history.report(w, j, &report, sizeof report));
};
advance();
advance();
REQUIRE(report.route == D6X_ROUTE_2);
const btVector3 zero(0, 0, 0);
btPoint2PointConstraint point(a, c, zero, zero);
OK(d6::addBulletPGS(sim, point, true));
advance();
REQUIRE(report.route == D6X_ROUTE_3B);
advance();
sim.removeConstraint(&point);
sim.removeConstraint(&fixed);
OK(host.destroy(w, j));
```

对象所有者须让刚体与关节在登记期内保持有效，退出时按逆序移除，注销端点，解绑世界，释放会话和库。上面每次 advance 推进一个物理子步。使用 step.substeps 批量推进时不要对同一物理步再调用 stepSimulation。只读诊断可用 D6K 的 step 替换本次 host.step。

## 构建、准备和求解

1. **约束构建**　D6K 创建的高级关节调用原项目构行与原版预处理。保留源行、活动行、倍率、力界和变换矩阵。启用 Gear 或 RackAndPinion 时使用实际 D6 关节坐标对象，参见 [八类关节示例](tests/joints.cpp)。
2. **后端准备**　使用 bullet_p 的 TGS 行准备。以当前端点姿态、质心和每轮旋转后的力臂计算雅可比与响应。D6C 使用原版策略检查历史兼容性及换基。每个物理子步的实际邻接关系和策略由 [group.inc](src/group.inc) 收集，多关节共用 [domain.inc](src/domain.inc) 中的记录。检查包含迁入成员、两端、活动行数、各 CPU 关节生效预算、场景尺度、偏置和速度上限。有 SI 行时再检查 SI 成员、有效预算和行覆盖。SI 关闭时改变其闲置迭代数不会触发本项失效。
3. **求解**　通过准入的关节将位置阶段总冲量限幅后，连同两端线、角速度响应在物理子步开始时应用一次。方式三 B 的首轮 SI 已能读取该速度。TGS 每轮使用当前雅可比，阶段切换沿用累计值。普通刚体场景先 SI 后 TGS，重叠次数为两侧实际迭代数的较小值。预算较长的一侧运行余下轮次。TGS 位置轮负责积分，速度轮继续调整速度。CPU 场景按任务顺序分配，首个使用速度的关节可能是 Fixed。

### 缓存及排查

- flags 取 0 可关闭 D6C 缓存，取 D6C_SNAPSHOT 可单独记录，另加 D6C_CACHE 只预测，再加 D6C_APPLY 才会实际热启动。缓存注入与 Bullet 全局热启动开关分别控制。
- 非单位质量或惯量倍率、混合预处理、准备后变基、运动混合基底需要相应的 reuse_flags 许可。实际示例见 [偏心多行测试](tests/projection.py)。当前冲量界限参与初值限幅。无法通过条件数、变换和拓扑等检查时保留冷启动路径。
- 检查 report.admission、capture、position_seed_rows、velocity_seed_rows 和 nonzero_seed_rows。后三个字段用位标记行，不能直接当作行数。热启动时 velocity_seed_rows 为 0 符合 TGS 阶段语义。快照中位置与速度阶段的累计值分别保留，不能相加。源冲量按准备变换矩阵的转置回映。
- 成员或生效策略调整、时间步变化、质量与主惯量变化、瞬移、修改、重绑、切换路由、断裂和失败会影响缓存。命中需要后续行继续兼容。关节身份依据本步求解对象地址、端点及行布局，在新对象复用同一内存地址且其他标识完全相同等情况下，可主动调用 history.clear(w,j)。检查按本步求解组保守进行，组内无关关节增删也可能造成额外冷启动。
- TGS 以宿主时间积分、阶段与反馈规则运行。原版 PGS 的独立 TwoPhasePGS、Velocity Restart 和 StoredImpulseDelta 仍属于 PGS。原版独立程序继续用于单独对照。此处未将两个世界串行步进。

## 复现

在 4090 的冻结依赖环境中使用新目录。工具链和前序头文件、静态库需保持匹配。

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/tgs-v2"
sha256sum --quiet -c SOURCE.sha256
id="tgs-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
  bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^tgs_(lifecycle|joints|projection|exchange|native)_'
```

[构建脚本](tools/test.sh) 会校验上游工程并保留 CSV、差异、命令、CTest、数值对照和库依赖记录。三方交错见 [exchange.py](tests/exchange.py)，五类原生关节见 [native.py](tests/native.py)，缓存失效与重试见 [lifecycle.cpp](tests/lifecycle.cpp)。测试生成器只读取冻结夹具并在本次构建目录生成新用例。
