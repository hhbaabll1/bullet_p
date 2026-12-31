# 顺序 16　外部 D6 生命周期、反力、耦合和失败恢复

4090 工程目录为 `/home/ai/wangky/physics/D6Adapter/lifecycle-v2`。这是顺序 15 接触工程的后续版本。原 D6、bullet_p 和前序工程都是只读输入。构建脚本只在新构建目录生成配套副本。安装时 Host 与 Dynamics 要一起更新。使用同精度的 bullet_p 头文件、BulletCollision 和 LinearMath，进程只链接一份 Dynamics。

## 接入

用 `find_package(D6Construction 2 CONFIG REQUIRED)`，链接 `D6B::Host_float` 或 `D6B::Host_double`，使用 `D6B::Provider` 提供的构行库。可运行程序位于安装目录 `share/d6k/example/motor.cpp`。依照其中的注册流程打开高级会话，绑定 d6x::World 并创建外部关节。以下片段使用示例中的 api、session、world 和 joint。所有操作均在注册世界的线程上执行，在回调之外修改对象。OK 检查返回值为 D6_OK。

```cpp
#include <d6l/host.hpp>
D6LHostV2 life{};
OK(api.extension(session, D6L_EXT_HOST, D6L_ABI_V2, sizeof life, &life));
OK(life.capacity(world, joint, 128));
OK(life.protect(world, 1));
```

也可通过 `d6l_query(D6L_ABI_V2, sizeof life, &life)` 获取同一份静态 Host 接口。C 调用方使用 [host.h](include/d6l/host.h)。配套的 [host.hpp](include/d6l/host.hpp) 提供带有 Bullet 类型的 C++ 耦合入口。运行时检查版本和表大小，原 V2 表布局与原有归档均未改变。

| 路由 | 外部 D6 | 世界中的其他约束 | 步进入口 |
| --- | --- | --- | --- |
| 一 | D6X_PGS | Bullet SI | 显式双阶段用 D6THostV2.step |
| 三 A | D6X_PGS | Bullet SI 与迁入 TGS | D6THostV2.step 加 D6T_INTERLEAVED |
| 二 | D6X_TGS | 迁入 TGS | D6XHostV2.step |
| 三 B | D6X_TGS | 迁入 TGS 与活动 SI 行 | D6XHostV2.step |

普通单阶段和诊断入口仍可使用。保护开关仅作用于 V2 步进，包括上述入口和映射、准备观测步进。直接调用基类 stepSimulation 以及原版独立世界不经过这层保护。

## 反力、断裂和生命周期

```cpp
uint32_t n = 0;
OK(life.history(world, joint, nullptr, sizeof(D6LSampleV2), 0, &n));
std::vector<D6LSampleV2> rows(n);
if (n) {
    OK(life.history(world, joint, rows.data(), sizeof(D6LSampleV2), n, &n));
    const auto& last = rows.back();
    std::printf("Fx_B=%g torque_z_A=%g broken=%u\n",
                last.force[1][0], last.torque[0][2], last.broken);
}
```

- 记录默认关闭。容量范围为 0 到 65536，缩容保留最新样本，设为 0 会清空。查询按时间先后返回。空间不足时返回 D6_CAPACITY，写回需要的数量，保持原样本缓冲不变。
- 每个实际完成构行的子步记录一次，包含序号、参数修订号、后端和物理步长。下标 0、1 分别对应 A、B。两端反力与质心力矩采用世界坐标。线、角冲量分别为其乘以 dt。host 字段保留求解器在关节参考点上的冲量约定。偏心连接的质心力矩不能直接当作关节点力矩。
- 用 host.thresholds 设置断裂阈值。严格超限才断裂。旋转以后实际雅可比可能带来舍入差。断裂末帧用 history 查，实时 info 由 feedback_valid 标记有效性。破断后直接 D6X_ENABLE 返回 D6_BUSY。先用 host.control 执行 D6X_REPAIR，按需调整阈值，再 D6X_ENABLE。多子步请求若失去三 A 所需的活动关节，后续子步仍受路由准入限制。
- D6X_SLEEP、D6X_WAKE、D6X_DISABLE 和 D6X_ENABLE 管理运行状态。变更绑定前用 host.get 取当前参数，仅替换端点句柄和对应位姿，再 host.rebind。用 host.reroute 更换后端。原有反馈样本保留原修订号，失效的缓存不再参与求解。详见 [反馈](tests/feedback.cpp) 与 [恢复](tests/recovery.cpp)。

## Gear 与 RackAndPinion

```cpp
// sim 已绑定到 world，gear 的 A/B 与两个外部 D6 的对应动态端一致。
OK(d6::addPhysXTGS(sim, gear, true));
OK(d6x::couple(world, gear, shaftA, shaftB));
// 完成所需步进后解除借用。
OK(d6x::couple(world, gear, 0, 0));
sim.removeConstraint(&gear);
```

用同一函数绑定齿轮齿条，第一槽为转动坐标，第二槽为移动坐标。调用方拥有耦合对象。先将该对象加入当前世界，再传两个不同的有效 D6 句柄。绑定会解析稳定的 64 位关节 ID，同一对重复绑定保留相位。借用期间销毁 D6 会被拒绝。移除已注册的耦合或移除源刚体会解除引用。移除后方可释放应用对象。无需猜测约束数组下标。详细用例见 [直接引用及跨圈重播](tests/coupling.cpp)。

该类迁入约束由 TGS 执行。方式二、三 B 和三 A 支持本轮的直接耦合场景。方式一只含原生 SI 与外部 D6，加入此类 TGS 约束时应选三 A 或改用外部 D6 的 TGS 后端。

## 保存、恢复和回滚

```cpp
OK(life.save(world, "arm.d6l"));
// 在相同配置的已绑定世界中恢复，可使用重新创建的句柄。
OK(life.restore(world, "arm.d6l"));
D6LStatsV2 stats{};
OK(life.stats(world, &stats, sizeof stats));
OK(life.protect(world, 0));
```

1. 状态文件单独保存，使用已有的有界 Wire 编码、CRC 和临时文件原子替换。目标世界需先重建刚体、约束和耦合，保持注册顺序、形状属性、端点、稳定 ID、后端和参数一致。外部 D6 配置、准备选项与耦合类别会校验。调用方负责保证其余 Bullet 关节的模型及配置一致。文件不保存句柄或进程指针。全场景归档容量总额上限为 262144 个历史槽，编码上限 64 MiB。
2. 保存恢复覆盖刚体位姿、插值、速度、载荷、睡眠、运动状态、断裂、物理历史、带符号四元数与耦合累计相位。恢复成功后读取历史获取上一步结果，下一步重新构行和冷启动。临时求解行、上一帧追踪表和 D6C 热启动数据不作为档案恢复。跨进程应用须自行重建回调与外部资源。
3. 自动保护默认关闭。开启后，在每个 V2 物理子步前捕获状态。失败仅回撤本子步，之前已完成的子步保留。每个 D6 仅额外保留可能被覆盖的一个历史样本。刚体和约束状态仍需逐步遍历。统计字段 committed、rolled_back、failed 分别记录受保护的成功步、已撤销步和恢复本身的失败次数。failed 非零时停止使用该场景，排查应用回调是否改变了模型。通过 [真实故障注入](tests/rollback.cpp) 和 [平台重试](tests/platform.cpp) 验证。
4. 保护适用于相同拓扑的受支持刚体场景，包括普通 Bullet 运动状态驱动的平台。私有运动学目标、禁用模拟、非刚体及不支持的载荷状态可能返回 D6_UNSUPPORTED。失败后清除接触热启动冲量并使 PATCH 缓存失效。不能撤销已经发给应用的通知、外部 I/O 或回调主动做出的拓扑变更，也不对任意用户自定义约束的私有状态作恢复承诺。

## 4090 复跑

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/lifecycle-v2"
sha256sum --quiet -c SOURCE.sha256
id="lifecycle-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
    bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^life_'
```

完整重建需要服务器上冻结的前序工程和参考数据。安装包可解压到新目录，再把该目录传给 CMAKE_PREFIX_PATH 编译安装示例。正式结果及精度对照见同批次的 REPORT.md。
