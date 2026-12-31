# 顺序 17 · 外部 D6 与 Articulation

独立工程 `D6Adapter/tree-v2`。本轮以顺序 16 的 `lifecycle-v2` 为基线，沿用原版 D6 构行库。新增 C++17 接口 [d6a/host.hpp](include/d6a/host.hpp) 和示例 [example.inc](src/example.inc)。与所选精度的 D6BuildHost、配套 BulletDynamics 一起链接，不能只替换动态库。旧的 C 接口、V1 会话、原版项目及两仓构建配置保持原样。

## 选世界和路径

| 需求 | 入口 | 执行方式 |
|---|---|---|
| 外部 D6 和原生 Bullet 刚体关节 | d6x::World，方式一 | PGS，保留此前接入的 D6 行更新与阶段能力 |
| 外部 D6 和迁入关节 | d6x::World，方式二 | 迁入的 PhysX TGS |
| 上述三方刚体混合 | d6x::World，方式三 A / B | 原生约束进 PGS，迁入约束进 TGS，D6 分别进 PGS / TGS |
| 刚体 D6 与树同世界 | d6x::TreeWorld | 端点均为普通刚体或世界时可选择宿主 PGS / TGS。通过额外的 Fixed 可将力传到树 |
| D6 直接接入一条或两条 link | d6x::TreeWorld | 至少一个端点为树时使用扩展 TGS。同树计算联合响应，跨树使用各自响应 |

TreeWorld 继承宿主 btPhysXArticulationDynamicsWorld，沿用该世界的约束和接触注册方法。树世界使用原始行入口。普通和 D6X_ADVANCED 会话都可绑定，后者在本世界显式选原始行。树世界没有启用普通刚体的质量预处理、D6C 逐行注入、原版 TwoPhasePGS 或 Velocity Restart。需要普通刚体高级路径时继续用 d6x::World。外部原版独立后端保持独立。树的约束响应、积分和运行状态由 bullet_p 的 CPU 实现负责。

## 使用

```cpp
#include <d6a/host.hpp>
// session 来自 d6x_host_query 所得的 API，经 open 和 acquire 创建。
// cfg、dispatcher、bp、solver 及已初始化的 tree 由应用持有。
// solver 的类型是 btPhysXArticulationConstraintSolver。OK/REQUIRE 为示例检查宏。
d6x::TreeWorld w(&dispatcher, &bp, solver, &cfg);
REQUIRE(w.version() == D6A_ABI_V2);
OK(w.bind(session));
REQUIRE(w.addArticulation(tree).isOk());
d6::Parameters p;
OK(w.defaults(p));
OK(p.setMotion(d6::Axis::X, d6::Motion::Locked));
D6XHandle j = 0;
OK(w.create(12, {tree, 1}, {}, p, d6::Backend::TGS, j));
OK(w.capacity(j, 37));
OK(w.step(btScalar(1)/128, 4));
d6::JointInfo last;
OK(w.info(j, last));
std::vector<d6::ImpulseSample> samples;
OK(w.history(j, samples));
OK(w.destroy(j));
REQUIRE(w.removeArticulation(tree).isOk());
// 先析构 w，再释放 session 和 provider。
```

* 树端点 `{tree, 0}` 表示根，`{tree, 1}` 表示第一条子 link。Bullet 的 `getArticulationView(tree)` 采用另一套编号，根为 -1，第一条子 link 为 0。世界端点为 `{}`，普通刚体为 `d6::Endpoint(&body)`。不要把宿主提供的几何视图当成普通刚体加入世界。
* `step(dt, n)` 执行 n 个时长 dt 的物理子步，每步完成一次宿主步进和反馈。持续施力需在每个物理子步前按宿主语义施加。绑定后的 `stepSimulation` 只接收单步请求，固定步长须等于 dt，或使用 maxSteps=0。禁止绕过派生类直接调用基类步进。所有接口在绑定线程使用，步内重入返回 D6_BUSY。
* `parameters/update` 读写参数，`frame` 查询 Actor、Com、World 帧。`reroute` 可以切换普通刚体 D6 后端。创建、修改或切换 link 关节到 PGS 均返回 D6_UNSUPPORTED。修改已注册 link 的质量、惯量、质心请调用宿主 `setArticulationLinkMassProperties`。
* `rows` 返回最近的原版输入和构行批次。环形历史容量 0 到 65536，按时间正序返回。只记录成功实际参与求解的步。合法零行与跳过求解分开处理。断裂步保留反馈样本，已断裂、休眠或禁用导致的跳过不追加旧冲量。`thresholds` 设置断裂阈值，`repair` 修复，`enable` 控制启用。若 A 侧是世界或静态刚体，扩展求解器的 A 侧角冲量不能代表物理反力矩，有限扭矩阈值会被拒绝。需要力矩断裂时把 link 放在 A 侧。
* 宿主休眠需要先启用树的运行设置。用 `sleep/wake` 控制。树移除会释放其 D6，旧句柄返回 D6X_STALE。即使复用稳定 ID，也必须使用重新创建时返回的新句柄。对象和碰撞形状的生命期须覆盖注册期。

## 检查点和子步保护

`save()` 在当前世界保留一个可重复恢复的内存检查点，`restore()` 校验相同实例、定义、质心帧版本、拓扑、D6 配置及历史容量后原位恢复。与顺序 16 刚体状态文件相互独立。需要跨进程持久化树时，原有宿主的树二进制归档仍可用，应用需另行重建世界、绑定和输入。这里没有新增跨进程混合场景文件。

`protect(true)` 开启逐子步保护，默认关闭。保护时可以传入只读的 `bool accept(void*, uint32_t)`，序号从零开始。宿主报错或验收返回 false 时，只撤销本次物理子步。状态包括各树根和关节、速度、关节参数、耦合、休眠、求解反馈、输入、缓存载荷、Bullet 视图待施力和力矩、支持的刚体、外部 D6、连续角和物理历史。保留绑定和定义版本，恢复后更新状态版本并同步视图。按子步仅暂存可能被覆盖的一个环形槽。检查点保留所有历史，最多合计 262144 槽。`stats` 累计已提交、拒绝和撤销次数，不随恢复倒退。若 poisoned 为真，停止步进并重建该世界。

保护范围限于拓扑和世界设置不变的外部 D6 系统。需要至少一棵树和一个受管 D6。树使用默认空形状，普通刚体碰撞掩码为 0，不带运动状态和运动学目标。额外的原生约束、多刚体约束、接触形状、CPU 场景策略等会超出此范围，捕获返回 D6_UNSUPPORTED。正常未保护的混合步进不受此限制。应用不要在回调中更改拓扑或求解设置，外部 I/O、已发出的回调通知以及应用自定义状态无法撤销。保护有整树复制开销，长测不以保护模式测吞吐。

## 实现与验证

- [构建脚本](CMakeLists.txt) 调用 [overlay.py](src/overlay.py)。它只在本次构建目录生成适配器与宿主的构建副本和 tree.patch。宿主借助生命周期类已有的友元关系提供私有状态桥，编译替换本次配套静态库内的 Articulation 世界目标文件。原仓文件保持不变。
- [tree.inc](src/tree.inc) 负责会话、端点、生命周期和步进，复用 Joint 的构行与历史实现及刚体快照。[image.inc](src/image.inc) 和 [tree_image.hpp](src/tree_image.hpp) 负责注册树快照。扩展 TGS 跳过的行不会把生命周期预览计作求解结果。
- [直接连接](tests/direct.cpp) 与 [共用场景](tests/tree_fixture.hpp) 覆盖原版构行、解析冲量、角驱动、动态质量和生命期。[传力与跨树长测](tests/stability.cpp) 有连接与断开对照。[闭环长测](tests/endurance.cpp) 验证原有四路刚体路径。[恢复](tests/restore.cpp) 覆盖注入非法载荷、验收拒绝、断裂和拒绝陈旧快照。
- 每个精度的四路刚体各独立运行两次，每次 10240 步，步长 1/256 秒。双树直连每次 10240 步，步长 1/128 秒，160 个变载周期，独立运行两次并逐步比较。解析动量测试显式关闭关节载荷摩擦及 link CFM。生产默认值不变。

## 在 4090 重跑

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/tree-v2"
sha256sum --quiet -c SOURCE.sha256
id="tree-check-$(date +%Y%m%d-%H%M%S)-$$"
for mode in normal sanitized; do
    bash tools/test.sh "$A/results/$id-$mode" "$A/build/$id-$mode" "$mode"
done
cd "$A/build/$id-normal"
ctest --output-on-failure -R '^(tree_|legacy_(articulation|endurance)_)'
```

完整复跑依赖 4090 上冻结的两个源码仓、前序工程和原始对照。安装包解压后，可用其根目录作为 CMAKE_PREFIX_PATH，构建 share/d6k/example。安装示例会同时检查树端点和刚体路径。
