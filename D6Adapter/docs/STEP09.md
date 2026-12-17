# 顺序 9　外部 D6 生命周期、坐标耦合和保存恢复

4090 上的工作目录为 `/home/ai/wangky/physics/D6Adapter`。宿主适配器升级到 1.6.0，使用相同精度的头文件和静态库重新编译。外部构行库 1.0.0，C ABI V1。只读依赖沿用顺序 1 的 D6 `c5565bd`、bullet_p `1840a19` 和已固定的宿主工作区。未改两仓、宿主归档或原实验结果。

## 使用入口

完整的跨进程例子见 [examples/checkpoint.cpp](../examples/checkpoint.cpp)。仿真线程串行使用 `d6::World`。所有修改、保存、恢复和主动释放在步与步之间完成，检查每个返回值。下例中 `check` 对非 D6_OK 抛出异常。应用已建立会话、相同配置的世界和刚体，`p` 是有效的驱动参数。

```cpp
#include <d6adapter/checkpoint.hpp>

d6::Joint motor;
check(motor.create(session, world, 601, nullptr, &body, p, d6::Backend::PGS));
check(motor.setBreakForce(100, 30));
check(motor.setHistoryCapacity(256));
if (world.stepSimulation(4*h, 4, h) != 4) throw std::runtime_error("step");
check(world.lastStatus());
d6::JointInfo info;
check(motor.info(info));
std::vector<d6::ImpulseSample> log;
check(motor.history(log));
check(d6::Checkpoint::save(path, world, {{101, &body}}));
check(motor.destroy());

// 在另一个世界中，101 映射到新注册的刚体，601 仍是关节 ID。
d6::Checkpoint loaded;
check(loaded.restore(path, session, nextWorld, {{101, &nextBody}}));
auto* resumed = loaded.find(601);
if (!resumed) throw std::runtime_error("missing D6");
check(resumed->setBackend(d6::Backend::TGS));
if (nextWorld.stepSimulation(h, 1, h) != 1) throw std::runtime_error("resume");
check(nextWorld.lastStatus());
check(loaded.clear());
```

- `Joint::setEnabled(false)` 暂停，`setEnabled(true)` 恢复并唤醒动态端。断裂状态独立锁存。调用 `repair()` 后按需调整阈值并启用。断裂子步记录一次反馈，后续跳过的子步不追加历史。恢复断裂状态不重复发送断裂事件。使用宿主断裂监听器时，直接引用类型可通过事件的约束指针和 `coordinate()` 匹配，稳定 ID 取 `JointInfo::id`。
- `sleep()` 让两个动态端进入休眠，清运动与待施载荷，会影响共享刚体。`wake()` 唤醒。保留其他约束、碰撞及后续载荷正常唤醒刚体的能力。`rebind(a,b)` 复用 ID 和对象，保留局部帧数值，重置角度连续性。若改绑后要求固定世界位置，用 `update` 重新传入世界帧。相同端点、外世界刚体、破坏活跃引用的重绑均会被拒绝。
- 读 `info.feedbackValid` 后使用当前反馈。`forceA/B` 和 `torqueA/B` 为两端质心处结果，`force`、`torque` 给出 A 侧关节点结果。历史中的线冲量和角冲量为两端各自的力和力矩乘以实际子步时长。另存 `hostLinearImpulse`、`hostAngularImpulse` 原始宿主值，避免混淆 SI 和 TGS 的角冲量约定。
- 历史默认关闭，容量为 0 到 65536 条。按有效子步记录，环形覆盖最早样本，读取顺序从旧到新。序列号、修订号、实际后端、时长和断裂位可供诊断。旧式直接传入 `btPhysXTgsDynamicsWorld` 的连接器缺少完整的子步结束钩子，历史和独立存档采用 `d6::World`。

## 直接坐标引用

`createReferenced` 用于需要被引用的两个 D6。普通 `create` 的连接器不提供坐标对象。配置和注册细节见 [tests/restore_coupling.cpp](../tests/restore_coupling.cpp) 与 [tests/coupling_config.hpp](../tests/coupling_config.hpp)。

```cpp
check(left.createReferenced(session, world, 701, nullptr, &a, twist, route));
check(right.createReferenced(session, world, 702, nullptr, &b, follower, route));
// gear 和 rack 二选一。follower 分别提供 Twist 或 X 坐标。
auto rc = useRack
    ? rack.setJoints(left.coordinate(), right.coordinate(), 701, 702)
    : gear.setHinges(left.coordinate(), right.coordinate(), 701, 702);
if (!rc.isOk()) throw std::runtime_error("coordinate");
```

设置传动比、帧，并把选中的宿主耦合约束注册到同一世界。按需设置其后端。直接引用以同一对象提供坐标，切换 D6 后端不更换指针。宿主仍持有引用时显式销毁 D6 返回 D6_BUSY。调用方创建的耦合应先移出世界并清除引用，再释放两个 D6。恢复得到的 `loaded.coupling(i)` 和 `loaded.find(id)` 为借用指针。由 `loaded.clear()` 按顺序释放。随后移除刚体、释放会话并卸载模块。

## 层次与实现

| 层次 | 位置 | 本次行为 |
|---|---|---|
| 约束构建 | `include/d6adapter/joint.hpp`、`src/joint.cpp`、`src/state.hpp` | 沿用外仓 7 个 Prep 单元和原始行顺序。恢复描述、局部帧、Actor/COM 偏移和相对四元数连续状态。预览不更新连续性，失败子步回到之前的半球。 |
| 后端准备 | `include/d6adapter/world.hpp`、`src/world.cpp`、`src/lifecycle.cpp` | 共用现有公共行和质量响应。切换后清除当前行批次、派生行、已施冲量与最新反馈，保留历史、ID 和未变帧的连续姿态。下次有效子步重新构行。 |
| 求解和反馈 | `src/world.cpp`、`src/lifecycle.cpp` | PGS 仍由 Bullet SI 执行，TGS 由 bullet_p 的 PhysX TGS 路径执行。宿主管理刚体、交错迭代、积分、断裂事件和写回。适配器只在成功子步结束后记账。 |
| 独立保存恢复 | `include/d6adapter/checkpoint.hpp`、`src/checkpoint.cpp`、`src/actor_state.hpp`、`src/graph.hpp`、`src/wire.hpp` | 按 ID 建立刚体映射，先恢复 D6，再绑定 Gear 和 RackAndPinion。调用宿主 `saveCouplingPhase`、`restoreCouplingPhase` 保存传动比、初始化状态、累计相位、上一角度、行程及断裂位。最后恢复约束槽位、子步余量和激活状态。 |
| 编译与复验 | `CMakeLists.txt`、`cmake/Inputs.cmake`、`tests/Tests.cmake`、`tools/accept.sh`、`tools/audit.py`、`tools/installed.sh`、`tools/check_state.py` | 新增公开头、版本、宿主头哈希和安装后独立消费检查。`tools/check_{rows,pgs,tgs,three}.py` 只更新批次前缀。 |

## 文件合同和边界

1. 独立文件魔数 `D6WIRE01`，72 字节头，内含版本、宿主精度、构行 ABI、构行标量宽度、外仓版本、长度和 CRC32。按字段小端编码，无进程指针。文件上限 64 MiB，所有关节的历史容量合计上限 262144 条。同目录临时文件写入并同步后原子替换。CRC 用于发现损坏，文件应由可信应用提供。未调用 `registerCodec()`，未改变任何宿主归档版本。
2. 使用同一批次、同一精度。保存当前世界的全部外部 D6，至少一个。传入所有涉及的刚体，允许额外注册绑定。刚体 ID 和关节 ID 各自用稳定的非零 64 位值。0 表示世界端点。绑定顺序和对象地址可以变化。已有活动恢复组时先 `clear()`，同一世界同时只允许一个恢复组。恢复到已重建的宿主场景，避免提前创建文件中的关节。
3. 保存已绑定刚体的姿态、速度、插值、激活、Bullet 力和力矩、TGS 设置等。启用 PhysX 刚体运行状态时保存休眠过滤器、保留载荷和待施一次性冲量。普通动态体、普通静态体与世界端点可用。运动学体、禁用模拟、未启用运行状态却仍持有 PhysX 力模式待处理状态等无法通过宿主公开快照还原的情况会拒绝保存。保存前可完成载荷子步或从建场时启用相应运行状态。
4. 应用负责创建相同碰撞几何、配置、非 D6 宿主约束及其内部状态，并保持这些约束原有的相对顺序。恢复检查数量、部分几何特征、质量、惯量、轴因子、过滤和运行模式等，不能仅凭外形包围盒判定几何完全相同。接触流形、求解器热启动、事件队列、宿主通知序号和整个场景都不在此文件内。下次仿真前历史可读，`feedbackValid=false`，`lastPrepared` 与 `lastRows` 返回 D6_NO_SAMPLE。
5. 文件中的耦合两端都须为由该文件管理的直接坐标引用，引用 ID 与实际指针匹配。单端、无 ID、错配 ID、跨文件借用不支持。恢复校验失败时释放本轮新注册对象并恢复绑定刚体。此机制只覆盖恢复操作，不能回退任意已执行的仿真步骤。
6. 外仓原始行保持单精度，双精度指宿主侧。扩展角按连续四元数半球追踪，相邻采样旋转须小于 π。仍使用宿主 PGS、TGS 和 Bullet 世界。外仓 TwoPhasePGS 的独立重启、缓存及回滚策略未移入。

## 复验命令和结果

正式批次 `step09-20261215-153331-final`。在 4090 执行以下命令。两条 `restore_coupling` 命令为独立测试，另可单独运行 `coupling` 检查直接读坐标、驱动传力和引用寿命。

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step09-20261215-153331-final
W="$PWD/build/$I"
R="$PWD/results/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
P=$(mktemp -d "$PWD/results/replay-XXXXXX")
for m in float double; do
  "$W/$m/lifecycle" "$SO"
  "$W/$m/coupling" "$SO"
  "$W/$m/checkpoint" "$SO" "$P/$m-joint"
  "$W/$m/runtime_checkpoint" "$SO" "$P/$m-runtime"
  "$W/$m/restore_coupling" "$SO" Gear "$P/$m-gear"
  "$W/$m/restore_coupling" "$SO" Rack "$P/$m-rack"
  "$W/$m/checkpoint_example" "$SO" write "$P/$m.d6"
  "$W/$m/checkpoint_example" "$SO" read "$P/$m.d6"
done
cat "$R/state/summary.json" "$R/audit/summary.json"
# 如需完整重新构建，指定全新批次
NEW=step09-$(date +%Y%m%d-%H%M%S)-$$
D6_RUN="$NEW" bash tools/accept.sh
bash tools/installed.sh "$NEW"
```

每个精度的专项验收结果如下。统计只计独立复验一次，未将 CTest 或开关组合重复累加。

| 来源 | 验证结果 |
|---|---|
| `tests/lifecycle.cpp` | 连接器和直接坐标对象 × PGS 和 TGS。20 个场景，8 次预期断裂。分别验证 16 N 与 4 N·m、双端动量、阈值、修复、启停、休眠、唤醒、重绑、变步长、历史覆盖、后端往返与缓存失效。 |
| `tests/checkpoint.cpp` | 正向和反向 170° 到 190°、停用、休眠、断裂共 20 份独立文件，逐一在不同对象地址上恢复并与原世界对照 8 步。参数、连续性、历史、断裂与碰撞引用状态均通过。 |
| `tests/runtime_checkpoint.cpp` | 4 份文件，32 步对照。休眠、唤醒、持续力和力矩、一次性冲量与 Bullet 外力叠加，拒绝运行模式不匹配。 |
| `tests/restore_coupling.cpp` | Gear、RackAndPinion 各 4 组。跨越 ±π 后注入约 ±1/32 的相位扰动，恢复后各续跑 24 步并切换两次后端。比较相位、残差、角冲量及两刚体运动。4 组世界另含原生 Bullet Point2Point 并核对其槽位。8 次外层 CRC 正确但内层相位无效的恢复均回滚。 |
| `examples/checkpoint.cpp` | 写进程 PGS 4 步，历史 4 条，速度 0.5。读进程恢复后无旧反馈，切 TGS 再运行 4 步，历史 8 条，速度 1。 |
| `tools/check_state.py` | 32 份双世界对照文件合计 384 步，另有 1 份跨进程示例。相同输入重复写入结果一致。9 类异常文件与异精度读取均被拒绝。 |

完整回归通过 181/181 项。独立构行库 3，单精度 43，双精度 43，关闭适配器各 1，组合构建 45，双精度 ASan/UBSan 构建 45。顺序 6 至 8 的 PGS、TGS、三方同世界混用回归通过。7,696 组输入的外部原始行与独立原仓参考逐项一致，记录与顺序 8 相同。安装目录重新链接的独立程序通过。两个原仓的运行前后清单均校验通过。

- `results/step09-20261215-153331-final/state/` 保存汇总、分精度日志、正常及故意损坏的样例。文件名后缀 `.invalid`、`.bad` 用于负向测试。
- 同批次 `audit/summary.json`、`consumer.log`、`guard.log`、`after.log`、各配置 `test.log` 和 `results.xml` 保存审计及测试输出。`rows/`、`pgs/`、`tgs/`、`three/` 保留混用回归明细。
- `D6Adapter-step09.zip` 内含本工程源码、Linux x86-64 库及程序、`evidence/` 和逐文件 SHA256 清单。
