# 顺序 5 交接与验收 · 公共约束行与宿主接口

4090 上的独立项目位于 `/home/ai/wangky/physics/D6Adapter`。本次运行编号为 `step05-20261215-140530-final2`。宿主适配器 1.2.0，动态构行库 1.0.0，C ABI V1。使用新头文件重新编译 C++ 客户端，特别是使用 `JointInfo` 和 `Capabilities` 的程序。

## 选择接口

| 场景 | 世界与关节创建 | 现有求解器 |
|---|---|---|
| 外部 D6 加 Bullet 原生约束 | `Joint::create`，现有 `btPhysXTgsDynamicsWorld` 或 `d6::World` | 外部 D6 选 PGS，Bullet 原生约束选 SI |
| 外部 D6 加迁入的 PhysX 约束 | 同上 | 两者均可选 TGS |
| 三者同世界 | 同上 | 原生约束选 SI，迁入约束选 TGS，外部 D6 二选一 |
| Gear 或 RackAndPinion 要读取外部 D6 坐标 | 采用 `d6::World` 和 `Joint::createReferenced`，向宿主传入 `coordinate()` | 外部 D6 可在 PGS 和 TGS 之间切换，耦合自身单独选后端 |

两种注册共用参数、模块、构行、连续性和反馈实现。一个关节仅注册一次。新世界类继承宿主世界，沿用其碰撞对象、岛、求解器和时间推进。对同一对象不要再调用 `addConstraint`，不要另建一个镜像关节。基础世界用法见 [README](../README.md)，完整耦合用法见 [coupling.cpp](../tests/coupling.cpp)。

```cpp
#include <stdexcept>
#include <d6adapter/world.hpp>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>

// session 已加载。world 为 d6::World，a、b 已经加入该世界。
// pa、pb 为留出 Twist 自由度的 Parameters。check 检查 D6Status。
d6::Joint left, right;
check(left.createReferenced(session, world, 701, nullptr, &a, pa, d6::Backend::TGS));
check(right.createReferenced(session, world, 702, nullptr, &b, pb, d6::Backend::TGS));
const auto identity = btTransform::getIdentity();
btPhysXGearConstraint gear(a, b, identity, identity);
if (!gear.setRatio(2).isOk() ||
    !gear.setHinges(left.coordinate(), right.coordinate(), 701, 702).isOk())
    throw std::runtime_error("gear binding failed");
world.addConstraint(&gear, true);
const auto route = world.setConstraintBackend(&gear, BT_CONSTRAINT_BACKEND_PHYSX_TGS);
const int steps = route.isOk() ? world.stepSimulation(btScalar(1)/128, 0) : -1;
const auto status = world.lastStatus();
world.removeConstraint(&gear);
gear.setHinges(nullptr, nullptr);
if (!route.isOk()) throw std::runtime_error("backend selection failed");
if (steps < 0) check(status);
btPhysXTgsJointRows rows;
check(left.lastRows(rows));
d6::JointInfo info;
check(left.info(info));
// 在这里使用 rows 和 info。先检查 info.feedbackValid。
check(left.destroy());
check(right.destroy());
```

RackAndPinion 使用 `btPhysXRackAndPinionConstraint` 和 `setJoints`，第二个 D6 释放局部 X 平移。关闭时先移除耦合，再调用 `setJoints(nullptr, nullptr)`。以上两个关节的构型、驱动参数和碰撞设置见专项测试。关节参数更新和路由变更均在两次仿真调用之间进行。

## 1. 约束构建

- `D6/bullet/PhysX D6` 的七份 Prep 文件继续由独立动态库直接编译，入口为 `physxbridge::prepareD6Drive`。原始 `Px1DConstraint` 通过 `D6BatchV1` 越过动态库边界。宿主不包含外仓 PhysX 头文件。宿主为 double 时原始构行仍为 float。
- `src/state.hpp` 的 `Joint::State::emit` 统一解析两端 COM、局部帧、世界端及四元数符号。保留 `(序号, kind, axis)`、运动掩码和带符号的原始输入。零行是一次成功的构行，容量上限 20。无效输入和非法输出先报错再退出。
- 原有连接器走宿主 `btPhysXConstraintLifecycle::beginSubstep`，派生 D6 在 `d6::World::internalSingleStepSimulation` 进入宿主准备前锁定同一子步的行。TGS 类别探测和零步不调用原仓。SI 的 `getInfo1/getInfo2`、TGS 读取和步内重复读共享同一结果，迭代次数不影响构行次数。
- `Joint::lastPrepared` 复制原始输入与批次，`lastRows` 用该批次生成只读公共行副本，均不调用外仓或推进历史。`lastRows` 中的 `m_owner` 仅在关节仍注册时有效。批次、行身份和公共行按同序对应。后端内部预处理后不要凭求解器行号反推源行身份。
- `create`、`createReferenced`、`update`、`setBackend` 为提交前检查参数会单独试构行。`preview`、直接调用原始 API 或仿真外调用宿主构行虚函数也属于单独请求。`prepareCalls` 统计实际子步构行尝试，包括失败。统计时需分清预检请求和子步请求。

## 2. 后端准备

| 项目 | 接口和转换规则 |
|---|---|
| 公共行 | `src/adapter.cpp` 先检查整个批次，再写入 `btPhysX1DConstraint`。此层两端沿用源符号。普通连接器由宿主私有转换，派生入口与快照由 `detail::publicRows` 转换成 `btPhysXTgsJointRows`。最终 B 端线、角 Jacobian 各取负一次。 |
| 标志与参数 | 逐项保留几何误差、速度目标、上下界、SolveHint 和七种 Flags。按标志拆出弹簧或恢复系数与速度阈值。沿用宿主弹簧行不另开 keepBias 的约定。 |
| 帧与响应 | 保留原始几何锚点，求解时只沿 A 的锁定线轴投影，保留源 `body0_world_offset`。双端两组逆质量和逆主惯量倍率各传一次，不写回刚体质量。 |
| PGS | `btPhysXOrdinaryRigidJoint::finalizeExtensionRow` 计算实际响应、低响应处理、弹簧与恢复项，交 Bullet SI。 |
| TGS | `btPhysXTgsDynamicsWorld.cpp` 的 `appendRigidRows` 负责后端预处理和子步求解参数。外部适配层不预排序、合行或正交化。 |
| 限幅 | 公共行保留原始界。仅驱动行同时标记力限时，后端准备乘一次物理步长 dt。冲量限保持原值。TGS 位置迭代的短步长不再缩放整步限幅。 |

外仓独立求解器的非默认 preprocessing、allow_pair_reduction、omit_zero_equalities、allow_small_spring 和 allow_small_scaled_response 在当前宿主准备入口返回 `D6_UNSUPPORTED`，避免部分执行或静默丢失。测试覆盖了五项拒绝和配置不变。

## 3. 求解、反馈与错误

- 实际迭代、速度交换、积分、碰撞过滤及断裂判定均沿用 bullet_p。PGS 走 Bullet Sequential Impulse。TGS 走已迁入的刚体 TGS。适配器只在注册时选择后端并提供约束行。三者同世界由原宿主交错执行。
- 仿真结束后调用 `Joint::info`，仅在 `feedbackValid` 为真时读取反馈。只有源行指定输出时才贡献反馈。合法零行能返回有效的全零反馈。未提交、未准备、求解中或失败的样本不能当作零受力的成功求解。
- `forceA/torqueA` 和 `forceB/torqueB` 保留宿主相应端的质心载荷。对 A 端，`force = forceA`，`torque = torqueA - body0_world_offset × forceA`。倍率只作用于运动响应，不再缩放报告的载荷。`hostLinearImpulse` 和 `hostAngularImpulse` 逐项保留宿主原值。
- 当前宿主 SI 按角 Jacobian 累加再移到关节点。TGS 的 `rigidFeedback` 计算质心力矩与原始角冲量时，线性部分使用相反的叉乘次序。偏心时 `hostAngularImpulse / dt` 可能偏离关节力矩。适配器提供两个量，保留宿主断裂行为，没有改变其阈值判据。
- 构行错误向普通宿主回调传递超容量哨兵，派生注册在进入宿主求解前中止。`stepSimulation` 返回 -1，读取 `JointInfo.lastStatus`，失败的 `lastPrepared` 和 `lastRows` 保持调用方缓冲区不变。尚未构行的有效修订返回 `D6_NO_SAMPLE`。修改预检失败保留原修订、参数和路由。
- 在 `d6::World` 中同时检查 `lastStatus()`。派生对象在宿主求解前拒绝时，宿主 `getTgsStatus()` 可能仍为成功。该世界撤回本次失败子步的适配器连续性历史，使本步其他关节的样本失效，并跳过本次调用的剩余子步。原有基础世界只具备宿主回调的提交语义。没有整世界回滚，已完成的子步、时间积累、外力和其他宿主状态不承诺回退。

## 4. 坐标引用的验证结论

`btPhysXCouplingConstraint.cpp` 先检查约束类型，再将 D6 转到具体的 `btPhysXD6Constraint`。Gear 读取 `getCouplingAngle()`，RackAndPinion 的平移侧读取 `getRelativeTransform().getOrigin().x()`。这两个坐标读取点不提供可单独覆写的坐标回调。

`src/world.cpp` 中的 `Joint::State::Reference` 真正继承宿主 D6，保持基类帧和 actor/COM 偏移与外部参数同步。分别覆写 `prepareRows` 和 `getPhysXTgsJointRows` 供 SI 和 TGS 取外部行。核对中普通 custom 句柄无法绑定到任一侧，派生 D6 可绑定。切换后端不改变引用地址或注册数量。不要调用基类内建 D6 的参数设置、重绑定、复制或序列化接口来管理外部对象，外部配置以 `Joint::parameters` 为准。

- 仍被已注册耦合引用时，`Joint::destroy` 返回 `D6_BUSY`。由 `d6::World` 移除刚体或派生对象时会移除依赖它的已注册耦合，清空两端指针。耦合内存仍由应用管理。对世界以外保留的指针，调用方必须在 D6 释放前解除引用。
- 由适配器创建的两种对象在同一 `d6::World` 内共享 ID 排重。只有 custom 注册才出现在宿主 `getConstraintLifecycle().find(id)` 中。派生对象通过所属 `Joint` 获取。应用自行创建的第三方对象也应分配独立 ID。
- 在仿真回调中放弃句柄时，该步结束后调用 `Joint::collectRetired(world)` 清理。使用者负责让刚体、应用所有的耦合以及世界保持正确寿命，所有世界操作均在仿真线程串行执行。

## 5. 验收与复现

运行环境为 4090 Linux x86-64，GCC 13.3，CMake 4.4.4。两个依赖沿用顺序 1 固定的 D6 `c5565bd` 和 bullet_p `1840a19` 工作区，后者包括原有未提交内容。正式脚本在构建前后验证原仓档案、索引、工作区和 HEAD，未改动两仓及旧实验目录。

| 验收 | 覆盖范围和结果 |
|---|---|
| `tests/public_rows.cpp` | 普通连接器与派生 D6 在同一个世界内，使用分离刚体对。每精度每后端 6 组，每种注册各 49 行。应用 pre-tick 回调连续读取实际宿主行两次，再核对求解后快照、两端速度和反馈。覆盖 13 种源行、7 个标志、0 行、20 行及旋转后的部分锁定。 |
| `tests/response.cpp` | 每精度 56 个场景、280 步。两种注册，两种后端，偏心双动体，不等质量、主惯量和四项倍率，力限与冲量限、加速度弹簧、反向和输出屏蔽。步长 1/64 与 1/256，迭代 1 与 8。独立推导响应和力臂，不饱和 TGS 的解析式只用于单次位置迭代。 |
| `tests/failures.cpp`、`tests/counted.c` | 测试专用 C 代理计数，成功调用转发给真实库。每精度覆盖三种注册环境 × 两个后端。零步 0 次、三步 3 次、读快照 0 次、合法零行 1 次。源拒绝、未知位、逆序限幅、越容量和错误 ABI 分别返回对应错误，各自恢复成功。另测第二子步失败停步、非法 dt、混合注册中前一对象样本作废。 |
| `tests/coupling.cpp` | 对每类耦合分别从两个后端启动，每次切换前后各跑 3 个实际子步。改变刚体和只改变局部帧均检查几何误差，Gear 为 0.625，RackAndPinion 为 0.10。检查动力传递、扭矩、地址稳定、TGS 行数 6+5+1、已注册引用保护、ID 复用和移除清理。 |
| `examples/mixed.cpp` | 原生 P2P、迁入的 Fixed 及三者同用的两种 D6 路由，共四种组合。单、双精度每组合各 512 步，日志与顺序 1 一致。另在独立临时目录只替换注册相关的四处代码，使用安装后的派生接口重放，按精度对比两种注册的全部打印摘要，逐字节一致。该比较不代表全部内部状态位级相等。 |
| `tools/installed.sh` | 两种精度独立编译安装后客户端。持有同一坐标引用，PGS 和 TGS 各 256 步，到达位置 0.5 和 -0.25，误差均小于 0.000001。 |
| 原始行对照 | 7,696 组，7,679 组成功，17 组双方拒绝。51,319 行、1,129,018 个字段，差异 0。原始行文件亦与顺序 4 相同。单比特翻转及行序交换均能检出。 |

七组 CTest 共 57 次执行，包含跨构建重复项。prep 3，float 与 double 各 12，禁用两侧各 1，combined 和 double ASan/UBSan 各 14。消毒器作用于本工程编译单元，原宿主静态库保持原样。测试代理未进入交付库的链接。首批审计把原始行摘要也计入公共行统计，已改为按测试名、后端和行数精确检查，使用独立批次完整复跑。

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step05-20261215-140530-final2
W="$PWD/build/$I"
R="$PWD/results/$I"
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
for m in float double; do
    "$C/ctest" --test-dir "$W/$m" -R '^(public_rows|response|coupling|failures|mixed_loaded)$' -V
done
cmp "$R/rows/original.tsv" "$R/rows/external.tsv"
cmp "$R/rows/external.tsv" "$PWD/results/step04-20261215-134825-final/rows/external.tsv"
bash tools/installed.sh "$I"
bash "$R/replay-mixed.sh" "$I"
# 在新的 build 和 results 子目录复跑整个 CTest、原版行对照和依赖审计
bash tools/accept.sh
```

正式结果位于 `results/step05-20261215-140530-final2/`，安装文件位于同编号 `build` 下的 `install`。查看 `audit/summary.json`、`audit.log`、`rows/summary.json`、各构建的 `test.log` 和 `results.xml`、`consumer.log`、`replay-mixed.log` 以及 `guard.log` 与 `after.log`。导出包中对应 `evidence/`。附加重放只在临时目录生成文件，原示例不变。源文件清单在服务器的 `source.sha256`，包内完整性清单为 `SHA256SUMS`。

## 6. 文件与范围

- 公共 API 和内部实现涉及 `include/d6adapter/joint.hpp`、`include/d6adapter/world.hpp`、`src/detail.hpp`、`src/adapter.cpp`、`src/state.hpp`、`src/joint.cpp`、`src/world.cpp`。
- 构建和验收涉及 `CMakeLists.txt`、`cmake/Inputs.cmake`、`tests/Tests.cmake`、上表五个新测试文件、`examples/installed.cpp`、`tools/accept.sh`、`tools/installed.sh`、`tools/audit.py`、`tools/check_rows.py`。交接文件为 `README.md` 与本文。原 `examples/mixed.cpp` 继续作为固定对照。
- 本次验证针对当前刚体世界和世界端点。Articulation link、原仓 TwoPhasePGS 的整组速度重启和缓存、非默认预处理与消行策略、对外部关节的通用宿主序列化均不在这次接口承诺内。没有替换宿主断裂算法，也没有做吞吐量或性能等价结论。原始构行结果一致与求解轨迹逐位一致是两种不同的验收口径。
