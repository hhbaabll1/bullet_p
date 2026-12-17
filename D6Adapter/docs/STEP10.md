# 顺序 10　外部 D6 高级策略与性能验收

本批次为 `step10-20261215-080611Z-final`，工程位于 4090 的 `/home/ai/wangky/physics/D6Adapter`。适配器版本 1.7.0。外部 D6 版本 `c5565bd`，宿主版本 `1840a19` 及顺序 1 固定的未提交工作区。两个依赖仓保持只读。请使用同一批次的公开头和相同精度的静态库重编 C++ 调用方。

## 逐项结论

“普通 PGS”表示宿主实际走应用可替换的 Bullet SI 求解器。“交错 PGS”表示宿主在混合求解时内部创建的 SI 求解器。是否经过外部求解器由宿主实际调度决定。选择 PGS 这个枚举本身不能保证热启动可用。

| 能力 | 宿主实际接入 | 原版保留及边界 |
|---|---|---|
| Legacy | 高级会话使用原版恒等变换，保留原始次序 | 基础会话保持顺序 9 的默认行为。TGS 内部还有固定排序。 |
| SortOnly | 原版稳定按 solveHint 排序，输出 origin 和单位排列矩阵 | 顺序只保证到宿主准备入口。 |
| HardOrthogonalize | 原版按缩放质量及世界逆惯量平方根执行硬行正交化，PGS 和可表示的 TGS 行均通过 | TGS 从锚点重建线性行角分量，跨线性与角度的非零投影在该后端明确返回 D6_UNSUPPORTED。 |
| ImprovedSlerp | 利用原版两次 SLERP 对角化及硬行投影，保留旋转后的 Jacobian、几何误差、速度目标、行身份和权重 | 保留外仓 5.6.1 对 angular1 倍率的特殊度量。宿主不重复正交化。 |
| JointMassScale | 使用已有两端线性、角度倍率和公共响应，TGS 与 SI 各自只在后端换算物理响应一次 | 高级会话要求动态端轴因子全 1，非均匀质量与主惯量受支持。构行和换基均为原仓 float。 |
| 微小弹簧 | 通过原版 computeD6DriveConstants 与 inspectSpringAssembly 做有限值和正规系数检查。实际求解仍用对应后端的弹簧律 | `allow_small_spring` 显式打开。未启用、零、非正规或溢出的系数不作为有效微小系数放行。 |
| 微小缩放响应 | `createReferenced` 的 PGS 覆盖 finalizeExtensionRow。常规行直接走父类，微小行复核实际 SI 响应、速度、时间步和力限后写回系数 | `allow_small_scaled_response` 只放行未缩放响应高于 float epsilon、缩放响应正规为正且倒数有限、倍率可表示的情形。普通连接器、TGS、零质量响应和失真倍率拒绝真实微小行。 |
| 零行省略 | `omit_zero_equalities` 调用原版 compactD6ZeroEqualities，记录省略掩码和压缩前索引，矩形映射保留全部源列 | 只有满足源证书的精确冗余硬等式才省略。矩形测试用受控行验证，普通 D6 未声称能自然生成这些案例。空批次保持合法，微小响应不当作零。 |
| ImpulseSnapshot | 原版 buildD6ImpulseSnapshot 按 T 的转置回映。外部普通 SI 可读取两种 D6 注册的逐行总冲量。直接引用的 PGS 另可通过虚函数获取交错求解的最终逐行观测 | 单阶段只填速度槽，位置槽为零。原版独立程序测试真实双阶段快照。TGS 和交错连接器的聚合力不用于反推行冲量。 |
| ImpulseReuse | 原版 capture 和 predict 函数检查 ID、修订号、连续子步、dt、质量、行语义、限位区域和基，按当前限幅夹取 | 只在成功子步提交。改参、切后端、重绑、停用、断裂、失败、跳步、恢复都会阻止旧种子直接复用。 |
| Warm Start | 普通 SI 的派生求解器在 setup 完成后同时提交行冲量和两端速度增量，finish 前读取真实最终冲量。连接器和直接引用均验证 | 需在世界创建后显式安装。交错 PGS 和 TGS 未开放等效注入点，继续冷启动。原生 Bullet 的接触热启动仍由宿主管理。 |
| Velocity Restart | 未在宿主模拟整组阶段重启 | 独立 TwoPhasePGS 执行原版两阶段重启，直接检查两个阶段首轮种子和速度。 |
| Prepared Basis Change | 原版混合方阵和矩形换基、源语义检查、当前限幅和拒绝状态均通过 C 扩展接口开放。普通 SI 走同一候选生成器 | 换基只允许能表示旧源冲量的基。移动基预测由低层接口的独立开关控制，世界自动热启动默认不打开移动预测。 |
| StoredImpulseDelta | 宿主无公开的逐次迭代已存冲量差更新接口，能力查询为 false | 原版独立运行普通和 stored-delta 核，检验小增量舍入差异。 |
| TwoPhasePGS | 与宿主进程隔离 | 独立链接原仓桥和原仓 FP32 Bullet，8 组开关组合。原版求解器不参与 bullet_p 同世界求解。 |
| 回滚及失败保护 | 候选在临时速度增量中整组检查，失败时不注入。步失败清除当前外部准备结果与缓存，回退本子步的四元数连续性。独立文件恢复失败沿用顺序 9 回滚 | 宿主没有完整物理步事务接口，已写回刚体、已发出的事件等不承诺回滚。原版程序另外验证第二个子步 postTick 失败的公共步回滚与冷重试。 |
| 对向限位约简 | `allow_pair_reduction` 在宿主高级入口明确拒绝 | 该策略依赖原仓 MLCP 矩阵，未经证明时保留两条约束，不用单个锁定行替代。 |

## 使用及兼容性

`module.acquire(session)` 保持原有 V1 构行合同及基础路径。通过 `module.acquireAdvanced(session)` 选择新扩展，会话持有动态库寿命。旧库缺少第二个入口时仅拒绝高级请求。基础入口为 `d6prep_query@@D6PREP_1.0`，新增 `d6policy_query@@D6POLICY_1.0`。公开头在 `include/d6adapter/`，不跨库传递 PhysX、Bullet、STL 对象或异常。

下例假定 `module` 已打开、`world` 为新建的 `d6::World`，`check` 检查 D6Status。完整示例见 [advanced.cpp](../examples/advanced.cpp)。

```cpp
d6::Session session;
check(module.acquireAdvanced(session));
d6::Capabilities caps;
check(d6::capabilities(session, caps));
check(world.enablePgsCache());
world.getSolverInfo().m_solverMode |= SOLVER_USE_WARMSTARTING;
d6::Parameters p;
check(d6::Parameters::defaults(session, p));
p.desc.preprocessing = D6_PRE_ORTHOGONAL;
p.desc.omit_zero_equalities = 1;
check(p.setDrive(d6::Drive::X, {0,128,16,0,1}));
p.useForceLimits(true);
check(p.setTarget(d6::identityPose(), {8,0,0}, {0,0,0}));
d6::Joint joint;
check(joint.create(session, world, 601, nullptr, &body, p, d6::Backend::PGS));
if (world.stepSimulation(2*h, 2, h) != 2) throw std::runtime_error("step failed");
check(world.lastStatus());
D6PolicyPlanV1 plan;
check(joint.lastPlan(plan));
d6::CacheInfo info;
check(joint.cacheInfo(info));
check(joint.destroy());
```

- 仅需高级预处理时省略 `enablePgsCache()`。该方法要求注册约束和首次步进之前调用，拒绝覆盖应用自有求解器。启用后仍由 Bullet 进行 PGS 迭代，热启动应用原版预测出的限幅种子。清除 `SOLVER_USE_WARMSTARTING` 可关闭注入。原版候选按完整种子使用，未套用接触专用的缩放权重。
- `lastPrepared` 为原始未变换行，`lastPlan` 保存源批次、活动行、矩阵 T 和分类。`lastRows` 为转换成宿主端点符号后的行，未进行时间步限幅。后端准备时力限只乘一次 dt。预览和检查均不消费连续角度或下一步缓存。
- `CacheInfo::captured` 为允许复用的行数，`seeded` 为实际注入的非零行数，`maxSeed` 为最大绝对值。`admission` 表示原版候选准入结果。读取 `lastImpulseSnapshot` 观察已完成的逐行结果，`lastImpulseCache` 只读可进入下一次预测的历史。无公开记录返回 D6_NO_SAMPLE。交错 PGS 的直接引用观测不自动带到下次普通 SI。 `history()` 仍单独存储质心力和力矩等反馈。
- 低层 `session.policy()` 返回借用函数表。只能传入同源受信任的原始行和一致的准备时质量参数，不能用任意篡改后的矩阵代替构行证明。使用独立 `D6ReuseContextV1` 时由调用方维护 owner、epoch、revision 和 substep，瞬移或重建时要换 epoch。世界自动缓存将寿命限定在关节对象内。保存恢复保留参数与诊断历史，新进程首次求解不携带热启动冲量。

## 修改位置

| 层次 | 文件 |
|---|---|
| 外部构行与扩展 ABI | `include/d6adapter/{module.hpp,policy.h,reuse.h,advanced.h}`、`src/{loader.cpp,policy.cpp,policy_rows.hpp,reuse.cpp}`、`cmake/exports.map` |
| 后端准备与注册 | `include/d6adapter/{adapter.hpp,joint.hpp}`、`src/{adapter.cpp,advanced.cpp,parameters.cpp,joint.cpp,state.hpp}` |
| 求解及反馈 | `include/d6adapter/world.hpp`、`src/{world.cpp,si.cpp}` |
| 构建和输入校验 | `CMakeLists.txt`、`cmake/Inputs.cmake`、`tests/Tests.cmake` |
| 应用与专项测试 | `examples/advanced.cpp`、`tests/{policy_host,policy_oracle,reuse,warm,limits_policy,original_two_phase}.cpp` |
| 验收与文档 | `tools/{accept.sh,installed.sh,audit.py,check_advanced.sh}`、`tools/check_{rows,pgs,tgs,three,state}.py`、`README.md`、`docs/STEP10.md` |

动态库直接编译原版 7 个 Prep 单元和新增的 9 个原仓策略实现，即 PhysXPreprocess、PhysXZeroRows、PhysXRowResponse、PhysXSpringAssembly、PhysXImpulseSnapshot、PhysXImpulseReuse、PhysXMixedImpulseBasis、PhysXPreparedImpulseBasis、PhysXPreparedImpulseReuse。两个原始项目的文件不复制进适配器源码。

## 运行与复验

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step10-20261215-080611Z-final
W="$PWD/build/$I"
R="$PWD/results/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
P=$(mktemp -d "$PWD/results/replay10-XXXXXX")
"$W/original_two_phase"
"$W/policy_oracle" "$SO"
for m in float double; do
    "$W/$m/policy_host" "$SO"
    "$W/$m/reuse" "$SO"
    "$W/$m/warm" "$SO"
    "$W/$m/limits_policy" "$SO" "$P/$m"
    "$W/$m/advanced_example" "$SO"
    taskset -c 2 "$W/$m/advanced_example" "$SO" --bench
done
cat "$R/audit/summary.json" "$R/advanced/summary.json"
# 完整重跑并验证安装目录
NEW=step10-$(date +%Y%m%d-%H%M%S)-$$
D6_RUN="$NEW" bash tools/accept.sh
bash tools/installed.sh "$NEW"
```

## 验收明细

- CTest 共 202/202 通过。构行库 4，单精度 48，双精度 48，关闭适配器各 1，组合构建 50，双精度 ASan/UBSan 50。高级动态库单独加载时只需要标准运行库。安装后重新编译示例并比对运行结果。
- 原版独立预处理对照 336 组，1,068 条活动行，4,740 个权重，包含精确消行与必须保留的反例。原始构行对照 7,696 组输入，51,319 行，1,129,018 个字段，无差异。外部原始行记录和顺序 9 逐字节相同。
- 各宿主精度的四策略实际求解 32 步，PGS 到 TGS 成功切换 16 次，拒绝 2 个不可表示的投影。热启动 42 步，包含对调外部关节与原生 Point2Point 注册顺序的单轮冷热对照。外部缓存覆盖方阵、矩形、换基、两阶段限幅、单阶段和 26 项拒绝。微小系数覆盖两种注册及两个后端的 8 个开关组合，另验证微小响应、dt 改变、瞬移、关闭热启动和恢复冷启动。
- 独立 TwoPhasePGS 通过热启动、速度重启、StoredImpulseDelta 的 8 种组合，每种核查 12 次迭代入口及故障回滚。另运行原版精确构建的 8 个专项程序和 4 种示例模式。测试程序单独链接原版桥和原版 Bullet，链接映射可在 `advanced/` 核对。
- 顺序 6 的 6 种 Bullet 原生组合、顺序 7 的 9 种迁入约束组合、顺序 8 的三方 A/B 和切换、顺序 9 的生命周期与存档全部重跑。每种精度下全 TGS 的 4,820 步观测没有 SI 约束行或场景回退。三方 4,416 步观测与无观测的独立程序对照一致，包含 192 次切换。每种精度存档恢复对照 384 步，8 次损坏耦合相位恢复正确回滚。

## 性能与复用条件

原版 `PhysXBridgePgsBenchmark` 采用顺序 1 的程序和参数，在 CPU 2 上测量。32 个首步单元和两轮各 96 个运行单元的非计时字段全部匹配顺序 1，包括状态校验值、复用率和种子行数。每轮常规运行各完成 12,961,968 次内部检查，失败为零。原版执行和宿主执行的算法及场景配置不同，不可直接比较它们的耗时。

宿主另建一个可复验的固定工作量场景。16 个互不接触的动态体，各有一个饱和线性驱动和两行角锁定。每步 1/128 秒，12 次 SI 迭代预算，预热 16 步，每轮取 7 组各 128 步的中位数。表内每项分别给出两轮实测，每个值代表整个世界单步的微秒数。三种模式最终速度均为 114，高级热启动模式最后一步实际注入 16 条非零种子。

| 宿主 | 默认路径 | 高级预处理、冷启动 | 高级预处理、热启动 |
|---|---:|---:|---:|
| float | 67.70 / 67.96 | 107.84 / 105.75 | 218.11 / 205.74 |
| double | 80.77 / 77.83 | 120.84 / 116.39 | 224.55 / 218.50 |

此例中固定成本较高，未观察到热启动加速。预处理、逐行映射、候选准入和速度试算都会增加工作量。单轮耦合测试证明播种确实改变首轮传力。实际项目应以相同残差目标测量迭代收敛和总时长。基础会话不分配高级行与缓存对象，默认世界不安装缓存求解器。需要改善有限迭代下的收敛时再测试高级选项。

## 证据目录

正式结果在 `D6Adapter/results/step10-20261215-080611Z-final/`。原始实验和前序批次均保留。

- `advanced/` 下的 `oracle.log`、`two_phase.log`、链接映射、`commands.txt`、`original.sha256` 和 `summary.json` 用于审核独立程序及依赖。
- 同目录的 `first.csv`、`run1.csv`、`run2.csv` 为原仓结果。`float-1.csv`、`float-2.csv`、`double-1.csv`、`double-2.csv` 为宿主计时。
- `audit/summary.json`、`consumer.log`、`guard.log`、`after.log`、各构建的 `test.log` 和 `results.xml` 记录完整测试与只读检查。`rows/`、`pgs/`、`tgs/`、`three/`、`state/` 延续顺序 6 至 9 的明细。
- `D6Adapter-step10.zip` 包含工程、Linux x86-64 可执行程序与库、`evidence/` 及 SHA256 清单。
