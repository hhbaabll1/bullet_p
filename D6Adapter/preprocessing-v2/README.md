# 顺序 7 · 外部 D6 原版预处理与行映射

源码位于 4090 的 `/home/ai/wangky/physics/D6Adapter/preprocessing-v2`。以顺序 6 的 `construction-v2` 为构建依赖，使用顺序 5 的 `host-hooks-v1` 公共接口。D6 固定在 `c5565bdba89be4ca04ba24e51b066f710b6dd704`，bullet_p 固定在 `1840a19d01977375c0039163a05f7e90efe2c2f3`。旧目录全部只读。新代码和生成的绑定均在独立工程或本次构建目录内。顺序 4 的 `original-v2` 保持独立运行。

## 接入位置

| 层次 | 实现及复用 |
| --- | --- |
| 约束构建 | 顺序 6 的 `D6Build` 直接编译外部构行源码。原始行、身份、顺序、质量倍率和帧进入 `D6BatchV1`。本次不重建原始行。缓存命中时继续沿用原始批次 |
| 预处理 | 高级会话沿用 `D6Adapter/src/adapter.cpp` 的 `detail::scaled` 和 `src/policy.cpp` 的 `transform`。直接编译 D6 的 `PhysXPreprocess.cpp`、`PhysXZeroRows.cpp` 等，在当前质量与世界惯量下获得 `D6PolicyPlanV1`。保留一次预处理，禁止宿主再做同类变换。ImprovedSlerp 内部按原版对同一组三行执行两次对角化 |
| 后端准备 | [扩展脚本](src/extend.py) 只改顺序 6 在构建目录生成的私有绑定。`binding.patch` 记录顺序 6，`mapping.patch` 记录顺序 7。由 [观察器](src/host.inc) 在 PREPARED 读取真实槽位与 12 个带符号的 Jacobian 分量。宿主仍可进行必需的行排序、质量响应和时间步准备 |
| 求解与写回 | 原路径照常运行，观察器只读 AFTER 与 WRITEBACK，按物理子步、关节、批次和阶段取累计冲量。读取 `Joint::lastPlan`，通过 [投影实现](src/project.cpp) 在提供者库内调用原版 `mapD6SourceImpulses`。不调用 seed、select 或外部 solve，不重复改速度、积分或写回 |
| 标识和生命周期 | V2 的关节句柄归属世界，内部按约束对象和活动序号识别行，稳定 ID 只在当前世界内解释。函数表绑定在关节持有的会话中，不能跨库卸载保存。未启用高级策略、旧插件缺少新表或 ABI 不符时不启用观察接口 |

## 后端与边界

| 使用方式 | 外部 D6 后端 | 实际支持范围 |
| --- | --- | --- |
| 一 | Bullet SI / PGS | 与原生约束同一求解，支持四种策略，包括线性和角度交叉投影。通常只有 SINGLE |
| 二 | bullet_p 的 PhysX TGS | 与迁入约束同解。支持四种策略的可表达行，保留实际准备排序，分 POSITION 和 VELOCITY 记录 |
| 三 A | 交错世界中的 Bullet SI / PGS | 和方式一使用同一原版预处理。按交错迭代阶段取样，不把累计值相加 |
| 三 B | 交错世界中的 PhysX TGS | 与方式二相同，另有原生 PGS 参与同世界传力 |
| 原版独立后端 | 原仓 TwoPhasePGS | 独立后端已有 source、prepared、origin、index、weights、omitted 与两阶段状态。继续用 `original-v2` 接口，不替换宿主后端 |

两条 TGS 路由保留 V1 的 `mixedKinds` 拒绝逻辑。TGS 线性行从锚点重建角分量。一个活动行含异类源行时，现阶段返回 `D6_UNSUPPORTED`，不切换求解器。即使没有跨类别权重，复杂非共点投影也不能仅凭 T 推断逐行力臂与时间演化完全一致。用 `prepared` 核对实际几何。顺序 8 接手这些分量、锚点、阶段 RHS、有效质量、CFM 和实际冲量界。原仓 MLCP 专属成对消元不在这些 PGS / TGS 路由中。这里没有把本步回映当作热启动、速度重启、StoredImpulseDelta、逆换基、原版两阶段迭代或性能等价的证明。

## 读取行与冲量

1. `trace.plan.source.rows[j]` 是原始行。`mode` 可选 `D6_PRE_LEGACY`、`D6_PRE_SORT`、`D6_PRE_ORTHOGONAL`、`D6_PRE_IMPROVED_SLERP`。Legacy 保持顺序，其余按 solveHint 稳定排序。`result.sorted_to_source[k]` 给出排序后第 k 行的源序号。这里只恢复索引，不重新生成 J 或 T。
2. `desc.omit_zero_equalities=1` 才按原版精确证书省略。`plan.omitted` 的位属于压缩前的排序序列。`result.omitted_source_mask` 的位属于源序列。`sorted_to_active[k]` 为 -1 表示省略。`plan.index[i]` 和 `plan.origin[i]` 是活动行 i 的排序序号和身份，混合贡献见 `plan.weights[i][j]`。省略资格由原版构造时证明，V1 不保存被删行的权重。只传递同一插件产生且未经修改的计划。该检查不认证外来计划的来源。
3. `result.backend_to_active[b]` 和 `active_to_backend[i]` 在单个关节的准备批次内互逆。这里的槽位顺序独立于求解器的随机迭代访问次序。`trace.prepared[b]` 依次存放 A 线、A 角、B 线、B 角，B 使用宿主带符号值。`interleaved` 反映宿主钩子标志，单独出现时不能推断世界一定有两类后端。
4. `input.phases` 是位掩码。数组下标 0、1、2 分别对应 SINGLE、POSITION、VELOCITY。每阶段保留最后一次 AFTER 的累计值，实际 WRITEBACK 值见 `final_total`。以最后有效阶段计算最终冲量。`input.total` 和 `final_total` 保留 double 容器，回映遵循原版 float 精度和累加次序。超范围、非有限或非零值窄化为零时拒绝。
5. 先依槽位恢复活动冲量，再以 `λ源[j] = Σᵢ T[i,j] λ活动[i]` 回映。`result.source` 包含全部贡献。`filtered` 在活动空间先应用 `eOUTPUT_FORCE` 再回映，供对照反馈。仅按 `origin` 分配冲量或在源行上事后过滤都会丢失混合项。源行约定用 `J₀` 和 `−J₁`，力矩比较时要对齐反馈参考点。矩形和秩亏 T 均不求逆。
6. `result.transform_status` 逐项保留原版 `inspectD6ImpulseTransform` 的判断。0 只代表通过该项检查。18 表示 TransformMismatch，不能据此放行缓存复用。原版连续浮点投影可能使极小分量的相对误差过大。仅对正交化或 ImprovedSlerp 的此类结果，另行检查元数据及 J、几何误差、速度目标的前向重构残差。硬行对 J 取行内最大分量尺度，误差与目标分别检查。SLERP 仅用同组三行同一分量和加权绝对和取尺度。界限为 32 × 行数 × float epsilon，SLERP 用 3 行。`forward_residual` 记录该补充检查的最大归一误差，未进入检查时为 0。仍调用原版回映，原版复用判断保持不变。

## 调用

[C11 直接示例](tests/client.c) 使用 [d6p_query](include/d6p/map.h) 和同一提供者的 `d6policy_query`。先取得原始批次，调用一次 transform。已有计划时只需给出 `D6PInputV2` 中的位掩码、每阶段累计值和槽位排列，调用 `project` 即可。直接入口不推进世界。

[宿主接口](include/d6p/host.h) 供需要在真实世界里同步观察行映射的程序使用。安装后 `share/d6p/example/motor.cpp` 为完整的 C++17 电机示例。使用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按宿主精度链接 `D6B::Host_float` 或 `D6B::Host_double`。使用本次安装的同版 `libD6Build.so.2`，勿叠加其他版本的适配器、Dynamics 或原仓 Bullet。下例假设已获取 `D6X_ADVANCED` 会话并创建关节。

```cpp
D6PHostV2 mapper{};
D6Status rc = api.extension(session, D6P_EXT_HOST, D6P_ABI_V2, sizeof mapper, &mapper);
if (rc != D6_OK) return rc;
D6XStepV2 step{D6X_ABI_V2, sizeof step, 1, 0, 1.0/128};
D6PTraceV2 trace{};
rc = mapper.step(world, &step, sizeof step, &joint, 1, &trace, sizeof trace, 1);
if (rc != D6_OK) return rc;
// trace.plan, trace.input, trace.result, trace.prepared, trace.final_total
```

本次调用已推进世界，勿在同一物理步再调用 `host.step`。不读映射时继续用原接口。多关节输出按子步优先、请求顺序次之，容量按记录数传入。一次请求需要临时存放完整输出，长运行按小批次调用。`substep` 从 1 开始，`completed` 为该关节累计完成计数。合法空批次返回成功且 `sampled=0`。禁用、已断裂、失效句柄、重复条目、容量不足等在请求前检查。错误时不发布半份输出。求解后出现无采样或校验错误时，已完成的物理步不会回滚。

## 构建与复验

依赖 4090 已封存的原仓、顺序 1 独立原版静态库、顺序 5 安装目录、顺序 6 源码与既有宿主库。链接路径见 [CMake](CMakeLists.txt)。更换服务器时还需同版宿主依赖，安装包未打包整套物理引擎。使用新目录，避免复用旧的构建副本。

```bash
A=/home/ai/wangky/physics/D6Adapter
run=step07-check-$(date +%Y%m%d-%H%M%S)
bash "$A/preprocessing-v2/tools/test.sh" "$A/results/$run" "$A/build/$run" normal
bash "$A/preprocessing-v2/tools/test.sh" "$A/results/$run-san" "$A/build/$run-san" sanitized
```

[复验脚本](tools/test.sh) 生成对照数据后运行 CTest、原版构行、全量回映、双精度与单精度回放。normal 另测安装消费与 V1 重链接。sanitized 使用 ASan 和 UBSan 检查本批编译单元，预编译原版静态库保持原样。结果内 `results.xml`、`corpus.log`、`routes_float.csv`、`routes_double.csv`、`oracle.log` 和 `commands.log` 分别保留用例、数值、路由和命令。路由 CSV 的 1、2、3、4 对应方式一、二、三 A、三 B。fixture 0 为线性锁和限位，1 为 SLERP，2 为共点角度锁与线性锁，3 为带偏移的混合投影。每个场景分别运行观察开和关两个世界。原版对照、构行回放与路由验收存在重叠，不能相加当成场景数。
