# 顺序 8 · 外部 D6、原生 Bullet 和迁入 PhysX 的三方同世界求解

服务器工程为 `/home/ai/wangky/physics/D6Adapter`。使用顺序 1 固定的 D6 `c5565bd` 和 bullet_p `1840a19` 及其在用工作区。适配器工程版本 1.5.0，构行库 1.0.0，C ABI V1。两个原仓只读。方式一和方式二的专用报告见 [STEP06](STEP06.md) 和 [STEP07](STEP07.md)。

## 结论与使用

| 路由 | 外部 D6 | Bullet 原生关节 | 迁入的 PhysX 关节 |
|---|---|---|---|
| 组合 A | PGS | PGS | TGS |
| 组合 B | TGS | PGS | TGS |

两种组合均已运行。每次仿真只创建一个世界。示例 [examples/three.cpp](../examples/three.cpp) 使用原生 Point2Point 和迁入的 Fixed。测试另用原生 Fixed 检验同时传递力和力矩。

```text
世界端 ── 外部 D6 ── A 共享主动体 ── Bullet 原生关节 ── B 从动体
                         └──── 迁入 PhysX Fixed ─── C 从动体
```

下文的刚体 A、B、C 由位置确定，与组合名称无关。三体初始同心、各 1 kg、各轴主惯量均为 1 kg·m²，关闭重力和碰撞，以隔离关节作用。世界端不增加动态刚体。

1. **约束构建**　外部 D6 调用 `Joint::create`，需提供坐标时调用 `createReferenced`。同一物理子步只提交一批有效行。原生侧直接创建 `btPoint2PointConstraint` 或 `btFixedConstraint`。迁入侧使用 `btPhysXFixedConstraint`。外部 D6 保持原始构行和 V1 转换规则，未复制外仓的求解器。
2. **后端准备**　用 `addBulletPGS` 和 `addPhysXTGS` 注册两侧关节，外部 D6 创建时指定 `Backend::PGS` 或 `Backend::TGS`。三方注册后用 `motor.setBackend(...)` 在两次步进之间切换，其他关节的路由、句柄 ID 和宿主对象地址保持不变。修改会预检新配置。成功后修订号递增，旧反馈和行样本失效。零子步不提交新行，求解中请求切换会收到 `D6_BUSY`。
3. **求解**　使用一个 `d6::World`，它继承 `btPhysXTgsDynamicsWorld`。调用方每帧施加一次持续载荷，再调用一次 `world.stepSimulation(4*h,4,h)`。每个 h 是独立物理子步。宿主负责交错迭代、速度交换、积分、反馈和载荷清理。检查返回步数、`world.lastStatus()`、`world.getTgsStatus()` 以及 `JointInfo.feedbackValid`。多子步调用返回句柄的最后一步反馈，累计冲量必须使用逐子步的反馈计算。示例中三个阶段各 4 步，切换两次，构行计数依次为 4、8 和 12。

### 复用的代码位置

- `D6Adapter/src/world.cpp` 的共享注册、`World::internalSingleStepSimulation` 与 `src/joint.cpp` 的切换和状态查询已经支持三方组合。沿用公共接口、行转换和失败处理，生产代码无需新增求解分支。方式三的可执行入口在 [examples/three.cpp](../examples/three.cpp)。
- `bullet_p/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp` 中，`solveSingleStep` 将各关节送进其指定后端，按迭代预算推进。`btPhysXTgsBulletSolver` 在 PGS 后将初始速度、外载增量和迭代增量发布给刚体，TGS 完成后导回更新的速度与位姿。对 TGS 管理的刚体，宿主在 SI 准备时临时清除已计入的外力与力矩，随后恢复。
- `bullet_p/src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp` 负责原生 SI 迭代及其写回。`bullet_p/src/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp` 负责固定步长调度、运动状态同步与整帧载荷清理。测试不手动调用第二次求解、积分、清力或写回。

## 如何核对行归属与速度交换

专项场景沿 X 轴驱动。Point2Point 只传直线载荷，因此配一条 X 驱动行。两个 Fixed 的测试另有一条 Twist 驱动行。每个原生行必须命中真实 owner 和同一份 A 刚体槽。TGS 行数从世界准备计数器读取，结合每个对象的实际路由、构行记录、反馈和速度变化验证。

| 受测组合 | PGS 行 | TGS 行 |
|---|---:|---:|
| Point2Point，组合 A | 3 + 1 | 6 |
| Point2Point，组合 B | 3 | 6 + 1 |
| 原生 Fixed，组合 A | 6 + 2 | 6 |
| 原生 Fixed，组合 B | 6 | 6 + 2 |

[观测器](../tests/three_watch.cpp) 仅在 `three_observed` 中使用 GNU 链接包装，记录内部 SI 的真实 `solveSingleIteration` 调用。每次都转发原调用一次，记录 SI 入口和出口的三体线速度、角速度，校验行归属、端点和输入对象。TGS 引起的变化由本轮 SI 出口和下轮 SI 入口之差得到，末轮用物理子步结束时的速度闭合。若 TGS 多一轮，末段包含剩余的 TGS 轮次。无观测程序 `three_replay` 用相同输入和原始库重放，核对每步打印的位姿、速度、受力及行数。

例如双精度配置 17 的首步，组合 B 中原生 Fixed 先处理 A 和 B，TGS 再处理 A、C 和外部 D6。单位为 m/s。

| 同一物理步内的边界 | A | B | C |
|---|---:|---:|---:|
| 第 1 轮 PGS 前 | 0.0078125 | −0.015625 | −0.0390625 |
| 第 1 轮 PGS 后 | −0.00390625 | −0.00390625 | −0.0390625 |
| 第 2 轮 PGS 前 | 0.103515625 | −0.00390625 | −0.021484375 |
| 第 2 轮 PGS 后 | 0.0498046875 | 0.0498046875 | −0.021484375 |

第一轮 PGS 没有改变 C。两轮 PGS 之间 B 的速度保持不变，A 和 C 经 TGS 更新。第二轮 PGS 将 A 收到的速度增量传给 B。测试对全部物理步独立核算两侧增量及总动量。

## 受力、切换与写回

- 典型满载工况中，外部 D6 沿 X 施加 16 N，Twist 施加 4 N·m。三体另受 (+1, −2, −5) N 和 (+0.5, −0.5, −1) N·m。单位质量和惯量下，三体合计速度增量应为 10/128 m/s，合计角速度增量应为 3/128 rad/s。逐体核对时，共享体的增量由外载加驱动再减去两从动体的关节反力得到。两个从动体分别按各自外载和反力验算。
- 对照工况逐侧移去载荷、交换两侧载荷、移去全部额外载荷、反向加载。另做未触发线性限幅的速度伺服。改变负载会改变外部 D6 的驱动力和两个从动体的速度。连续测试在第 17、33、49 步前切换，分别从 A 和 B 起步。第 33 步同时反转驱动与外载。
- 一次推进四个子步对比单步重复四次。前者每帧施加载荷一次，后者逐次重施。每种配置各运行 64 个物理子步。对比全部边界速度、位姿、各关节反馈、逐轮数据，并检查本次调用后外载已清空。
- 时间步 h 为 1/128 s。前 8 个位置轮次各用 h/8 及该轮 TGS 完成后的速度重建位移。用单轴角速度重建转角，再用刚体四元数独立核对。其余 2 个速度轮次不可再次积分。关闭运动状态插值延迟，固定步长无余时，逐个比较应用 `btMotionState` 接收的位姿与对应子步的实际位姿。零步调用可导致显示同步，不计入物理步数。

## 正式结果

单、双精度各运行 32 组。配置编号按以下位相加，未置位表示表中的另一种设置。

| 位值 | 置位 | 未置位 |
|---|---|---|
| 16 | 原生 Fixed，同时施加力和力矩 | 原生 Point2Point，直线受力 |
| 8 | createReferenced | create |
| 4 | 启用宿主原生 float 运算选项 | 宿主精度运算 |
| 2 | 先迁入 Fixed，再原生，最后外部 D6 | 先外部 D6，再原生，最后迁入 Fixed |
| 1 | 由组合 B 开始 | 由组合 A 开始 |

每组含 10 个单步工况和两段 64 步序列，共 138 步。默认 PGS 和 TGS 各 10 轮。另有 PGS 12 轮、TGS 10 轮的 longSI 以及 PGS 9 轮、TGS 10 轮的 longTGS。逐步检查交错轮数等于实际重叠的预算。

| 每种宿主精度各自的观测结果 | 组合 A | 组合 B |
|---|---:|---:|
| 物理子步，按该步实际 D6 后端分组 | 2,208 | 2,208 |
| 准备的 PGS 关节行 | 13,248 | 9,936 |
| 准备的 TGS 关节行 | 13,248 | 16,560 |
| 同时执行两侧的迭代轮数 | 22,064 | 22,064 |

每精度共 4,416 个观测子步，另用未包装的 SI 实现重放 4,416 步。44,192 次 SI 迭代中有 44,128 轮交错。每精度 192 次成功切换，批量步进和单步重放逐一对应 2,048 个物理子步。上述统计不再叠加不同构建的重复运行。

| 误差峰值 | float | double |
|---|---:|---:|
| 外载对应的初始速度增量 | 5.96e−8 | 2.98e−8 |
| 逐体线动量或角动量平衡 | 3.95e−7 | 3.76e−7 |
| PGS 反馈与速度增量 | 1.56e−7 | 5.10e−12 |
| TGS 反馈与速度增量 | 3.73e−7 | 3.76e−7 |
| 重建的轴向位移或转角 | 3.47e−8 | 3.08e−8 |
| 三体间的轴向位置差，m | 5.06e−4 | 5.06e−4 |
| 三体间的角度差，rad | 7.62e−5 | 7.62e−5 |

各类峰值来自不同测试步。线性量和角向量各自验算，表中合列项展示两个数值的较大者。双精度统计同时包含原生 float 运算开关的两种设置，外部 D6 原始行仍以 float 构建。

双精度配置 16 和 17 的满载正向首步如下。外部驱动在两条路径都产生相同的限幅力及力矩。有限轮交错时，反力分配和未限幅的伺服响应受驱动所在后端影响。两种组合分别满足动量和积分检查，不要求跨后端轨迹相等。

| 首步测量 | 组合 A | 组合 B |
|---|---:|---:|
| 外部 D6 力 / 力矩，N 与 N·m | 16 / 4 | 16 / 4 |
| 原生 Fixed 从动端力 / 力矩 | 5.33335 / 1.50000 | 5.29136 / 1.48951 |
| 迁入 Fixed 从动端力 / 力矩 | 8.33333 / 2.00000 | 8.35432 / 2.00525 |
| 另测未限幅伺服，空载 → 有载，N | 95.99991 → 97.49982 | 103.66992 → 105.37999 |

[独立核算](../tools/check_three.py) 读取每个 SI 边界，复算外载、各自冲量、共享速度、积分和后端路由。分别在内存中改错行归属、从动体速度、位移，三种错误均被检出。正式的 TSV 保留原始记录。

## 运行命令和证据

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step08-20261215-151638-final
W="$PWD/build/$I"
R="$PWD/results/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
"$W/double/three_example" "$SO"
"$W/double/three_replay" "$SO" A
"$W/double/three_replay" "$SO" B
"$W/double/three_observed" "$SO" all
cat "$R/three/summary.json"
for m in float double; do
    "$C/ctest" --test-dir "$W/$m" -R '^three_' --output-on-failure
done
# 安装后独立编译示例，自动创建新的 consumer 目录
bash tools/installed.sh "$I"
# 完整验收，使用新运行编号并保留之前结果
bash tools/accept.sh
```

- 正式结果为 `results/step08-20261215-151638-final/`，交付包的对应位置为 `evidence/`。可执行程序在包内 `linux-x86_64/bin/{double,float}/`，运行时传入解压后 `linux-x86_64/lib/libD6Prep.so.1.0.0` 的绝对路径。专项参数 A、B 控制起始路由，连续序列包括双向切换。追加 `--trace` 输出逐步数据。
- `three/summary.json` 记录汇总。`three/*-steps.tsv` 记录三方反馈、总外力、速度和位姿。`three/*-rounds.tsv` 给出 SI 每轮的入口和出口速度。用 config、trial、step 关联两个表，step 从 1 开始，round 从 0 开始。feedback 的 A、B、C 列依次对应外部驱动在共享体上的作用、原生关节在 B 上的作用、迁入关节在 C 上的作用。`three/*-proof.log` 是每组受力摘要，`three/*-stock.log` 保存完整无观测重放。
- 七种构建累计 153 项 CTest，含不同配置下重复执行的测试。prep 3，float 和 double 各 36，关闭适配器的两种构建各 1，combined 与双精度 ASan/UBSan 各 38。消毒器覆盖本工程编译单元，宿主静态库沿用冻结版本。方式一六组 PGS 及方式二九组 TGS 继续回归。原始行检查覆盖 7,696 个输入、51,319 行和 1,129,018 个字段，差异为零，外部原始行记录与顺序 7 逐字节一致。
- `audit.log` 与 `audit/summary.json` 包含构建隔离、插件导出和链接核验。`consumer.log` 是独立安装示例的输出。原仓状态对照见 `guard.log` 和 `after.log`。观测器仅适配已冻结的 GNU/Linux 符号，生产库、示例和无观测重放均不包含此包装。

### 文件变动与边界

| 用途 | D6Adapter 内文件 |
|---|---|
| 三方接入和动态切换示例 | `examples/three.cpp` |
| 场景、状态和独立物理核算 | `tests/three.cpp`、`tests/three_state.hpp`、`tests/three_balance.hpp` |
| 测试专用逐轮观测 | `tests/three_watch.hpp`、`tests/three_watch.cpp` |
| 构建和测试注册 | `CMakeLists.txt`、`tests/Tests.cmake` |
| 执行、记录和安装验证 | `tools/check_three.py`、`tools/accept.sh`、`tools/audit.py`、`tools/installed.sh` |
| 现有验收器的批次编号 | `tools/check_rows.py`、`tools/check_pgs.py`、`tools/check_tgs.py` |
| 接手说明 | `README.md`、`docs/STEP08.md` |

三个基本使用方式已打通。本步专项覆盖同心刚体的直接关节传力。测试沿 X 轴隔离直线和扭转，示例另沿 Y 轴驱动。三方同时含接触、偏心多轴运动、长链与 Articulation、跨场景保存恢复以及与外仓 TwoPhasePGS 的等精度性能比较留给后续专项。此次结论不包含这些场景或加速承诺。
