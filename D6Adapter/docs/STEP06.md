# 顺序 6 交接与验收 · 外部 D6 与 Bullet 原生 PGS

4090 的独立工程位于 `/home/ai/wangky/physics/D6Adapter`，正式运行编号 `step06-20261215-143153-final`。宿主适配器 1.3.0，构行库 1.0.0，C ABI V1。依赖沿用顺序 1 固定的 D6 `c5565bd` 和包含原有工作区内容的 bullet_p `1840a19`。开发记录和正式结果分别保存在各自目录。两个依赖仓按只读使用。

## 结论与使用方式

六种组合都在同一 Bullet Sequential Impulse 求解组内产生了外部 D6 与原生行的共同响应。覆盖基础宿主世界的普通连接器，以及 `d6::World` 的可引用派生 D6。生产接口不安装测试观察器。关节传递和球面接触的首步数值来自同一套可执行示例。

| Bullet 原生对象 | 单步关键设置 | 同组有效行数 | 正向首步 |
|---|---|---|---|
| `btPoint2PointConstraint` | 同心，零枢轴 | D6 1，原生 3 | 从动体受力 128 N |
| `btHingeConstraint` | Z 轴铰链 | D6 1，原生 5 | 从动体受力 128 N |
| `btSliderConstraint` | X 平移与绕 X 转动自由 | D6 1，原生 4 | 从动体受力 128 N |
| `btFixedConstraint` | 局部帧为单位帧 | D6 1，原生 6 | 从动体受力 128 N |
| `btGeneric6DofConstraint` | Y 约束，其他轴自由 | D6 1，原生 1 | 从动体受力 128 N |
| 球与静态平面 | Bullet 自动碰撞，合成摩擦系数 0.5 | D6 2，法向 1，切向 2 | 法向 16 N，摩擦大小 8 N |

表中行数为本场景生成的求解行数。平面运动下两个切向方向中只有一个有非零冲量。五种关节的测试故意沿共同受限的 Y 方向加载，所以首步 Y 力相同。另用 X 向初速度和绕 X 初始角速度检查自由或受限响应，按动态类型核对具体原生对象。

1. 通过 `D6::Adapter` 链接，包含 `d6adapter/world.hpp`，按 [README](../README.md) 加载外部提供者，获得 `Session`。
2. 在同一宿主世界中注册刚体，用 `j.create(session,world,id,nullptr,&driver,p,d6::Backend::PGS)` 创建外部 D6。需要坐标引用时使用 `d6::World` 和 `j.createReferenced`。
3. 原生关节由调用方创建，连接 driver 和 follower。调用 `d6::addBulletPGS(world,native,true)` 注册并选择 SI。第三参数控制连接体之间的碰撞，默认 false。已经自行注册的对象直接调用 `world.setConstraintBackend(&native,BT_CONSTRAINT_BACKEND_BULLET)`。不要重复注册。
4. 接触场景使用独立碰撞体和实际形状，保持默认 Bullet 接触路由，不启用 PhysX 接触请求。D6 连接世界和球，球与独立地面相撞。连接处禁碰会影响直接由 D6 连接的两体，场景设计时要区分这两对关系。
5. 每个物理步只调用一次 `world.stepSimulation`。检查步数、宿主状态、`JointInfo.lastStatus` 和 `feedbackValid`。原生关节通过 `btJointFeedback` 读取两端反力，接触从流形读取法向和两侧向冲量。用完先 `world.removeConstraint(&native)`，再销毁外部句柄并移除刚体。

详见 [可执行示例](../examples/pgs.cpp) 和 [五种原生对象设置](../examples/pgs_joints.hpp)。关节句柄、动态库寿命和力矩语义继续遵守 [顺序 5](STEP05.md)。

## 1. 约束构建

使用同级外仓七个 Prep 编译单元，外部 `prepareD6Drive` 生成原始行。通过 `Joint::lastPrepared` 核对本次成功的行全部来自驱动，每个物理步每关节构行一次。示例可执行文件缺失动态库时失败退出。原生侧五种对象直接由 bullet_p 自带 BulletDynamics 静态库创建。接触点由 Bullet 碰撞分派器生成。未创建迁入的 Fixed、Revolute、Prismatic 或内置 D6 来代替原生测试对象。

原生 Generic6Dof 的 `btTranslationalLimitMotor::testLimitValue` 仅在偏移严格越界时报告违例。恰好在零间隙位置，关闭电机的被动平移限位首步会是零行。示例启用原生 Y 零速电机，最大力 1024 N，确保该轴在对齐时承载。专项测试另行关闭电机，将从动体沿 Y 偏移 1/16 m，ERP 取 0.25，验证纯被动限位也能承载。其收敛结果为 D6 冲量 3.5 N·s、原生关节对主动体的冲量 −1.25 N·s、两体速度分别 2.25 和 1.25 m/s。

## 2. 后端准备

- `src/world.cpp` 的 `addBulletPGS` 复用宿主的逐约束后端接口。先检查模拟繁忙状态、原生类型范围、是否已注册和两端所属世界，随后注册并选路。后端选择失败时撤回本次注册。重复注册返回 `D6_BUSY`，异世界端点返回 `D6_INVALID`，传入迁入对象或外部 D6 返回 `D6_UNSUPPORTED`。原生关节内存由调用者拥有。
- 外部关节与原生对象共享 `src/state.hpp` 中的刚体成员检查。继续沿用原宿主的行转换、响应和力限换算，不改变世界默认路由。原生约束的 `getInfo1/getInfo2`、法向和摩擦行均由原有 SI 准备。
- 纯 PGS 场景不启用 TGS 关节、PhysX 接触请求或 CPU 场景。此时 `btPhysXTgsDynamicsWorld::solveSingleStep` 进入 `btDiscreteDynamicsWorld::internalSingleStepSimulation`。宿主混合求解计数可能为零，不能用这个数字认定是否共同求解。

## 3. 求解与共同受力证据

[PGS 观察器](../tests/pgs_probe.hpp) 仅链接到 `native_pgs` 测试目标。它在 `solveGroup` 检查关节指针，在每轮 `solveSingleIteration` 原实现返回后、最终写回前读取行池，不增加迭代、不写速度和冲量。可运行示例始终使用世界自带的 SI 求解器。

- 以 `m_minimumSolverBatchSize=1` 分岛。要求每个步中恰有一个含外部 D6 的求解组，原生对象指针同组出现一次。原生关节行通过 `m_originalContactPoint` 核对归属，接触行通过真实流形点地址核对，摩擦行用 `m_frictionIndex` 双向关联法向行。
- 逐行检查 `m_solverBodyIdA/B` 对应的真实刚体，要求所有参与行共享同一个动态 solver body。每轮验证该体的速度增量等于各行带符号冲量之和乘逆质量。正反加载要求双方冲量从首轮到末轮均有变化，最后与 D6、原生关节和流形的实际反馈比对。全程 TGS 准备行数与交错迭代数均为零。
- 同样输入再用原装 `btSequentialImpulseConstraintSolver` 重放。每一步逐项比较 D6 与原生冲量、切向冲量、两体线速度和主动体角速度。要求精确一致。分析器再分别改坏求解组计数、共享刚体编号和冲量，三项均应被拒绝。

### 关节的解析对照

两体质量均为 1 kg。首步步长 1/64 s，初始主动体速度为零，目标位移 ±0.125 m，刚度 4096，阻尼 64，力限 1024 N。记正反向为 s，从动体初速为 u，约束后共同速度为 v。Y 向隐式驱动冲量满足 `Jd = 8s − 2v`，两体总动量满足 `2v = u + Jd`。由此得 `v = (8s + u) / 4`。下表为正向数据，原生冲量取对主动体的符号。

| 工况 | 主动体速度 m/s | 从动体速度 m/s | D6 冲量 N·s | 原生反冲量 N·s |
|---|---:|---:|---:|---:|
| 五类关节，初速为零 | 2 | 2 | 4 | −2 |
| 仅将从动体初速改为 −1 m/s | 1.75 | 1.75 | 4.5 | −2.75 |
| 移除原生关节和从动体 | 2.666667 | — | 2.666667 | 0 |

从动体初速改变后，外部 D6 的力由 256 N 变为 288 N。以双精度普通连接器的 Hinge 为例，第 0 轮累计冲量为 2.666667 和 0，第 1 轮为 3.555556 和 −1.333333，末轮为 4 和 −2。两种冲量沿同一共享刚体的 Y 方向相加，得到 2 m/s 的速度增量。

### 接触和摩擦的解析对照

首步用质量 1 kg、半径 0.5 m 的球贴静态平面。球惯量设为零以隔离平移，重力为零，D6 同时施加 X 和 Y 驱动。位置目标为 (1/16, −1/32, 0) m，刚度 512，阻尼 24。用同一 1/64 s 步长，两个方向的驱动冲量为 `(0.5, −0.25) − 0.5v`。接触约束使 Y 速度为零。

| 工况 | X 速度 m/s | D6 冲量 (X,Y) N·s | 法向冲量 N·s | 切向冲量 X N·s |
|---|---:|---:|---:|---:|
| 摩擦系数 0.5，正向滑动 | 0.25 | (0.375, −0.25) | 0.25 | −0.125 |
| 反向滑动 | −0.25 | (−0.375, −0.25) | 0.25 | 0.125 |
| 零摩擦 | 0.333333 | (0.333333, −0.25) | 0.25 | 0 |
| X 目标缩小至 1/128 m，静摩擦保持 | 0 | (0.0625, −0.25) | 0.25 | −0.0625 |

正向滑动首轮 X 速度已为 0.25 m/s，但法向和切向冲量仅为 0.166667 与 −0.083333 N·s。后续共同迭代收敛到表中数值。单看速度会漏掉这个区别。另有去除地面后的自由运动对照。

### 持续受力与宿主差异

每种组合还连续执行 128 步，在第 64 步后反向。五类关节在从动体施加 ±8 N 载荷。滚动场景改用球的真实非零惯量和向下 8 m/s² 重力，逐步核对动量、每个流形点的力臂及球的角动量变化。

**需注意的宿主行为**　在两个精度和两种注册方式下，每次 128 步滚动测试各累计出现 55 个接触点次，满足末轮法向冲量为零且切向冲量大小超过 1e−5 N·s。一个时间步可以有多个缓存点。该数值是点次，不代表 55 个不同时间步。原生 `btSequentialImpulseConstraintSolver.cpp` 在 `totalImpulse > 0` 时更新摩擦行。某缓存点在先前迭代承载、随后卸载时，会保留上一轮的累计切向冲量。

对有正法向冲量的行，观察器逐轮按 Bullet 各切向的边界检查。对卸载点，要求先前承载过、切向冲量与上一轮完全相等，并核对末轮点次与实际流形写回一致。未加观察器的原生 SI 重放也出现相同点次和冲量。此处保留原生行为，无法对这种卸载点承诺末轮仍满足以零法向力计算的摩擦上限。未修改 Bullet 求解器。

## 4. 测试、证据与交接

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step06-20261215-143153-final
W="$PWD/build/$I"
R="$PWD/results/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin

# 仅使用默认 SI 的六种可执行示例
"$W/double/pgs_example" "$SO"
# 指定一类。其他名称为 Point2Point、Hinge、Slider、Fixed、Generic6Dof 或 all
"$W/float/native_pgs" "$SO" ContactFriction
for m in float double; do
    "$C/ctest" --test-dir "$W/$m" -R '^pgs_' --output-on-failure
done
# 安装后的独立客户端，使用新的临时结果目录
bash tools/installed.sh "$I"
# 整套回归会生成新的独立运行编号
bash tools/accept.sh
```

- 正式结果目录为 `results/step06-20261215-143153-final/`。导出包中的对应目录为 `evidence/`。原始程序在 `build/step06-20261215-143153-final/`，包中可执行程序位于 `linux-x86_64/bin/{float,double}/`。在 Linux 解压后按需授予执行权限，动态库参数使用绝对路径。
- [独立复核脚本](../tools/check_pgs.py) 在新的正式批次创建 `pgs/`。每精度单次专项运行覆盖 1,598 个观察步和 1,598 个原生重放步，按每种注册 5 × 133 + 134 计。每精度导出 38 组首步逐轮记录。单精度 770 轮，双精度 1,216 轮。SI 可提前结束迭代，轮数不要求跨精度相同。
- `pgs/float.tsv` 与 `pgs/double.tsv` 中 `groups` 是本步命中外部 D6 的求解组次数，`iteration` 从 0 开始，`shared_body` 是该次求解内的动态刚体索引。编号可在不同步重用。`d6_Jx/d6_Jy`、`native_Jy`、`friction_Jx` 均为对共享主动体的累计冲量，单位 N·s。原生接触对应的 `native_Jy` 为法向冲量。`delta_vx/delta_vy` 为该体 SI 速度增量。标签 `load` 在关节组表示从动体初速 −1 m/s，在接触组表示零摩擦。持续运行的结果见各精度的 `.log` 和 `pgs/summary.json`。
- 七种构建共 85 项 CTest 执行，含不同配置的重复测试。prep 3，float 和 double 各 19，两个关闭适配器构建各 1，combined 和双精度 ASan/UBSan 各 21。消毒器检查本工程编译单元，宿主使用冻结的三份原始静态库。原始行仍为 7,696 组输入、51,319 行、1,129,018 个字段，差异 0。原始行 TSV 与顺序 5 相同。
- `audit.log`、`audit/summary.json`、`audit/*-pgs.log`、`consumer.log`、各构建的 `test.log` 和 `results.xml` 保留运行及链接检查。链接图与符号核实五类构造函数和唯一的原始 SI 实现，观察器仅进入专项测试程序。依赖检查见 `guard.log` 和 `after.log`。

### 变动清单

| 层次 | D6Adapter 内文件 |
|---|---|
| 注册及共享校验 | `include/d6adapter/world.hpp`、`src/world.cpp`、`src/state.hpp`、`src/joint.cpp` |
| 示例 | `examples/pgs.cpp`、`examples/pgs_joints.hpp` |
| 同组求解专项测试 | `tests/pgs_probe.hpp`、`tests/native_pgs.cpp`、`tests/Tests.cmake` |
| 构建、安装和复核 | `CMakeLists.txt`、`cmake/Inputs.cmake`、`tools/accept.sh`、`tools/check_pgs.py`、`tools/audit.py`、`tools/installed.sh`、`tools/check_rows.py` |
| 交接 | `README.md`、`docs/STEP06.md` |

本阶段结论适用于表中六组刚体场景和这版 CPU SI。外仓的 TwoPhasePGS、非默认求解优化和吞吐性能不属于本轮结论。已有 TGS 及三者混用基线继续回归，方式二和方式三更广泛的专项验收仍需后续执行。
