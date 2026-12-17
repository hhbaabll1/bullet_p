# 顺序 7 · 外部 D6 与迁入的 PhysX 约束共同使用 TGS

本批次在 4090 的 `/home/ai/wangky/physics/D6Adapter` 内完成。适配器版本 1.4.0，提供者 1.0.0，C ABI V1。沿用顺序 1 的 D6 `c5565bd` 与 bullet_p `1840a19` 及其冻结工作区，宿主依赖包含原有未提交修改。安装包保留外部接口的源码、Linux x86-64 库、示例、测试数据和许可证。两个原仓继续只读。

## 验收结论

九种组合逐个使用同一个世界、同一个物理步，外部 D6 与受测对象经共同的动态刚体传力。每个宿主精度有 9 种场景 × 2 种注册 × 2 种运算设置，共 36 组。每组包括独立对照工况。无观测重放和观测版使用相同的场景源码、输入和冻结静态库。

| 受测对象 | 同一步的 TGS 1D 行总数 | 每组步数 | 核对重点 |
|---|---:|---:|---|
| Distance | 2 | 135 | 等长 1 m，最小与最大距离均开启，Y 向传力 |
| Fixed | 7 | 135 | 三个平动和三个角向自由度均锁定 |
| Revolute | 6 | 135 | X 向转动保持自由 |
| Prismatic | 6 | 135 | X 向平移保持自由 |
| Spherical | 4 | 135 | 三个平动约束，保留角向运动 |
| 内置 D6 | 2 | 135 | 独立的 btPhysXD6Constraint 仅锁 Y，与外部 D6 占用不同对象 |
| Gear | 12 | 132 | 比值 2，转速满足 2ωA + ωB = 0 |
| RackAndPinion | 12 | 132 | 比值 2，速度满足 ωA − 2vB = 0 |
| 接触及摩擦 | 2 | 131 | X/Y 驱动，额外 1 条法向、2 条 PATCH 切向行 |

表中行数含外部驱动，取双方都参与的工况。前六类的断开对照只有 1 行。两种耦合断开时保留 11 行。无地面对照仅保留 D6 的 2 行。测试步长 1/128 s，重力为零，TGS 使用 8 次位置和 2 次速度迭代。

| 单次专项记录 | float | double |
|---|---:|---:|
| 观测步 / 无观测重放步 | 4,820 / 4,820 | 4,820 / 4,820 |
| 观测到的 TGS 1D 行 | 28,208 | 28,208 |
| 接触流形 / 法向行 / PATCH 切向行 | 520 / 520 / 1,040 | 520 / 520 / 1,040 |
| Bullet 关节行 / 接触行 / 交错迭代 | 0 / 0 / 0 | 0 / 0 / 0 |
| 普通 SI solveGroup / SI 关节输入 / SI 流形输入 | 0 / 0 / 0 | 0 / 0 / 0 |
| 场景接触生成回退对数 | 0 | 0 |

上表只计正向验收场景和相应的物理对照。故意触发 SI 的三项检测对照另列。重放与观测版逐步比较实际路由、行数及各工况输出的数值摘要。没有把重放、不同 CTest 配置和安装示例重复加入该表。

## 如何接入

1. **约束构建**　外部 D6 沿用 [原始构行](STEP04.md) 和 [公共行映射](STEP05.md)。用 `Joint::create(session, world, id, a, b, p, d6::Backend::TGS)` 注册。外部库直接编译七个原始 Prep 单元，按原序提供 float 行。宿主对象使用自己的构行代码。内置 D6 与外部 D6 共存，测试检查类型、对象地址、构行计数和原始驱动行。普通场景工厂见 [tgs_joints.hpp](../examples/tgs_joints.hpp)。
2. **后端准备**　已入世界的刚体之间，新建且由调用方持有的八类迁入关节使用 `d6::addPhysXTGS(world, joint, disableCollision)`。它与方式一共享注册、类型和端点校验，逐对象指定后端，失败时撤销本次注册。默认允许碰撞。已注册对象用宿主的 `setConstraintBackend`。外部 D6 的创建操作本身已注册。测试保留默认 Bullet 后端，逐一显式指定 TGS。沿用宿主现有预处理、质量响应、力限换算和子步状态。
3. **求解**　每步只调用一次世界的 `stepSimulation(dt, 0)`。核对返回步数、`getTgsStatus()`、接触状态和反馈有效性。注册为 `d6::World` 时再读 `lastStatus()`。从 `Joint::info` 及宿主 `getPhysXTgsFeedback()` 获取双方反馈。每个外部关节每步仅构行一次。调用方的迁入关节先 `removeConstraint` 再释放，外部关节通过句柄销毁。完整用法见 [tgs.cpp](../examples/tgs.cpp)。

### 耦合和接触的设置

- 普通连接器可使用 `btPhysXTgsDynamicsWorld`。连接器只出 Twist 驱动行，两个宿主 Revolute 或 Revolute 加 Prismatic 提供坐标和 10 个被动行。另一种用法在 `d6::World` 中调用两次 `createReferenced`，把两个 `coordinate()` 指针交给 `setHinges` 或 `setJoints`。这时两套外部行各有 5 个锁定轴，主动轴另有 1 个驱动。两条路径都加上真实宿主耦合的 1 行，释放引用前先移除耦合并断开引用或销毁耦合对象。
- 接触走独立接口。示例的 [migrated::patch](../examples/tgs_settings.hpp) 在新场景中启用 CPU PCM，指定球和箱体的 TGS 接触对与 PATCH，设置两侧形状的静、动摩擦系数。集成到既有场景时须保留场景已有的全局设置。保留碰撞过滤通路。没有手填流形或手工施加摩擦。读取 `getNormalImpulses` 与 `getFrictionImpulses` 的源索引、方向和数值。原生 Bullet 流形的侧向冲量缓存保持零。
- 运算设置 `host` 和 `native` 分别将 `setTgsNativeFloatArithmetic` 设为 false 和 true。该开关与宿主库的 float/double 编译精度分开。外部构行 ABI 始终使用 float。

## 如何证明共同受力

- 前六类使用两块 1 kg 刚体。首步外部驱动限幅 16 N，冲量 0.125 N·s，从动体反馈 0.0625 N·s，双方速度均为 0.0625 m/s。从动体受到 −4 N 载荷后，反馈变为 0.078125 N·s。移除被测关节后主动体速度为 0.125 m/s，从动体静止。另测反向、自由轴、128 步带载换向和未触发限幅的速度伺服，负载使首步伺服冲量从约 1.51839 增至 1.53026 N·s。两端各自核算动量。
- 齿轮和齿条驱动力矩为 ±4 N·m。用单位质量和单位惯量独立投影两端冲量，检查反馈、速度比和动量。Gear 正向首步的两端角速度分别为 0.00625 和 −0.0125 rad/s。RackAndPinion 的主动角速度为 0.025 rad/s，从动线速度为 0.0125 m/s。另做反向、外载、移除耦合和连续换向，在第 25 步前人为加入 0.03125 的相位偏移，保持速度不变。
- 滑动球的逆惯量设为零以隔离滚动。向下压紧且向正 X 驱动，μ=0.5 时首步法向冲量为 0.125 N·s，球上切向冲量为 −0.0625 N·s，外部驱动力冲量约 1.25561 N·s，速度约 1.19311 m/s。设为零摩擦时驱动冲量约 1.22051 N·s。测试逐步核算三种冲量、运动反向、摩擦上限和无地面对照。示例打印切向冲量大小，专项日志保留符号。

## 如何排除非预期回退

[公共步进检查](../tests/tgs_common.hpp) 在步前逐个核对启用状态和后端，步后要求实际 TGS 行数与工况完全相符。读取 Bullet 准备行数、交错迭代数和场景回退计数。测试版还观察两条独立的 SI 入口。

- 普通 SI 入口使用测试子类计数 `solveGroup`，并照常调用原实现。另一个入口是宿主 TGS 世界内部的 `btPhysXTgsBulletSolver`，它共享刚体和速度管理。测试专用的 [GNU 链接观察器](../tests/tgs_watch.cpp) 记录原始关节与接触转换器的实参个数，再把所有参数原样转交。宿主每步会各调用一次空转换器，TSV 末两列为 1 和 1，关节与流形输入数均须为 0。
- `tgs_pairs` 使用默认求解器，未链接上述观察器，末两列为 0 和 0。[独立检查脚本](../tools/check_tgs.py) 核对逐步轨迹和数值摘要，检查动量投影、符号和载荷。普通版未装探针，SI 输入是否为零由观测版直接测量。应用示例与安装后程序也不带观察器。链接图和符号检查限定这套观测方法适用于当前 Linux GNU ABI。
- [三项反例](../tests/tgs_pairs.cpp) 各自新建世界。将外部 D6 改为 PGS 时出现 1 次普通求解组，即使世界报告的混合行数仍为零也能识别。额外注册原生 Point2Point 时出现 1 个关节输入和 3 条 SI 行。球与平面选用 Bullet 接触时出现 1 个流形输入和 1 条 SI 法向行。后两项各触发 10 次交错迭代。三项均被同一检查函数判为非纯 TGS。

## 精度和适用范围

齿轮和齿条调试时，原先尝试的几何相位误差上限 0.0002 未通过。检查 `bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.cpp` 的 `btPhysXJointGeometry::nativeTwistAngle` 后确认，宿主在该读角路径中使用 float 归一化及反余弦，小角度时与直接从刚体姿态算出的 `2 atan2(qx, qw)` 存在差异。双精度世界同样可观测到。保留宿主行为和实际几何测量。

最终检查分两项。每步的原始绝对相位偏差须小于 0.003，包含人工扰动施加后的第一步。另在每步求解前独立读取原生坐标与姿态，按对应系数测得读角差。步后相位减去这份步前差值的绝对值须小于 0.0002，人工扰动当步单独记录原始偏差。补偿只用于诊断，未修改刚体、驱动、求解行或求解结果。两类相位分别按上表约束方程对角度和位移计算。

| 两组耦合工况的最大值 | float | double |
|---|---:|---:|
| 几何相位绝对偏差，除扰动当步 | 0.000961177 | 0.000961177 |
| 扰动后第一步几何偏差 | 0.000972092 | 0.000972091 |
| 扣除步前读角差后的残差 | 0.000043372 | 0.000043372 |

本次验收涉及刚体、球与箱体的 CPU PCM 硬接触和 PATCH 滑动摩擦。Bullet 仍提供世界、刚体、碰撞对象、宽相、流形容器和桥接所需的速度管理。约束准备与求解使用 bullet_p 已迁入的 PhysX TGS 路径。未改变外仓 TwoPhasePGS 策略，未运行独立 PhysX SDK 全场景逐位对照或吞吐性能基准。扭转摩擦、其他接触几何、Articulation 和三类约束同时混用的专项验收不在本批九种组合内。

## 复现和交接

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step07-20261215-145040-final
W="$PWD/build/$I"
R="$PWD/results/$I"
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
"$W/double/tgs_example" "$SO"
"$W/double/tgs_pairs" "$SO" all
"$W/double/tgs_observed" "$SO" Gear --trace
"$W/double/tgs_observed" "$SO" negative
cat "$R/tgs/summary.json"
for m in float double; do
    "$C/ctest" --test-dir "$W/$m" -R '^tgs_' --output-on-failure
done
# 安装接口验证另建 consumer 目录
bash tools/installed.sh "$I"
# 完整验收另建全新的 build 和 results 批次
bash tools/accept.sh
```

- 单项名称为 `Distance`、`Fixed`、`Revolute`、`Prismatic`、`Spherical`、`BuiltinD6`、`Gear`、`RackAndPinion` 和 `ContactFriction`。正式结果位于 `results/step07-20261215-145040-final/`，同批导出包位于该目录，包内对应 `evidence/`。解压后 Linux 程序位于 `linux-x86_64/bin/{float,double}/`，构行库参数请改用解压后的绝对路径。
- `tgs/summary.json` 汇总计数和相位。每精度的 `tgs/*.tsv` 与 `tgs/*-stock.tsv` 逐步对应。工况编号在同一场景、注册、运算设置内从 1 连续计数，包括断开及无地面对照。`tgs/*-proof.log` 保存受力摘要，`tgs/*-controls.log` 保留三种反例。`tools/check_tgs.py` 在新批次首次创建 tgs 子目录，避免覆盖旧证据。
- 七种构建共执行 133 项 CTest，含不同配置下重复执行的测试。prep 3，float 与 double 各 31，off-float 与 off-double 各 1，combined 和双精度 ASan/UBSan 各 33。消毒器覆盖本工程编译的单元，宿主沿用冻结的静态库。原始构行核对 7,696 组输入、51,319 行、1,129,018 个字段，差异为零。原始行 TSV 与顺序 6 逐字节一致。方式一的六组 PGS 专项继续通过。
- `audit.log`、`audit/summary.json`、`audit/*-tgs.log`、`consumer.log` 及各构建的 `test.log`、`results.xml` 保留编译、链接及安装运行证据。原仓运行前后核对见 `guard.log`、`after.log`。构行库仅导出 `d6prep_query`，SHA-256 为 `8f9db3d6b20b6440da221b648ef7cd742b6822e70fe2f04c6e38ae0cf1055e4e`。

### 本步变动文件

| 层次 | D6Adapter 内的相对路径 |
|---|---|
| 逐关节后端和共享注册 | `include/d6adapter/world.hpp`、`src/world.cpp` |
| 可执行示例与共享场景设置 | `examples/tgs.cpp`、`examples/tgs_joints.hpp`、`examples/tgs_settings.hpp` |
| 测试入口和路由观测 | `tests/tgs_pairs.cpp`、`tests/tgs_common.hpp`、`tests/tgs_watch.cpp`、`tests/Tests.cmake` |
| 受力验证与原测试复用 | `tests/tgs_ordinary.hpp`、`tests/tgs_coupling.hpp`、`tests/tgs_contact.hpp`、`tests/coupling_config.hpp`、`tests/coupling.cpp` |
| 构建与验收 | `CMakeLists.txt`、`cmake/Inputs.cmake`、`tools/accept.sh`、`tools/audit.py`、`tools/installed.sh`、`tools/check_tgs.py`、`tools/check_pgs.py`、`tools/check_rows.py` |
| 接手说明 | `README.md`、`docs/STEP07.md` |
