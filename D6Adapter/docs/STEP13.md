# 顺序 13 最终验收与独立交付

**结论**　D6Adapter 1.9.0 在固定的 Linux x86-64 环境完成四条混合路由、功能回归和可搬移开发包验收。外部与内置 D6 在本轮同后端 12 个场景均达到容差。外部 TGS 对照原版 SDK TGS 全部达到容差。默认 Bullet PGS 对照 SDK PGS 有三组硬限位超差。使用原版求解器特有高级策略的程序仍独立提供。交付适合在这些明确边界内使用。

- 4090 工程为 `/home/ai/wangky/physics/D6Adapter`。正式目录为 `results/step13-20261215-094250Z-verified/` 和 `build/step13-20261215-094250Z-verified/`。使用同级只读 D6、bullet_p 和独立 PhysX SDK。保留所有历史结果。试编、诊断及装配草稿均不作为正式结果。首次 ZIP 解包时发现缺少 response 和 public_rows 可执行文件。已补齐两种精度的程序，并将顶层测试程序和夹具纳入交付清单。以通过 verify_release.sh 的完整包和对应 SHA-256 为准。
- 完整包为 `D6Adapter-step13.zip`，开发包为 `D6Adapter-1.9.0-linux-x86_64.tar.gz`。开发包同时收录在 ZIP 根目录。两包均有外部 SHA-256 文件和内部 SHA256SUMS。本文的结果相对路径在完整包内以 `evidence/` 为根，在服务器上以本次正式结果目录为根。
- 服务器端的 `replay-full-*.log` 在封包后生成，单独保留。历史文档写明各阶段当时的功能和执行目录，当前能力和执行命令以本报告与 [README](../README.md) 为准。

## 1. 从交付包运行

### 有 C++ 工具链的用户

```bash
sha256sum -c D6Adapter-1.9.0-linux-x86_64.tar.gz.sha256
tar -xzf D6Adapter-1.9.0-linux-x86_64.tar.gz
cd D6Adapter-1.9.0
sha256sum --quiet -c SHA256SUMS
bash smoke.sh
```

[开发包用法](../packaging/README.md) 提供外部 CMake 用法。配置消费项目时给出 `-DD6Adapter_DIR="$PWD/cmake" -DD6_PRECISION=double`，也可选 float。项目使用 `find_package(D6Adapter CONFIG REQUIRED)` 以及 `target_link_libraries(app PRIVATE D6Adapter::D6Adapter)`。把 CMake 变量 `D6Adapter_PLUGIN` 所指的绝对路径交给 `d6::Module::open`。同一程序只链接一种宿主精度。勿再链接另一份 Bullet。静态库编入应用，运行时按需打开构行插件，模块关闭前先销毁关节并释放全部会话。

开发包包含 9 个公共头、两套 libD6Adapter.a、共用的 libD6Prep.so.1.0.0、匹配的宿主头和每精度各 3 个宿主静态库、许可证、消费端 CMake、示例、测试脚本。宿主文件与外部 API 分目录存放。无需原仓目录、原版 PhysX 动态库或在线下载。测试平台为 Linux x86-64 GCC 13.3、CMake 4.4.4，CMake 脚本要求 3.21 以上。跨系统发行版的 glibc、libstdc++ 兼容性及其它 CPU 架构未验证。

### 只复测已编译的程序

```bash
sha256sum -c D6Adapter-step13.zip.sha256
unzip -q D6Adapter-step13.zip -d delivered
cd delivered
bash D6Adapter/tools/replay.sh
SO="$PWD/linux-x86_64/lib/libD6Prep.so.1.0.0"
./linux-x86_64/bin/double/three-installed "$SO"
```

完整包离线复测依赖 Linux、Bash、GNU coreutils 和 Python 3，需保留或恢复 `linux-x86_64/bin` 中 ELF 程序的执行权限。脚本校验文件，运行双精度与单精度全部 PGS / TGS 组合、A/B、生命周期、耦合恢复、高级能力、复杂接触、树和长时回归，独立运行数值对照，再将新轨迹和统计与交付证据逐字节比较。它不重新计时，也不替代带编译和消毒器的全量验收。跨机器字节不同请用 comparisons.csv 和判据定位。

## 2. 五类验收

| 类别 | 结果和门槛 | 证据 |
| --- | --- | --- |
| 外部独立性 | 通过。两原仓的基线清单、工作区、索引和 HEAD 匹配。开发包换目录后每精度 11 项通过 | guard.log、after.log、final-guard.log、originals/、sdk/ |
| 混合能力 | 通过。三种方式、四条路由，两种精度。含真实传力、交错、切换与负载响应 | pgs/、tgs/、three/、consumer.log |
| 功能 | 当前接口范围通过。230 项 CTest，另有独立原版策略和状态回放。高级能力分层列在下文 | audit/summary.json、各构建的 results.xml、rows/、state/、advanced/、complex/ |
| 数值 | 原始行和同后端内置对照通过。SDK TGS 12/12，默认 SI 对 SDK PGS 9/12。另行验证 ERP 控制组 | numeric/rows.csv、comparisons.csv、summary.json、*.rows、*.csv、*.map |
| 性能 | 原仓 2×96 非计时字段一致。12 个等精度外部最优点比优化前耗时低。与内置的成本差仍可测 | performance/report.html、matrix96.csv、profile.csv、cost_grid.csv、equal_error.csv |

### 依赖和独立性

D6 固定 `c5565bdba89be4ca04ba24e51b066f710b6dd704`。bullet_p 固定 `1840a19d01977375c0039163a05f7e90efe2c2f3` 及顺序 1 已存在的工作区内容，单独检出 HEAD 不能代替该快照。顺序 1 快速检查共执行三次。D6 直接检查 12,969 项，bullet_p 直接检查 82,995 项，另有 163,706 项按文件身份和纳秒级变更时间核验。额外将源码、构建配置、脚本和选定宿主库逐文件与顺序 1 SHA-256 比对。D6 为 5,741 项，bullet_p 为 55,329 项，均匹配。这两组检查范围相交，不加总，也未声称重算整个 143 GB 工作区。

独立构行、宿主分精度、完全关闭外部功能、联合构建及双精度 ASan/UBSan 分别通过 4、55+55、1+1、57、57 项。关闭插件前后宿主参考结果一致。原仓静态库只进入参照程序。动态库仅依赖 Linux 常规运行库，导出 V1 接口和扩展查询。错误精度、错误归档、受保护安装路径和缺失插件均按预期拒绝。

开发包使用另一路径（含空格）、空白 HOME 和清空后的环境重建示例，验证测试结果、编译命令、链接输入、依赖文件和 ELF 动态依赖。含跨进程存档读写与缺失插件负测。另检查无效精度配置。目录中保留 CTest XML 与日志。该验证证明消费工程在本机脱离原仓路径运行，未覆盖 Windows 原生构建。

## 3. 三层接口与混用

1. **约束构建**　通过 [joint.hpp](../include/d6adapter/joint.hpp) 使用 Parameters、Joint、Session。六轴运动、线性区间、Distance、Twist、Cone、Pyramid、组合或分轴 Swing、SLERP、目标速度与位姿、力限、质量与惯量倍率、带符号四元数及帧转换见 [顺序 3](STEP03.md)。[prep.cpp](../src/prep.cpp) 封装外仓七个构行单元。按 [顺序 4](STEP04.md) 比较 7,696 组输入、51,319 行、1,129,018 个字段，差异为 0。还与顺序 12 的 external.tsv 逐字节对照。
2. **后端准备**　[adapter.cpp](../src/adapter.cpp) 共用公共 1D 行，保留两个几何帧与源行身份。求解锚点 A 按锁定方向投影，B 保留目标帧。力限由实际后端按时间步转换，外部材料倍率只进入一次响应。TGS 和 SI 使用宿主准备逻辑。纯构行复用不缓存后端质量响应。详细规则见 [顺序 5](STEP05.md) 和 [顺序 12](STEP12.md)。
3. **求解**　[world.hpp](../include/d6adapter/world.hpp) 中的 d6::World 协调生命周期，宿主负责行迭代、状态交换与统一写回。PGS 使用 Bullet Sequential Impulse，TGS 使用 bullet_p 迁入的 PhysX TGS。原版 SDK 和原仓 TwoPhasePGS 只在独立进程对照。物体、碰撞世界、原生约束、SI 各向异性滑动和滚动摩擦、混合调度继续使用 Bullet 或宿主已有设施。

| 示例 | 外部 D6 | 原生 Bullet | 迁入关节与接触 |
| --- | --- | --- | --- |
| [方式一](../examples/pgs.cpp) | Backend::PGS | addBulletPGS | 无 |
| [方式二](../examples/tgs.cpp) | Backend::TGS | 无 | addPhysXTGS 和迁入的接触场景 |
| [方式三 A](../examples/three.cpp) | Backend::PGS | addBulletPGS | addPhysXTGS |
| [方式三 B](../examples/three.cpp) | Backend::TGS | addBulletPGS | addPhysXTGS |

每种精度独立计数。方式一覆盖 Point2Point、Hinge、Slider、Fixed、Generic6Dof、原生接触摩擦，共 1,598 个观测步，并以未包装求解器重放。方式二覆盖 Distance、Fixed、Revolute、Prismatic、Spherical、内置 D6、Gear、RackAndPinion 和接触摩擦，4,820 步中核对 28,208 行 1D、520 条法向和 1,040 条切向，SI 关节、接触和场景回退均为 0。方式三 A、B 各 2,208 步，共 44,128 轮交错和 192 次切换。分别见 [顺序 6](STEP06.md)、[顺序 7](STEP07.md)、[顺序 8](STEP08.md)。

### 生命周期与高级功能范围

- [顺序 9](STEP09.md) 的力和力矩反馈、冲量历史、休眠、断裂、修复、重新绑定、坐标引用及独立存档均保留。每精度重放 384 步，8 次回滚及 9 个损坏样例，拒绝错误精度。Gear 和 Rack 直接读取使用 `createReferenced`，存档不改变宿主归档格式。
- [顺序 10](STEP10.md) 给出逐项接口表。外部高级会话执行 Legacy、SortOnly、可表示的 HardOrthogonalize、ImprovedSlerp、质量响应、小响应和弹簧检查、合法零行省略、冲量快照、复用及换基。独立策略对照 336 组。普通 SI 的可选热启动需要开启缓存并符合准入条件，交错私有 SI 和 TGS 不注入外部种子。不可表示的预处理组合受接口限制。原仓 TwoPhasePGS、Velocity Restart、StoredImpulseDelta 的 8 种开关组合在原仓程序验证。宿主没有公开整步事务回滚或逐迭代差量写回接口。
- [顺序 11](STEP11.md) 的硬与柔顺接触、PATCH、扭转、运动学平台、传送带、各向异性、CCD、树共存和直接扩展连接均有用例。每精度闭环负载运行 61,440 个子步。直接连接注册的 Articulation link 仅支持基础会话和扩展 TGS。普通刚体 PGS、引用坐标、高级缓存及独立存档能力不能直接套在 link 上。更换 link 需在步间销毁重建。

## 4. 新增原版 SDK 对照

独立 NVIDIA PhysX 5.6.1.51c1f783，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，CPU x86-64 release 静态库。实际输入散列、编译命令与链接映射在 numeric/。仅 [SDK 测试](../tests/final_sdk.cpp) 引入该版内部 ExtD6Joint.h 读取 getPrep，模拟使用 PxD6JointCreate、PxScene、simulate 和 fetchResults。原仓、SDK、两套宿主分别编译运行，均不共享 C++ 引擎对象。原仓 FP32 的 btSolverBody 模板在 GCC 13 发出 30 条 maybe-uninitialized 警告，保留于 numeric.log，仅这一原仓编译放宽该类警告的错误等级。原版库没有做全量消毒器插桩。

**行和锚点**　每精度按 14 种设置，各 17 种有符号姿态比较原始 Jacobian、几何误差、目标速度、上下界、标志、提示、有效弹簧项、数量、质量倍率、求解锚点和偏移。覆盖自由、锁 X、锁 Twist、X 和 Twist 驱动、双侧区间、六轴锁、Distance、Twist 限位、Cone、Pyramid、Swing、SLERP、独立双 Swing。每精度 238 组、459 行、12,512 个数值字段均相等。按 FP32 可往返的十进制记录比较数值，不区分正负零。此项与外仓 7,696 组对照是两套数据。

**轨迹**　[同场景定义](../tests/final_cases.hpp) 共 12 例。自由运动、单体与双动态体的 X / Twist 锁和驱动、上下限与双动态限位。刚体起始同位，质心及关节帧单位，无重力、碰撞、阻尼。单位主惯量，时间步 1/128 s，每例 32 步。驱动刚度 0、阻尼 128、目标速度 +8、力或力矩上限 16，按力限计算。Twist 使用源版符号约定。SI 4 轮，TGS、SDK 和原仓双阶段配置 4/1。另设限位 ERP 控制组。合计 9,216 个刚体状态，174 组逐场景比较。角度由带符号四元数求相对最短角差。项目本次验收容差分别取 1e−5 m、1e−5 rad、1e−4 m/s、1e−4 rad/s。下表合并两种宿主精度的最大绝对差，达标数按单精度或双精度各自计。

| 参照组合 | 位置 m | 角度 rad | 速度 m/s | 角速度 rad/s | 达标 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原仓 TwoPhasePGS 与 SDK PGS | 9.32e−10 | 2.32e−7 | 0 | 2.15e−6 | 12/12 |
| 外部与内置 PGS | 1.50e−9 | 5.26e−9 | 1.02e−7 | 4.48e−8 | 12/12 |
| 外部与内置 TGS | 2.18e−9 | 8.85e−8 | 7.95e−8 | 7.16e−7 | 12/12 |
| 外部 TGS 与 SDK TGS | 1.86e−7 | 2.91e−6 | 1.67e−6 | 3.66e−5 | 12/12 |
| 外部默认 PGS 与 SDK PGS | 0.0128 | 3.08e−7 | 0.5904 | 2.20e−6 | 9/12 |
| 外部默认 PGS 与原仓 TwoPhasePGS | 0.0128 | 1.32e−7 | 0.5904 | 6.96e−8 | 9/12 |
| ERP=1 仅限位对 SDK PGS | 5.97e−8 | 0 | 5.97e−8 | 0 | 3/3 |
| 外部 TGS 与原仓 TwoPhasePGS（跨算法观测） | 0.000977 | 0.000148 | 0.75 | 0.01698 | 8/12 |

超差集中于 upper、lower、limit_pair。宿主 `btPhysXOrdinaryRigidJoint::finalizeExtensionRow` 的非弹簧行按 `velocityTarget - ERP * geometricError / dt` 计算。默认 ERP 0.2 时提前降低闭合速度。内置 D6 的同后端轨迹也如此。独立世界仅改变 ERP 为 1 后三组均达标。它是世界级参数，会影响其它混用行，不能从这三个用例推出通用设置。本轮未更改生产默认值。跨算法观测另有双动态 Twist 驱动的角速度差。评分程序单列默认超差、ERP 控制组和跨算法结果。通过门禁表示已验证这些差异的范围，不代表所有轨迹等价。

## 5. 性能

CPU 为 Xeon E5-2650 v4，原仓 96 组运行两次，非计时字段差异 0。相对旧次同二进制，配对耗时降幅中位数 −1.59%，属跨次测量差异。配对基准沿用 [顺序 12 协议](STEP12.md)，在同一批中交替执行顺序 11 与当前安装产物，4 轮、每精度 43 组校验值一致。37 个有效性能单元的中位加速比为 1.142× 和 1.159×。以下是本批接口单次耗时，单位 μs。

| 宿主精度 | 原始函数指针 | Session::prepare | BulletAdapter::prepare | 含转换相对原始增量 |
| --- | ---: | ---: | ---: | ---: |
| float | 1.192 | 1.214 | 1.311 | 0.119 |
| double | 1.180 | 1.208 | 1.326 | 0.146 |

受载八关节锁轴链，末端 16 N，162 个测点、54 个合格最优点。位移与相邻间隙均需分别小于等于 1 或 0.1 mm，速度上限分别为 50 或 5 mm/s。表内为实测最小单步 μs，取 plain 路径。k 是各实现自己的迭代参数，不能用相同 k 代替相同精度。

| 实现 | 宽松目标 | 严格目标 |
| --- | ---: | ---: |
| 原仓 TwoPhasePGS FP32 | 27.14 | 52.53 |
| Bullet Spring2 float | 13.73 | 22.05 |
| 内置 D6 PGS float | 16.17 | 23.99 |
| 外部 D6 PGS float | 28.58 | 37.72 |
| 内置 D6 TGS float | 33.69 | 132.17 |
| 外部 D6 TGS float | 40.31 | 139.80 |
| 内置 D6 PGS double | 17.20 | 25.41 |
| 外部 D6 PGS double | 29.98 | 40.25 |
| 内置 D6 TGS double | 36.34 | 130.82 |
| 外部 D6 TGS double | 45.45 | 139.30 |

两精度 × 普通 PGS、热启动 PGS、TGS × 两个目标共 12 个外部最优点，相对顺序 11 的同批对照耗时下降 1.48% 至 14.03%。与内置 D6 相比，外部路径在该受载链上仍需更多时间。严格目标下单精度外部 PGS 快于原仓基础路径，宽松目标下原仓较快。完整比较含热启动与重启，见交互报告。宿主内部逐行分配和 TGS 准备复制仍可能影响性能，本次没有修改宿主。

## 6. 工程复测与文件清单

```bash
cd /home/ai/wangky/physics/D6Adapter
bash tools/final.sh
```

该入口按下列阶段创建全新目录。需要顺序 1 的原仓独立归档、runner 与历史基线，顺序 11 安装产物、顺序 12 原始行、既有宿主两精度库、上述 SDK 的头文件及 release 库、Python 3.11+、CMake 和 GNU 工具链。原始两个仓库、历史完整快照和 SDK 源码不随包复制。只重建外部源码请按 README 的“自行编译”设置依赖。消费二进制包无需这些历史实验。正式批次按下列等效分段命令执行，生成正式包后再由 verify_release.sh 解压核验。

```bash
set -euo pipefail
I=step13-$(date -u +%Y%m%d-%H%M%SZ)-$$
D6_RUN="$I" bash tools/accept.sh
bash tools/installed.sh "$I" | tee "results/$I/consumer.log"
cmp "results/step12-20261215-090441Z-verified/rows/external.tsv" "results/$I/rows/external.tsv"
bash tools/performance.sh "$I" 2>&1 | tee "results/$I/performance.log"
python3 -B tools/report_performance.py "$I"
bash tools/numeric.sh "$I" >"results/$I/numeric.log" 2>&1
bash tools/sdk.sh "$I"
python3 -B tools/originals.py "$I"
sha256sum --quiet -c "results/$I/numeric/inputs.sha256"
sha256sum --quiet -c "results/$I/numeric/executables.sha256"
bash results/step01-20261215-122702-3tByYx/runner/verify.sh --quick | tee "results/$I/final-guard.log"
python3 -B tools/release.py "$I"
bash tools/verify_release.sh "$I"
```

- 新增测试为 `tests/final_cases.hpp`、`final_rows.hpp`、`final_sdk.cpp`、`final_provider.cpp`、`final_source.cpp` 和 `final_host.cpp`。数值构建与评分由 `tools/numeric.sh`、`score_numeric.py` 执行。
- 新增交付入口为 `packaging/{README.md,cmake/D6AdapterConfig.cmake,examples/CMakeLists.txt,smoke.sh}` 和 `tools/{sdk.sh,originals.py,release.py,replay.sh,verify_release.sh,final.sh}`。
- 更新 `README.md`、本报告、`tools/{accept.sh,installed.sh,audit.py,check_rows.py,check_pgs.py,check_tgs.py,check_three.py,check_state.py,check_advanced.sh,check_complex.sh,performance.sh,score_performance.py,report_performance.py}` 的本轮入口或批次检查。原有回归判据保留。外部生产源码、公共头、原项目和构建配置保持不变。

