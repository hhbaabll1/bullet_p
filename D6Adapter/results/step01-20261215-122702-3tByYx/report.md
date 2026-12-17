# 外部 D6 接入 bullet_p ｜顺序 1 验收基线

基线编号 `step01-20261215-122702-3tByYx`，4090，2026-12-15，Asia/Shanghai。

本轮交付两个原始工作区的版本、源码快照、参与实验的二进制、可执行验收和已知失败。服务器根目录是 `/home/ai/wangky/physics/D6Adapter`，下文相对路径从 `results/step01-20261215-122702-3tByYx/` 开始。原仓没有新增适配器、构建选项或实验结果。后续操作只在外部目录进行。原仓的 HANDOFF 保持原样，外部接手说明放在本报告与同级的执行方案中。

**判定**　两个原始项目现在有可追溯的比较基准。Linux 外仓完整独立测试 42/42。宿主两种精度的 356 项相关测试均通过，既有受载原型在两种精度下共 8 组通过。宿主全量单精度仍有 4 项失败，复杂场景的严格 SDK 对照仍有偏差。外仓的 Windows checked SDK 试验尚未在该平台运行。正式适配库、完整参数保真和性能收益留待后续步骤验收。

## 1　被冻结的输入

| 原始目录 | 分支、版本 | 当前工作区 | 排除顶层 .git 后的记录 |
|---|---|---|---|
| D6 | main · `c5565bdba89be4ca04ba24e51b066f710b6dd704` | Git 无改动 | 10,733 个普通文件，0 个符号链接，558,357,635 字节 |
| bullet_p | master · `1840a19d01977375c0039163a05f7e90efe2c2f3` | 61 个已修改，6,541 个未跟踪，均保留 | 218,929 个普通文件，34 个符号链接，143,916,294,351 字节 |

| 内容清单 | 完整 SHA-256 | 排除顶层 build 后的 SHA-256 |
|---|---|---|
| D6 | `9c83d0d7598439d6e9a46ed1fd2cd3f740c9e68db660c81ad7eb67e763b8282d` | `8eb0e0a8ae2c08b5a2a91ebfe4f8ad127c0ae4c02d9f2ed29038e6b845c8cee9` |
| bullet_p | `9d48441f400f8c82dd9e5b923ec6381fb48b72d7d236923cc9782ae7bad5d595` | `5130434ff9d4131b3a65a61e611e59bfe97c990c90860ebdedf6fa7ec6721f78` |

- `before/` 固定 HEAD、tree、分支、Git 索引条目、状态、文件类型、权限、大小、SHA-256、链接目标摘要与跟踪分类。全量清单覆盖忽略文件、旧实验、空目录及历史构建产物。符号链接按链接本身记录。Git 对象数据库、访问时间和所有者不在内容指纹中。执行时关闭 Git 可选锁和 Python 字节码写回。
- `snapshot/D6.tar`、`snapshot/bullet_p.tar` 保存除顶层 .git 和 build 外的工作区，包含未提交修改和未跟踪输入。`original-d6.tar` 另存 D6 原构建、原型及基准。`float.tar`、`double.tar` 另存本轮使用的宿主三库、CMakeCache 及已有测试程序。导出的是工作区与关键构建输入，不含完整 Git 历史或全部历史构建目录的副本。只在新的空目录内解包。
- `inputs/` 固定库与 SDK 哈希、原始编译选项、flags.make、link.txt、CTest 注册信息、旧对照日志和轨迹摘要。两个 PhysX 版本文件均为 `5.6.1.51c1f783`。宿主 SDK 来源是同级 `PhysX` 的 `7845321d31fa3619917ebe127ab5e08e73de0bdb` 和 Linux release 静态库。外仓的验证脚本要求 MSVC、静态运行时与 checked SDK，两套对照结果分开记录。
- `after.log`、`post-compare.log` 为运行后的核查。D6 的 12,969 条路径记录中有 12,969 条重新读取并与全量清单比对，bullet_p 的 246,701 条路径记录中有 82,995 条重新读取并与全量清单比对。 原仓全部路径的设备、inode、类型、权限、大小、mtime_ns、ctime_ns 同时核对，未发现原仓工作区变化。历史大文件的二次检查采用 Linux 元数据，按需用 `--full` 对每个字节重新计算哈希。全量计算可能需要较长时间。
- 源码快照和关键构建快照经逐成员复核。完整副本留在服务器。本地证据包只带报告、清单摘要、可执行脚本、JUnit、数值与性能证据。 `seal.sha256` 用于核对服务器上的关键基线文件。

### 原库与独立重建

默认 Release 的外仓 PhysXPrepBridge、Bullet 三库和 PGS 基准与原始二进制哈希相同。宿主两种精度的 BulletCollision、LinearMath 直接重建一致。BulletDynamics 默认重建各有 76/287 个对象包含变化的源码路径，两种精度的 ELF .text 段均无变化。针对该库再用 GCC 的 -ffile-prefix-map 将快照路径映射回原路径，两种精度均与原始静态库逐字节一致。全量测试使用正常快照构建，路径映射仅用于证明二进制可复现。见 [库哈希](inputs/abi.tsv)、[节区差异](inputs/sections.tsv) 及 `mapped/{float,double}/dynamics.sha256`。

对原始、重编译和全新构建的两种精度原型检查符号。各有一个已定义的 prepareD6Drive 入口，未发现外仓 TwoPhase 类或动态 Bullet 和 PhysX SDK 依赖。新编译原型的链接映射确认七个准备对象均有参与。仅针对现有原型作此结论，正式链接隔离验收另行执行。

## 2　按三个层次检查

| 层次 | 本次冻结与验证 | 适用边界 |
|---|---|---|
| 约束构建 | 固定 D6/bullet/PhysX D6 下 Joint、Hard、Limit、Linear3、D6Lock、D6Limit、D6Drive 七个 PhysX*Prep.cpp 及 PhysX 头文件。记录六轴、帧、限位、驱动、倍率与扩展角。 | 原型使用 X 驱动、其余五轴锁定、对齐帧。外仓按 float 构行。未据此宣布全部 D6 参数已接入。 |
| 后端准备 | 固定 `physxbridge::prepareD6Drive` 行来源、原始字段、限幅、符号、预处理、有效响应、缓存和双精度边界。保留原型链接映射和 6 行验证。 | 原型复用宿主自定义约束入口。正式接口版本、容量校验、切换和 Gear/Rack 直接坐标引用尚待实现。 |
| 求解 | 原仓 TwoPhasePGS 单独测量。受载原型只链接宿主 BulletDynamics、BulletCollision、LinearMath，SI/PGS 与 TGS 由同一宿主世界驱动。 | Bullet 原生 P2P、SI、世界及刚体仍由宿主管理。迁入的 Fixed 走 TGS。原仓独有的整组重启、缓存与回滚不能由原型结果推定。 |

详见 [108 项能力矩阵](features.tsv)。默认原仓证据路径相对 `D6/bullet/PhysX D6/`，宿主代码相对 `bullet_p/src/BulletDynamics/`。矩阵的基线状态保留历史证据出处，本次实际运行结果以本报告、[逐名清单](d6/tests.tsv) 和 JUnit 为准。108 是能力条目数。

## 3　外仓独立验收

| 配置 | 实测 | 备注 |
|---|---|---|
| 原始 Linux Release、无 SDK、无渲染 | 33 通过，3 未运行 | 两个缓存测试缺 initializer_list，StoredImpulse 缺 SSE2 与 SSE4.1 内核符号。保留 `d6/build.log` 和 JUnit。 |
| 增加 SIMD、FMA 和实际 CPU 查询 | 31 通过，5 失败 | ContactBridge、FrameNormalization、StepRollback、TorsionalContact、TimestepInput，详见 `linux_sse/`。 |
| 仅再关闭浮点收缩 | 36/36 | `linux_precise/`，保留所有原测试阈值。 |
| GLAD 无窗口专项 | 6/6 | `glad/`，原仓 6 个 demo 的 --headless --check --steps=1536。 |
| 同一 Linux 完整构建 | **42/42** | `linux_all/results.xml`，含上列 6 项，使用独立构建配置。 |

Linux 采用 GCC 13.3、CMake 4.4.4、Release、单精度、RTTI、profiling OFF。兼容配置通过外部编译选项引入 initializer_list、immintrin 和 `runner/cpu/intrin.h`，将 MSVC 形态的 CPUID 调用转为 GCC 实际指令查询。使用 -msse4.1、-mxsave、-mfma、-ffp-contract=off。在这台 x86_64 机器上通过外置 CMake 包含文件启用 C，以项目自带 GLAD、optionalX11 和系统 libGL.so.1 编译。完整命令见 `runner/linux_all.sh`。上述设置不写回原仓。无窗口测试不验证图形显示。

- 旧版 f36d22d 的选择是 40 + 95 + 5 + 3，共 143 次。当前新增 MicroDuckLeftHip-bullet、MicroDuckLeftHip-d6，得到 42 + 95 + 5 + 3，共 145 次。两组共享 34 个同名用例，去重为 111。仅 42 个执行于 Linux 独立构建，另 69 个 Windows 专用名称未执行。共享名称在 checked SDK 环境下也未执行。
- 191 个声明名称包含上述 111 个、脚本未选的其他 SDK 专项及 4 个需额外 Stage2 数据的 MicroDuck 用例。按固定版本 CMake 的声明和循环展开，并与本次实际注册名称交叉核对。历史脚本选中的 SDK 测试依赖 76 个目标，另构建 TestPhysXHardBridge。未修改原验证脚本的计数。
- 旧报告有严格连续轨迹、重构、近奇异及行字段差异。这些为历史参考，当前没有可作为 Windows 原版重测的结果。

## 4　宿主验收

| 验收范围 | float | double |
|---|---:|---:|
| 原报告同名回放 | 1,747/1,747 | 1,993/1,993 |
| 旧构建全部实际可执行项 | 1,855/1,858 | 1,993/1,993 |
| 快照全新构建全部注册项 | **1,992/1,996** | **1,996/1,996** |
| D6 及相关路径范围，旧库与新库各自 | 356/356 | 356/356 |

旧构建只读取 CTest 注册和可执行文件，在独立工作目录重放。全新构建启用几何与原生 SDK 对照。356 项覆盖普通关节、D6/Gear/Rack 行和轨迹、统一端点、生命周期、报告、接口、三路径与混合场景，属于全量测试的子集。见 [单精度](host/float.tsv)、[双精度](host/double.tsv)。旧构建与新构建共有名称的通过状态没有变化。

单精度 4 项失败在原始源码快照上逐项串行复测三轮，每轮均复现。相同用例双精度三轮均通过。保留 `clean/float/repeat-*.xml`。
 
- PhysXArticulationRotationNative_angular_tgs_fixed、floating、substeps 单步通过，180 步轨迹最大线速度误差约 0.000480、0.000400、0.000575，限值 0.0003。
- PhysXCpuSceneNative_no_avg 原 SDK 与宿主 vx 约为 -0.0410042 和 -0.0379846，角速度约为 0.133759 和 0.128158。旧单精度构建缺此可执行程序。

两种精度的 33 个统一场景均无超阈值项。12 个复杂场景中，混合对全 TGS 为 12/12，全 TGS 对 SDK 为 9/12，混合对 SDK 为 10/12。cx_twist 的全 TGS 旋转超差，cx_ccd_links 和 cx_ccd_stagger 的两种路径分别有位置和速度相关超差。`complex.exit` 保留退出码 3。两精度各 45 个场景的历史、已有程序和新构建的 trace_sha256 逐名相同，详见 `host/{float,double}/scene-hashes.tsv`。这些场景用于宿主回归，尚未加入正式外部 D6。

## 5　八组原型与性能

原型输入在 `inputs/probe/check.cpp`，编译和链接步骤在 `runner/probe.sh`。每种路由每种精度运行 512 步，dt=1/128，每个负载施加 -2 的 X 向力。主动端构行回调 512 次，均有非零反馈，外仓 7 个源文件始终使用 float。原始程序、重新编译原型、链接快照重建库的原型输出日志逐字节相同。相对宿主内置 D6，各组最大位置差 4.20e-9，主动体最大速度差 5.09e-8。详见 [原型逐项数据](probe/summary.tsv)。

| 模式 | D6 后端 | 同世界负载 | 求解证据 |
|---|---|---|---|
| 一 | SI/PGS | Bullet P2P | 反馈与稳态位移确认传力。纯 SI 不要求混合行计数器非零。 |
| 二 | TGS | 迁入 Fixed | TGS 共 12 行，无 SI 交错。 |
| 三 A | SI/PGS | P2P + Fixed | SI 9 行，TGS 6 行，512 步交错。 |
| 三 B | TGS | P2P + Fixed | SI 3 行，TGS 12 行，512 步交错。 |

### 原仓性能

在 CPU 2 上使用原始 Release 非渲染基准，重建二进制与原仓 SHA-256 一致。独立岛和链、8/32/128 关节、两种预处理、两种倍率、plain/observe/warm/restart 共 96 组。每组 5 个样本，预热 8 步，计时 32 步。自检 37,344 次、首步 32 组 544 次、两轮各 12,961,968 次均无失败。与旧两轮共 4 次扫描逐配置检查，状态校验和、种子、缓存就绪度与工作量等非计时列一致。

两轮新测的逐配置耗时相对首轮的绝对变化中位数 2.91%，P95 为 7.53%，最大 13.29%。新旧两轮各取均值后，逐配置相对变化中位数 +5.42%。同一二进制在共享服务器上有波动，同时存在工作区读取任务。结果保留原始耗时，不据此判断集成性能变化。见 [96 组配对数据](perf/paired.tsv)。

### 同宿主计时

使用独立原型的派生计时程序对比内置关节和静态原型。每个配置 10 轮，轮流交换先后顺序。每轮 512 帧，去掉前 32 帧，共 4,800 个帧样本。计时区间为 stepSimulation。单独一轮程序测 prepareD6Drive 调用，不包含描述构造、坐标转换和行复制。对照两套计时程序和各轮逐帧 x、v、p、q，记录一致。

| 精度 | 路由 | 内置中位数 | 原型中位数 | 原型单帧 P95 | 原型构行中位数 |
|---|---|---:|---:|---:|---:|
| float | 1 | 6.0860 | 7.7605 | 8.7700 | 1.1910 |
| float | 2 | 26.5785 | 27.3785 | 43.0620 | 1.2700 |
| float | 3A | 21.3250 | 23.6920 | 38.7100 | 1.2580 |
| float | 3B | 28.0750 | 29.0595 | 44.7520 | 1.2745 |
| double | 1 | 6.9660 | 8.9820 | 11.2010 | 1.1990 |
| double | 2 | 31.7870 | 32.0380 | 48.4770 | 1.3325 |
| double | 3A | 25.0560 | 27.0720 | 42.7960 | 1.3260 |
| double | 3B | 33.4710 | 33.5735 | 50.1830 | 1.3400 |

单位为微秒。完整数值见 [单帧性能数据](timing/summary.tsv)。上述场景规模很小，后续还须测正式动态库边界、等精度耗时、峰值内存与分配。原仓独立 PGS 与宿主混用两组性能口径分开。

## 6　复查与交接

在 4090 用原账号执行下列命令。结果均写到独立目录，不在两个原仓内运行 CTest 或旧 repeat.sh。

```bash
cd /home/ai/wangky/physics/D6Adapter/results/step01-20261215-122702-3tByYx
bash runner/verify.sh --quick
bash runner/verify.sh --full
bash runner/verify.sh --artifacts
python3 -B runner/inventory.py selftest
bash runner/replay.sh
```

- `--quick` 用于同机复查，重新读取工程源码、关键库、实际构建输入及配置文件，其他旧输出还要求文件身份、权限、大小与纳秒时间戳一致。原目录变化后返回非零。`--full` 重算两个原目录的内容清单，检查真实内容和 Git 逻辑状态。两种检查均会比对固定的关键库和 SDK 文件。`--artifacts` 复核五份快照及逐成员清单。全量重算与完整回放耗时较长。
- `runner/replay.sh` 在 `results/replay-*` 和 `build/replay-*` 中分阶段重放。现有 D6 默认构建、首轮 SIMD、单精度和复杂场景仍保留各自的非零退出状态。回放会核对预期失败、测试名称、轨迹、日志、性能工作量和哈希。出现差异应分别查看阶段日志，不要自动覆盖基线或放宽阈值。
- 本轮各阶段逐段执行。汇总与差异检测在独立数据副本上复验，修改一个轨迹指纹会触发失败。未额外从头运行一次全套回放脚本。工作区检查自测覆盖源码、CMakeCache、新增未跟踪文件、新增忽略文件、删除与无变化。
- `runner/` 包含所有测试和校验驱动，`before/`、`after/`、`inputs/`、`snapshot/` 固定输入和校验记录，`d6/`、`linux_*/`、`glad/` 保存外仓各配置，`host/` 与 `clean/` 分别记录旧程序和全新构建，`probe/`、`perf/`、`timing/` 保存原型和性能结果。历史失败和单独探测配置也保留在服务器。未更改 Kinova 实验、未提交或推送原仓。
- 下一步按 [执行顺序](execution-plan.md) 建立独立工程和依赖边界，先证明单份 Bullet、动态库可隔离及无插件时宿主行为不变。原型没有正式注册 API、版本化 C 接口和完整生命周期，不能替代后续步骤。
