# 顺序 3 交接与验收 · 统一外部参数及对象接口

运行编号 `step03-20261215-132634-final`。4090 的独立工程位于 `/home/ai/wangky/physics/D6Adapter`。宿主适配器 1.1.0，新旧调用方共用构行库 1.0.0、C ABI V1。本次用户要求的接口范围是刚体与世界端点上的外部 D6。使用与参数约定见 [README](../README.md)。

## 实现与边界

| 层次 | 新增或修改的相对路径 | 实际实现 |
|---|---|---|
| 约束构建 | `include/d6adapter/joint.hpp`、`src/parameters.cpp`、`src/detail.hpp` | 版本化参数、六轴运动、线性区间和距离、Twist、Cone、Pyramid、三种角驱动配置、八个驱动槽、相对目标、四个逆质量和逆惯量倍率、帧校验 |
| 后端准备 | `src/joint.cpp`、`src/adapter.cpp`、`include/d6adapter/adapter.hpp` | 分辨静态刚体与世界，转换局部帧和质心帧，保留带符号的相对姿态。由同一份外仓构行结果输出雅可比、行标志、锚点、力臂、质量倍率，检查数值、掩码、提示及容量 |
| 生命周期和求解接入 | `src/joint.cpp`、`src/loader.cpp`、`include/d6adapter/module.hpp` | 宿主注册、变更、后端选择、预览、诊断、释放、错误说明。直接复用宿主约束生命周期和两条现有求解路径 |
| 示例与安装 | `examples/mixed.cpp`、`examples/installed.cpp`、`tools/installed.sh` | 混用示例改为同一 Joint API。独立调用程序只依赖安装后的适配器、宿主头文件、宿主库及运行时构行库 |
| 编译与测试 | `CMakeLists.txt`、`cmake/Inputs.cmake`、`tests/Tests.cmake`、`tools/accept.sh`、`tools/audit.py` | 增加头文件指纹、精度检查、安装和回归矩阵 |
| 专项验证 | `tests/parameters.cpp`、`tests/ownership.cpp`、`tests/frames.cpp`、`tests/joint_rows.cpp` | 参数、生命周期、帧、角度连续性、实际构行、限幅及响应 |
| 文档 | `README.md`、`docs/STEP03.md` | 使用合同、证据路径及移交说明 |

### 约束构建

`Parameters::defaults` 从已加载的提供者取得初始值。底层仍是 `D6DescV1`，保留热切换时暂未激活的参数。`locked`、`limited` 以 Axis 索引，`driving` 位号与外仓 PxD6Drive 一致。三种角驱动配置独立决定哪些槽可以出行。设置开关不会擅自清除其他槽或改变轴运动。常规参数校验可调用 `validate`，注册和变更还使用两端当前位姿及所选后端预检。

外仓 `D6/bullet/PhysX D6/PhysXD6DrivePrep.cpp` 中的 `prepareD6Drive` 仍是唯一外部 D6 构行入口。沿用顺序 2 的七个外仓编译单元，`src/prep.cpp` 与 `include/d6adapter/prep.h` 保持不变。构行库实际 SHA-256 与上轮一致。

```text
8f9db3d6b20b6440da221b648ef7cd742b6822e70fe2f04c6e38ae0cf1055e4e
```

### 后端准备

- 真实端点读取位置和 `getCenterOfMassRotation()`。通用回调可能为静态刚体提供单位变换，单纯读取矩阵也不能恢复输入四元数的符号。世界帧绑定实体后转换为 Actor 帧，世界空端才跟随原点平移。Com 帧随质心，Actor 帧通过当前偏移转换。
- 扩展角使用两端世界关节四元数的相对姿态选择符号。首次采样保留输入符号，亦可显式播种。只在实际回调构行成功后推进历史，预览和改参预检不推进。后端切换保留连续性。改变参考帧方向或切换扩展角开关会重设历史。测试覆盖正负 170°、190°、270°、310° 与常规模式的最短角。
- `D6BatchV1.anchor` 保留两端几何锚点。传给宿主的 A 端求解锚点从 B 出发，仅扣除锁定线轴上的相对位移投影。B 端及相对 A 端质心的偏移保持原语义。第二端雅可比符号由宿主转换一次。保留力或冲量限幅全局开关和逐行加速度、弹簧、阻尼、恢复、输出力等标志。

### 求解与生命周期

`Joint::create` 使用 `btPhysXTgsDynamicsWorld::getConstraintLifecycle().createConstraint` 注册一个自定义约束。主步内仍由世界调度，PGS 使用 Bullet SI，TGS 使用 bullet_p 已迁入的 PhysX TGS。原生 Bullet P2P 和迁入的 Fixed 继续通过各自的后端运行。没有另建第二个世界、重复积分或引入外仓 Bullet。宿主自带的 D6 只用于示例对照。外部模块缺失或语义不支持时明确报错。

`update` 先检查输入、端点、轴因子和真实构行，再一次提交参数与路由。运行中显式写操作返回 D6_BUSY。世界或刚体先行移除时宿主回调令句柄失效并释放库引用。若回调中由应用直接析构所有者，旧连接器会保活并且不再输出新行。请在步后调用 `Joint::collectRetired(world)` 回收，或由宿主移除相关对象时回收。不可在同一世界并发读写。

## 复测

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step03-20261215-132634-final
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
W="$PWD/build/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
for m in float double; do
    "$C/ctest" --test-dir "$W/$m" -R 'parameters|ownership|frames|joint_rows|mixed_loaded' --output-on-failure
    "$W/$m/d6_example" "$SO"
done
bash tools/installed.sh "$I"
# 新建一批完整验收，保留已验收结果
bash tools/accept.sh
```

原始日志位于 `results/step03-20261215-132634-final/`。每种配置均有 `command.txt`、`configure.log`、`build.log`、`install.log`、`test.log`、`results.xml`。独立安装调用结果为 `consumer-f3ee4c/{float,double}.log`。链接审计见 `audit.log` 与 `audit/summary.json`。前后依赖核查分别见 `guard.log` 与 `after.log`。

| 配置 | 已通过的 CTest 执行次数 |
|---|---:|
| prep | 2/2 |
| float、double | 各 8/8 |
| off-float、off-double | 各 1/1 |
| combined | 9/9 |
| sanitize | 9/9 |
| 合计 | 38/38 |

计数包含不同构建中重复运行的测试。ASan、UBSan 覆盖新工程，沿用的宿主静态库未重新插桩。独立安装调用另计。

1. 逐一核对 729 种运动组合、八个驱动槽、三种角驱动配置和 53 组负例。每种宿主精度下，PGS 和 TGS 分别在单个已注册关节上完成 729 次改参和真实仿真，各获得 4,131 行。
2. 每个后端分别按力和冲量两种单位运行 13 个场景，每组 50 行，覆盖全部 13 类行和七种行标志，含零行、20 行满容量、容量不足时保持输出不变。回调输入重放至外部库，逐行核对结果。饱和线性与角驱动另用解析冲量检查两端速度和反馈。独立直接源码对照保留顺序 2 的 10 组 28 行测试。
3. 验证静态非原点、世界端 A/B、旋转偏移、质心及原点通知、预览、零步、三个子步、错误拒绝、ID 复用、句柄或宿主先析构、运行中拒绝写入、延迟回收及库保活。
4. 两种精度各跑外部 D6 与 P2P、外部 D6 与迁入 Fixed、三者同时使用且 D6 走 PGS 或 TGS，共八组，每组 512 步。输出与顺序 1 基线日志逐字节一致。与宿主自带 D6 的同场景对照中，单精度报告的最大位置和速度差均为 0，双精度最大值分别为 4.20×10⁻⁹ 和 5.09×10⁻⁸。仅适用于这些场景。
5. 安装后独立编译，保持 ID 601，PGS 256 步跟踪目标 0.5，在线切换后再用 TGS 256 步跟踪 −0.25。单精度两阶段末位置为 0.49999917 和 −0.24999914，双精度为 0.49999914 和 −0.24999908。

## 交接边界

- 两个原仓只读。D6 固定在 `c5565bd`，bullet_p 固定在 `1840a19` 及顺序 1 保存的实际工作区。快速检查核对 D6 的 12,969 个条目和宿主的 82,995 个关键条目，其余 163,706 个按文件身份及纳秒变更时间比对。未重新哈希全部旧构建数据。原协议和既有结果保留。
- 适配范围为普通刚体和世界端点。外仓构行计算保留 float，双精度宿主也通过 float 合同。无限圈计数、Articulation link 端点、整步失败后的状态回滚、存档恢复均未在本步实现。最近一次成功构行只反映回调成功，完整步的状态另查宿主 `getTgsStatus()`。
- 外仓特有预处理、消行、微小弹簧或响应策略在宿主路径仍返回 D6_UNSUPPORTED。TwoPhasePGS 的缓存、整组速度重启和性能收益需单独实施与验收。此次验证的是统一接口、构行与既有 PGS/TGS 的接通情况。本轮未重跑顺序 1 的全宿主验收、复杂场景 SDK 比较或 Windows 专项。
