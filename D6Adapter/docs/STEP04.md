# 顺序 4 交接与验收 · 外部 D6 原始约束构建

服务器 4090，项目 `/home/ai/wangky/physics/D6Adapter`。运行编号 `step04-20261215-134825-final`。使用 Linux x86-64、GCC 13.3、CMake 4.4.4。接口仍为 C ABI V1，构行库 1.0.0，宿主适配器 1.1.0。

**结论**　在本轮 7,696 组输入中，有 7,679 组得到合法批次，17 组双方均拒绝。按原顺序逐项核对 51,319 行、1,129,018 个字段，差异为零。两份逐行 TSV 的 SHA-256 均为 `be70ffac1da06f783d09972761ca2132f955360ff71f14866e439d7b7a0536b7`。

## 1. 约束构建

核对发现顺序 2 已在 `CMakeLists.txt` 中按绝对源路径直接编译了七个 .cpp，顺序 3 已用 `Joint` 接通对象。顺序 4 保留这条构建路径，补齐类型核对和独立逐项验收。七个单元位于同级 `D6/bullet/PhysX D6/`。前三级也提供独立的线性关节入口及常量支持，完整 D6 的一次构行从 `prepareD6Drive` 进入，沿 D6Limit、D6Lock 到 Linear3。不会为了测试而把七个入口依次重复执行。

| 外仓源文件 | 对应职责 |
|---|---|
| PhysXJointPrep.cpp、PhysXHardPrep.cpp、PhysXLimitPrep.cpp | 线性驱动、硬约束、限位及相应常量支持 |
| PhysXLinear3Prep.cpp | 线轴驱动、限位、锁定及力臂 |
| PhysXD6LockPrep.cpp | 角轴锁定、单摆动轴和半周特殊分支 |
| PhysXD6LimitPrep.cpp | Twist、Cone、Pyramid、单摆动限位 |
| PhysXD6DrivePrep.cpp | 角驱动、距离及最终六轴行序、行身份与运动掩码 |

`src/prep.cpp` 增加编译期校验，逐一检查 13 个源行类别、运动与角驱动配置、预处理枚举、七个标志和求解提示。C 接口保留原始轴、种类、数组位置及符号，`include/d6adapter/prep.h` 补充了使用约定。未复制约束算法，未替换原仓特殊分支，未改变 C 结构布局。Release 的 `libD6Prep.so.1.0.0` 与上轮 SHA-256 相同，值为 `8f9db3d6b20b6440da221b648ef7cd742b6822e70fe2f04c6e38ae0cf1055e4e`。

### 独立原项目对照

- 参考端使用顺序 1 由 D6 原项目 standalone 构建生成的 `build/step01-20261215-122702-3tByYx/d6/bridge/libPhysXPrepBridge.a`，SHA-256 为 `6445905d141c5700d0ed83da3689293415836c734ab13ce1c4d2b73a05765a39`。CMake 先核对哈希，链接映射再次确认 `PhysXD6DrivePrep.cpp.o` 来自该库。该存档只链接到测试程序。
- `tests/row_equivalence.cpp` 独立组装原生 D6Drive 和带符号的两端 PxTransform，直接调用原项目 `physxbridge::prepareD6Drive`。外部端的 ABI 样本经动态加载、查询和 prepare 生成。宿主样本直接读取已保存的 `lastPrepared` 输入与结果，比较时不会用同一插件重算期望值。
- 对照程序独立于宿主求解路径。常规独立源码和消毒器配置另外编译原始七个源文件运行同一套构行样本。既有 `tests/direct.cpp` 的 10 组固定输入、28 行对照保留，未重复计入上方统计。

### 逐项判定

先检查接受与拒绝、批次数量、locked、limited、driving 和对应下标。每行的 22 个字段包括 kind、axis、flags、solveHint，两端线性和角向 Jacobian 的 12 个分量，几何误差、速度目标、最小和最大冲量，以及联合体的两个 32 位字。序号是额外的匹配键。axis 为 −1 时保持耦合行语义。无排序、无合并、无符号修正。整数相等，浮点比较全部 32 位，包括负零，容差为零。保留未启用的联合体位模式，不把它们解释为有效弹簧或反弹参数。原结构纯填充字段 pad 和未用行槽不属于原始行语义。

## 2. 后端准备

宿主捕获位于转为求解器行之前的原始 C 批次。每个真实子步由同一个注册关节构行一次。零步不构行。改参预检和显式预览另计，不计入求解回调次数。单独验证两端质量与惯量倍率、几何锚点及力臂，这些信息由适配器补齐，原生 D6DriveRows 不直接返回锚点。后端所需的锁定投影、第二端符号处理和力限幅时间换算不进入原始行比对。

| 用例组 | 输入数 | 原始行数 | 说明 |
|---|---:|---:|---|
| 特殊参数与近奇异 | 238 | 532 | 包含 17 次双方拒绝、36 个合法空批次和 2 个满 20 行批次 |
| 六轴组合 | 4,374 | 33,751 | 729 种运动组合 × 3 种角驱动配置 × 两种端点顺序。两端位置、姿态、偏心帧、倍率和驱动按固定种子生成 |
| 单精度 PGS、TGS | 各 771 | 各 4,259 | 真实宿主回调捕获 |
| 双精度 PGS、TGS | 各 771 | 各 4,259 | 同一构行库，宿主数据在入口转为外仓 float |
| 合计 | 7,696 | 51,319 | 48 个合法空批次、10 个满容量批次，全部 13 类行及七个标志 |

专项覆盖 ±π、正反扩展角、两种半周姿态构造、SLERP 有刚度和纯阻尼、单角轴锁定、摆动折返、距离与软限位阈值两侧相邻 float、零与极小响应、预处理选项、Cone 与 Pyramid 同开、零宽区间、反弹、反向端点和不同质心偏移。精确半周锁定时角向对角分量为 `0x34000000`。正反两侧和单轴平行时的导数均按实际分支核验。4,559 个非空 ABI 输入同时检查少一个行槽会拒绝且保持输出不变。

两个反例只改动临时捕获副本。一处把 `linear0.x` 从 `0x3f800000` 改到 `0x3f800001`，另一处交换前两行。检查程序均在 `host32_PGS_motion_001_f1` 第 0 行指出首个不一致字段。详见 `rows/onebit.log` 和 `rows/order.log`。

## 3. 求解回归与范围

本轮保留 Bullet SI 的 PGS 路由和 bullet_p 的 PhysX TGS 路由。外部 D6 与原生 P2P、与迁入的 Fixed、三者同用且 D6 分别选 PGS 或 TGS，两种精度共八组，每组 512 步，输出与顺序 1 日志逐字节一致。宿主独立构建与禁用插件行为、加载释放、改参、后端切换和原有错误检查保留。

| CTest 配置 | 通过 |
|---|---:|
| prep | 3/3 |
| float、double | 各 8/8 |
| off-float、off-double | 各 1/1 |
| combined、sanitize | 各 10/10 |
| 合计 | 41/41 |

次数含不同配置下的重复测试。消毒器仅覆盖本次编译的单元。不同后端的最终迭代误差、速度重启、缓存策略、预处理和性能优劣不由原始行一致性证明。非默认策略可以在构行层接受，宿主尚不支持的执行选项仍明确返回 D6_UNSUPPORTED。双精度宿主未改变外仓 float 算法。未测试 Windows MSVC 或其他外仓版本。

D6 固定为 `c5565bd`，bullet_p 为 `1840a19` 和顺序 1 实际工作区。两原仓继续只读。前后快速核查分别检查 D6 12,969 个条目和宿主 82,995 个关键条目，宿主其他 163,706 个条目按身份及纳秒变更时间核对。旧实验结果、原项目和顺序 1 至 3 结果保留。

## 4. 复现与证据

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step04-20261215-134825-final
W="$PWD/build/$I"
R="$PWD/results/$I/rows"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
"$W/prep/row_equivalence" "$SO"
OUT=$(mktemp -d "$PWD/results/replay-XXXXXX")
"$W/prep/row_equivalence" "$SO" "$OUT" "$R/float.pairs" "$R/double.pairs" "$R/frames32.pairs" "$R/frames64.pairs"
cmp "$OUT/original.tsv" "$OUT/external.tsv"
python3 -B tools/show_row.py "$R" short_halfturn_equal 0
# 需要重新生成全部宿主捕获时，以下命令新建完整批次
bash tools/accept.sh
```

- 结果在 `results/step04-20261215-134825-final/`。开箱查看导出包时用 `evidence/rows` 替换示例中的 R，`tools/show_row.py` 只需 Python 标准库。
- `rows/cases.tsv` 每行记录输入名、来源、接受状态、错误码、行数和三个掩码。`inputs.bin` 按相同次序紧密存放 592 字节的 D6InputV1。两种精度的 .pairs 以 D6PAIR01 开头，此后每条是 64 字节名称、592 字节输入和 1,836 字节输出，平台字节序为小端。
- `rows/original.tsv`、`rows/external.tsv` 保留双方实际行数据。前两列是名称和序号，四列整数为十进制，18 个浮点字段为八位十六进制原始位。统计见 `rows/summary.json`。后端构建和程序链接证据见 `audit.log`、`audit/oracle.loads`、`prep/row_equivalence.map` 及各配置的 `test.log`。
- 文件变动还包括 `cmake/Inputs.cmake`、`tests/Tests.cmake`、`tests/corpus.hpp`、`tests/edges.hpp`、`tests/capture.hpp`、`tests/frames.cpp`、`tests/joint_rows.cpp`、`tools/accept.sh`、`tools/audit.py`、`tools/installed.sh`、`tools/check_rows.py`、`tools/show_row.py`、`README.md` 和本交接文件。捕获文件只由测试程序在显式指定新路径时写入，生产构行不记录日志。
