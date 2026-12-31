# D6Adapter 双精度专项顺序 4

## 结论

已统一外部接口边界，并验证新库与冻结宿主结果一致。**双精度与原版全量数值等价依然未通过**。两个判断各用独立证据，见 [gate.json](gate.json) 与 [原始数值报告](numeric/summary.json)。不改原始容差、数据或判定脚本。

4090 上的工程为 `/home/ai/wangky/physics/D6Adapter/precision-v2`，正式结果为 `/home/ai/wangky/physics/D6Adapter/results/d6-fp64-step04-20261219-2054/verified`。适配器仍是外部独立工程。没有提交或推送 Git。使用 [交接文档](HANDOFF.md) 中的命令复跑。

## 各层改动

| 层次 | 统一后的处理 | 保留范围 |
|---|---|---|
| 约束构建 | 新增 `D6NJointV2` 双精度输入，按字段一次投影到 `D6XJointV2`。含双端帧、六轴、各类限位、目标、驱动、质量和惯量倍率。64 位对象号、枚举、标志和符号零单独保留 | 原版构行库和参数、约束行仍为 FP32。encode 只管表示范围。物理有效性和对象约束继续由 create、update 或原版 setter 检查 |
| 行与帧 | `widen` 只读取有效行，精确提升雅可比、误差、目标、边界、启用修饰项，保留原顺序、轴、种类、标志和 SolveHint。未启用的修饰字段清零 | 不填充尾部脏数据，不改端点符号，不做预处理或坐标变换。原版参数仍保留四元数符号，实时宿主姿态由 Bullet 基矩阵还原 |
| 后端准备 | 质量、主逆惯量、倍率、速度和响应进入原版策略时沿用 FP32 边界，宿主读取保留 `btScalar`。时间步同时检查宿主值和原版正规正 FP32 值。投影库校验实际使用的冲量，原生 FP32 行在种子和更新时检查转换前后边界 | `D6MetricV1`、策略系数、计划及 `D6CacheV1` 仍是原版精度。后端准备和 TGS 行的实际精度由后端决定，运行时检查 `D6CReportV2.native_float`。没有用 FP32 预览覆盖共享刚体 |
| 求解、反馈和归档 | 读取真实宿主 COM、速度、局部主逆惯量和原有反馈，区分宿主断裂阈值与双阶段 FP32 比较值。保留旧失败状态、断裂和缓存失效处理 | 方式一和三 A 的 D6 仍走 PGS，方式二和三 B 走宿主已迁入的 PhysX TGS。Bullet 仍负责刚体和共享世界、原生 SI/PGS 约束、调度与写回。原版 TwoPhasePGS 保持可选，原版独立运行仍是 FP32。未改求解内核、积分公式、归档格式或四条路由 |

### 精度合同

* 使用 `D6XApiV2.extension` 查询 `D6N_EXT_HOST`。现有结构和表尺寸、入口、归档版本均保持不变。新扩展只在与精度匹配的适配器宿主库提供。
* `D6N_CURRENT` 查询当前配置。链接 `D6B::Host_float` 时可请求 `D6N_REQUIRE_FP32`。双精度宿主拒绝该要求，两种宿主都拒绝全链路 `D6N_REQUIRE_FP64`，因为原版构行、策略与缓存含固有 FP32 数据。请求不会修改全局状态或切换算法，使用时仍需查询原有路由 capabilities。
* 13 个域包括参数、帧、原始行、原版度量、计划、策略系数、投影缓存、双阶段断裂比较、宿主刚体、宿主冲量、反馈、宿主断裂阈值、步长。所报宽度指对应表示，读取载体是 double，不能恢复已经丢弃的位。
* `project` 默认返回可表示值与舍入标志。`D6N_DT` 同时给出源版步长和舍入标志。`D6N_EXACT` 只针对请求的那次转换，不能保证后续运算精确。例如双精度宿主下 `1 + 2^-32` 在 BODY 域完整保留，PARAMETER 域返回 1，要求精确时返回 D6X_RANGE。双阶段源版阈值按原版规则饱和或渐进下溢，须另外查 PHASE_BREAK。
* 公开输入拒绝非有限、超范围、非零转零，保留可表示次正规数和负零。旧转换入口保留容量及批量原子检查，投影库保留 D6_INVALID。内部派生值按原版边界舍入，允许极微小量下溢。扩展要求最近偶数舍入和渐进下溢，x86-64 拒绝 FTZ、DAZ 及非默认舍入，不更改调用线程模式。失败无部分输出的保证针对转换与查询，世界整步回滚继续遵守原世界协议。
* D6L 物理状态保留宿主宽度，源版快照和可复用缓存继续分别按其合同保存、清理或失效。四条路由双向试读不同宽度的存档均返回 D6_INVALID，世界状态未变。不支持跨精度直接恢复。

## 接入示例

解压交付包后运行 `bash sdk/verify.sh /tmp/d6n-consumer-新目录名`，选择 tree 或 public2 中的一套，链接与现有 Bullet 完全一致的宿主精度。以下代码接在已加载 provider、已申请 session 且已有 joint 描述符之后。完整建世界、求解和恢复示例在 SDK 中的 `client/precision_routes.cpp`。示例中的 check 对非 D6_OK 立即返回错误。

```cpp
#include <d6n/host.h>
D6NHostV2 n{};
check(api.extension(session, D6N_EXT_HOST, D6N_ABI_V2, sizeof n, &n));
D6NRequestV2 q{D6N_ABI_V2, sizeof q, D6X_ROUTE_3B, D6N_CURRENT, 0};
D6NContractV2 c{};
check(n.contract(&q, sizeof q, &c, sizeof c));
D6NJointV2 wide{};
check(n.decode(&desc, sizeof desc, &wide, sizeof wide));
wide.backend = c.backend;
wide.desc.axis[0].target_velocity = 0.5;
D6XJointV2 ready{};
check(n.encode(&wide, sizeof wide, D6N_EXACT, &ready, sizeof ready));
check(host.create(session, world, &ready, sizeof ready, &joint));
// Apply forces and advance through the existing host or prepared API.
D6NStateV2 state{};
check(n.inspect(world, joint, &state, sizeof state));
```

`contract` 描述所选路由，实际混用需要将同世界 Bullet 与已迁入的关节按对应方式注册。转换后的描述符也可以交给现有的 prepared 创建入口。已有客户端可继续直接使用旧 API。

## 验证结果

| 验证 | 正式结果 | 证据 |
|---|---|---|
| 常规及 ASan、UBSan 与泄漏检查 | 各 154/154，包含双精度和单精度各四条真实混合路由、无损转换、极值、反向存档、树步长 | [常规](final/ctest.log) · [清理器](checked/ctest.log) |
| 旧版及独立消费 | V1 各 55/55，原安装示例 5/5，异路径解压后 tree 与 public2 各 50/50，含 C11 布局编译与 C++ 实际运行 | [float](final/v1-float.log) · [double](final/v1-double.log) · [消费端](consumer.log) |
| 构行与预处理 | 7,696 输入、51,319 行、1,129,018 项比较，差异 0。61,432 份计划差异 0。沿用原始输入中的 17 份合法拒绝及 8 份只能正向映射的计划 | [构行](final/oracle.log) · [投影](final/corpus.log) |
| 原版 D6、内置关节、SDK | 15,360 样本，两精度原始行差异 0。tree 和 public2 各 16 份文件完全复现顺序 21。原始比较均返回 1，唯一 unexpected 为 double/phase | [原始输出](numeric.log) · [逐行误差](numeric/phase-deltas.csv) · [基线](baseline.log) |
| 原有固定预算矩阵 | 两精度各 96 组加 1、256 关节链，196/196 条轨迹、7,840 帧与历史宿主完全一致。核对状态、冲量、种子计数和逐帧摘要。本轮不测时间 | [摘要](matrix/summary.json) · [明细](matrix/trials.csv) |

原有双精度差异仍集中在 lock_x_pair 和 limit_pair。位置 RHS 超差 26 个、速度 RHS 超差 27 个，最大绝对差约 5.742×10⁻⁶。位置和速度累计冲量及边界无超差。原版 TGS 与 PGS 跨算法对比沿用历史诊断分类。冻结基线相对原版的双精度位置验收仍为 56/96，另有 256 关节链超差。196/196 仅说明相对历史宿主轨迹不变。没有增加容差或宣称性能提升。

## 修改文件与审计

* `CMakeLists.txt`、`overlay.py`、`include/d6q/revision.h` 负责独立构建和旧版本标记，标记与上轮逐字节比对。生成变化见 [precision.patch](final/precision.patch)，包含 core.cpp、host.cpp、internal.hpp、detail.hpp、world.cpp、project.cpp 与 btSolverHooks.cpp 的构建副本。
* `host.h.in`、`numeric.hpp`、`binding.inc` 定义转换策略、公共头生成和运行接口。生成的 [host.h](final/host.h) 与 [关节字段](final/Joint.fields)、[行字段](final/Batch.fields) 可直接核查。
* `boundary.cpp`、`routes.cpp`、`c11.c`、`matrix41.py`、`test.sh`、`validate.sh`、`sdk.py`、`bundle.py` 用于复测和独立交付。`REPORT.md`、`HANDOFF.md`、`SOURCE.sha256` 为记录、交接和摘要。
* 试跑发现版本头缺失及 V1 负步长提前返回遗漏诊断。正式版本补回版本头并复用原有失败路径。打包器改为核对生成头和安装头，避免依赖旧回归收尾时复制的证据文件。核对编译输入与打包输入时只允许此打包器变化，适配器源码一致。原项目的完整基线、Git 状态和构建配置已按原协议比较，未修改两个原项目。
