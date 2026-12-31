# 顺序 14 交接记录

本阶段针对 D6 外部接口的 C02 参数域、四元数归一化和单关节原子更新。工作基于双精度专项顺序 13 的清理后保留基线。4090 工作根目录为 `/home/ai/wangky/physics/D6Adapter`。本次代码放在 `parameters-v2/`，构建放在 `build/d6-param-step14-20261221-01/`，证据放在 `results/d6-param-step14-20261221-01/`。未修改 D6、bullet_p、PhysX 或顺序 13 的交付与验收数据。没有推送。

## 结论和边界

- 原版独立 D6O 参数入口、四种宿主混合方式以及显式启用的 SDK 保护入口，在下列测试范围内通过。新扩展通过 D6X 会话查询，不改变既有 V2 表大小。
- 顺序 13 的 C02 原判保留。原版 Release SDK 的直接调用仍有 29 项断言失败。未开启保护时，应用仍可能把非法姿态交给未进行这些检查的 SDK。不要把外部路径的通过写作上游 Release 已修复。
- 顺序 14 保持独立进程采用 FP32 TwoPhasePGS。Host_double 的状态精度和 D6 源描述的 FP32 精度各自保持原合同。没有引入新的求解后端或放宽原有数值阈值。
- 此处原子性指同一所属线程、步外、单关节参数输入校验及原生设置的提交。SDK 组合入口保证非法姿态在第一次写入前被拒。未测试耗尽 64 位修订号或缓存计数器、进程崩溃、跨线程并发写或 SDK 内部意外失败。未声称覆盖所有任意浮点组合。

## 层次和文件

| 层次 | 新文件 | 工作内容 |
| --- | --- | --- |
| 公共接口 | parameters.h、client.inc | D6U_EXT_PARAMETERS，查询 D6UParametersV2，校验版本、长度、空指针和状态，预览与提交分开 |
| 约束构建 | joint.inc、overlay.py | 输入逐字段映射。复用 construction-v2 的 setter 和原版 prepareD6Drive，以当前两端 COM 姿态生成掩码及原始行，保留序号、Jacobian、误差、速度、界限、标志和 SolveHint |
| 配置提交与失效 | overlay.py、joint.inc | 原版 setParameters 每次只接收原始描述符。完整配置幂等更新保留最近行。联合变更参数与缓存选项时，先预检姿态、候选行及修订号，再处理可能拒绝的缓存启用，最后执行原生设置 |
| SDK 直接调用 | sdk.hpp | 独立 SDK 编译单元使用，保护本地姿态、目标姿态及三姿态组合，非法输入一次 eINVALID_PARAMETER 回调 |
| 独立测试 | abi14.c、original14.cpp、domain.hpp | V2 协商、381 个样本、浮点边界、归一化次数、无效更新及后续轨迹对照 |
| 宿主回归 | host_domain.cpp、host14.cpp | 已安装的 D6B 和 D6J 接口，四路、两种宿主标量，双精度动态配对 |
| SDK 对照 | sdk_controls.py、sdk_driver.cpp | 冻结源文件及编译参数，分别执行 Release/Checked 直调与保护入口，保留原用例与原判据 |
| 构建与交付 | CMakeLists.txt、engine.sh、test14.sh、consumer.cmake、package.sh、run.sh、gate.py、USAGE.md | 生成新目录、两种编译模式、外部消费与验收。SOURCE.sha256 固定本模块文件 |

生成方式与 performance-v2 的批量载荷扩展相同。先校验 external-v2、original-v2、performance-v2、construction-v2 清单，再在独立构建目录生成 D6O 客户端和工作进程。源码差异见 `qualification/normal/parameters.patch`。扩展沿用 D6Q，进程内部协议增加两条命令，客户端与进程需成套替换。

## 约束构建

1. 区分原始构行与设置参数。直接构行保持原版严格的 isUnit 校验，有限且模长距 1 小于 1e-3。对象创建或设置使用 isSane，有限且模长距 1 小于 1e-2，同时检查两端位置。阈值由原版 FP32 PxQuat 函数计算，十进制边界的实际结果以浮点运算为准。
2. 两端局部帧和角目标四元数各归一化一次。单位输入也经过原版操作，保留符号。预览返回的描述已归一化，不能作为下一次原始输入重复提交。map.cpp 在确认四元数合法前不以它构造 PxTransform。固定的非幂等样本能区分归一化零次、一次和两次。
3. D6U.preview 调用与设置参数相同的未续接符号的当前 COM 姿态做候选构行。D6O.get_joint 仍返回调用方的原始配置。宿主 D6B/D6J 的 get 保留其已有的已归一化描述语义。预览不会修改原关节，不用于替代带连续角度历史的下一步求解。
4. 检查范围含三线性轴运动与区间、角锁定与限位掩码、Twist、Swing、Cone、Pyramid、Distance、SLERP、驱动参数、目标速度、弹簧与阻尼、力限、质量和惯量倍率、预处理、布尔标志、非有限值及未激活字段。381 个用例以原版 25 个非法样本开头。

## 后端准备

- 原始构行复用原有模块，不向求解循环另插入一次预览。显式预览和提交分别检查调用时状态。只在同时修改描述、选项且请求缓存时额外预检，避免参数写入后缓存启用才报错。
- D6O 描述可携带 allow_pair_reduction。原版 btPhysXTwoPhase.h 将 reduceOpposedLimits 限定在 MLCP 的等式阶段。此项对独立 PGS 不生效。宿主 PGS 和 TGS 延用 D6_UNSUPPORTED 显式拒绝策略。需要该算法的场景留给历史分支专项。
- 不改变原有零行、质量响应、预处理策略、后端选择、热启动或写回公式。参数被接受只表示输入合法，不承诺任意退化质量及碰撞配置都能成功完成求解。

## 求解、反馈与状态

| 调用 | 成功语义 | 非法输入 |
| --- | --- | --- |
| D6U.preview | 只读候选规范化输入、掩码、原始行和当前修订号 | 输出缓冲和原关节不变 |
| D6U.set_parameters | 每次成功按原版推进一次修订号，触发唤醒，失效旧行、冲量、缓存及反馈。切换 extended_limits 清除连续种子 | 原配置、姿态、修订、反馈及既有缓存保留 |
| D6O.update | 相同配置保留已求出的行。仅选项变更不增加参数修订号，按原生选项语义失效。参数变更沿用原生 setter | 保留配置与求解状态 |
| D6B/D6J 创建与 host.update | 继续使用已交付宿主接口。成功设置时一次归一化，失效后首步冷启动，后续恢复复用 | 检查行、冲量历史、热启动记录、反馈、力和力矩、姿态、激活与路线以及后续求解 |

方式一的外部行和 Bullet 原生行使用 PGS。方式二的外部行与迁入约束使用 TGS。方式三 A 的外部行进 PGS，方式三 B 的外部行进 TGS，两者都与另一个后端交错。独立进程没有插入四路求解循环。旧的严格 host.create 保持原有入参合同，有归一化需求时用 create_source 或 D6J 的 create。

## 验收记录

| 测项 | 实际结果 | 相对本次结果目录 |
| --- | --- | --- |
| 旧基线与原仓 | 开始全检、完成快检通过，保留条目 297975，文件 241333 | before.log、after.log |
| 原版独立进程与载荷 | 常规、ASan/UBSan 各 6/6，原版对照 122 步 43144 个字段相同。载荷各通过 16682 项 | qualification/normal、sanitized 及对应的 -loads 目录 |
| C02 原版 D6O | 8926 项通过，381 个样本中 128 个接受、253 个拒绝。3 步独立世界对照一致。36 个临界探测，4 个构造，3 个非幂等样本实求行逐字节一致 | qualification/tree02/full.log |
| D6B 参数域 | 四种路由，各在 float、double 执行创建和更新，每组 127 接受、253 非法拒绝、1 专用选项不支持 | qualification/tree02/full.log |
| D6J 与真实混用 | Host_double 21 组配对，210 次实际求解，546 次额外非法更新。381 个输入逐组检查，共 2667 次创建、5313 次非法拒绝、21 次专用选项拒绝。各对继续求解记录一致 | qualification/{tree02,fresh02,san02}/full.log |
| 消费端 | 原交付 tree、public2、ASan/UBSan tree 各 9/9 | qualification 下上述三个目录的 results.xml |
| 顺序 13 四路 | tree、public2 各 917 对和 605 个反例，帧及事件摘要都匹配 | four.log |
| SDK | Release 直调 4103 项中失败 29，17 项回调检查、11 项读取值保持检查、1 项回调合计。Checked 直调 4103 通过，两种受保护入口各 4103 通过，并各验证三组非法和一组合法组合更新 | controls03/summary.json、*.err、*.out、sdk-calls.patch |
| 独立交付 | 解压到带空格的新路径，C11 单独 1/1，带可选数学头文件的 C/C++ 2/2 | package/ |

前期诊断目录与日志保留。controls01 纠正失败项分类口径，controls02 修正包装测试入口命名，host01 修正签名样本路径和 MLCP 能力分类。早期 normal-loads 的构建模式参数已更正。正式判定采用 gate.py 显式列出的 controls03、qualification、package 及完整性日志。新矩阵为增量 C02.csv，不覆盖顺序 13 的 5 行。

## 操作

在 4090 的 D6Adapter 目录运行以下命令。第一组只读。严格选项计入未改动的 Release 对照，预期退出码 3。第二组按新标签从头复建，需要保留的顺序 13 SDK、原版工具链以及顺序 19 的编译与错误日志。复建耗时包含旧基线全检及 Checked SDK 重编译。

```bash
R="$PWD/results/d6-param-step14-20261221-01"
python3 -B parameters-v2/gate.py "$R"
python3 -B parameters-v2/gate.py "$R" --strict
```

```bash
bash parameters-v2/run.sh
```

独立使用见 USAGE.md 及包内 example/abi14.c。打包文件位于本次结果的 package/D6U-linux-x86_64-step14.tar.gz。后续顺序 15 处理原版连续运动、速度来源及近奇异情况。保留本次带符号种子及非幂等样本。不要用本轮 C02 结果改写其他项目级差异。
