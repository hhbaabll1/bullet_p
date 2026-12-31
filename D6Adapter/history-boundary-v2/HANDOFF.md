# 顺序 19 接手记录 · 原版历史求解分支及回退

独立工程在 4090 服务器的 `/home/ai/wangky/physics/D6Adapter/history-boundary-v2`。本轮结果在 [d6-history-step19-20261222-01](../results/d6-history-step19-20261222-01/)，构建在同名 build 子目录。新程序与接口见 [使用说明](USAGE.md)，验收见 [矩阵](../results/d6-history-step19-20261222-01/matrix.csv) 和 [摘要](../results/d6-history-step19-20261222-01/summary.json)。

**结论**　外部历史入口和回退专项通过。原版标量测试仍有一项失败，SIMD 原版全过。保留原测试、返回码、误差阈值和原版选择分支的逻辑。不要将两次回退解释成 Newton 收敛。没有修改 D6、bullet_p、原 SDK、前序模块、旧结果和宿主默认选路，未提交或推送。

## 实现与来源

只读输入包括 D6 c5565bd、bullet_p 1840a19、已冻结的 step01 标量 d6 和 SIMD linux_all 两组静态库、旧 history-v2、顺序 18 recovery-boundary-v2 及其前序依赖。原版算法位于 D6/bullet/PhysX D6/btPhysXTwoPhase.h、btPhysXMassSolver.cpp、btPhysXOpposedLimitSolver.cpp 和 D6/bullet/bullet3-master/src/BulletDynamics/MLCPSolvers 下的 btMLCPSolver、btSolveProjectedGaussSeidel、btSemismoothNewtonSolver。原始 20 行对照来自 DomainBridgeTest.cpp。旧工程已有三个独立求解入口和最近阶段的矩阵。此次补足跨子步和求解组的回退记录、实际冲量读回、异常边界与可复现实验。

| 层次 | 文件 | 行为 |
|---|---|---|
| 约束构建 | overlay.py、extra.cmake、build.sh | 在全新私有构建目录复用顺序 18 的工作进程与原版关节、参数和预处理。按编译配置锁定库，保留原版单阶段及双阶段程序。每个配置的 *-adapter.patch、history.patch 随结果保存 |
| 后端准备 | matrix.inc、journal.inc | 在原版装配之后读取完整 A、右端、依赖、边界、初始总冲量。符合证书的对向行继续交原版压缩与展开，同时记录实际送入后端的矩阵。未触发约简、约简后求解失败、候选被拒分开计数 |
| 求解 | backend.inc、matrix.inc | 保留 TwoPhasePGS 和 TwoPhaseMLCP 的原有调用。按实际返回、线性状态、残差、候选检查及 getNumFallbacks 前后变化判断走向。读取普通或缩放 SI 完成后的 m_appliedImpulse，验证速度阶段延续位置阶段冲量。原生组的 split 单独观测。没有第二套候选裁决器 |
| 接口和生命周期 | fallback.h、client.inc、extend.inc、journal.inc | 保留 d6h_query 和 D6H ABI。D6HF_EXT_FALLBACK 提供 outcome、event、row、cell。公开步内按子步、非空求解组、阶段记录，区分预检拒绝、成功零步、已完成的回退、执行中止和过期记录。常规 D6O 行状态仍遵循原有有效位约定 |
| 实验和交付 | check59.cpp、edge59.cpp、fault59.cpp、group59.cpp、native59.cpp、cross.cpp 及同目录脚本 | 仅 fault_engine 编入故障钩子，独立发行包排除故障进程。gate.py 单独核对原断言、真实回退、故障、恢复、四路、重定位和校验值 |

## 20 行硬限位为什么有不同回退次数

不约简时 FAST 和 MULTIPLY 得到相同的分支模式。下表的残差来自原版日志。

| 运行配置 | 位置阶段 | 速度阶段 | 每步回退 |
|---|---|---|---|
| 标量，无约简 | 线性求解失败，残差 0.01667，执行 SI | Newton 两次迭代收敛，残差 8.535e-9，门槛约 1e-6 | 1 |
| SIMD，无约简 | 同样执行 SI | 首次线性求解失败，残差约 1.2，执行 SI | 2 |
| 两者，允许约简 | 20 行压为 17 行，五次迭代收敛，残差 6.985e-8 | 保留 20 行，线性求解失败，执行 SI | 1 |

原版 PhysXDomains-phases 在未约简场景要求每种装配均回退两次。标量版 6,276 条检查中两个断言失败，原 CTest 返回 8。SIMD 同项通过。两版各自与原版直调的 1,600 个矩阵单元、4 条状态、2 条回退数都匹配。见各自 evidence/domain/direct.log、direct.err、external.csv、differences.txt。约简结果在 evidence/domain-reduced.csv。

cross.cpp 将直调输出按可往返的 FP32 读回，固定原版 Newton 设置和 100 次预算，使用该 D6 场景的独立依赖项。对每套内核各做 76 次交叉求解。两份 cross.csv 逐字节一致。分别交换 A、右端和初值时，本例速度阶段的成功与失败随初值改变。位置回退后实际冲量传入下一阶段，单独把标量初值的一行换成 SIMD 对应值即可复现第二次回退。行号按矩阵从 0 开始，适用范围是本次固定用例。

| 行号 | 标量初值 | SIMD 初值 | 单行替换能触发第二次回退的装配 |
|---|---|---|---|
| 14 | 0.749999881 | 0.749999940 | 两种 |
| 16 | 1.49996305 | 1.49996316 | MULTIPLY |
| 18 | 0 | 7.27721158e-7 | 两种 |

这定位到了影响 Newton 分支的直接输入。尚未将早先 SI 舍入差异追到单条机器指令。没有把微小冲量钳成零、伪造回退或切换默认精度。需要满足原版两次回退断言时，可显式使用包内 simd 目录。跨平台和应用层策略留给顺序 20。

## 验收与边界

- 标量原始 CTest 107/108，SIMD 108/108。另有 ASan 和 UBSan 配置 4/4，覆盖本轮新编译代码，冻结的旧静态库仍按原方式链接。两个正式配置的 NewtonBenchmark 分别通过 581 项检查，覆盖 280 个矩阵和 75 个世界样本。没有据此推断混合方式获得加速。
- 三种配置各自执行五组新增专项。check59 记录 8 个配置、112 个阶段。质量倍率 0.5 与主元容差 0.999 用于单独触发真实缩放回退。基础场景保持原容差。第一步对行式 PGS 的位姿和速度最大分量差在标量为 1.47e-7，SIMD 为 3.18e-7。两轮各三子步与逐次调用对照，受测位姿和速度最大差均为 0。
- fault59 每版有 96 个两步场景，普通和缩放 SI 各 32 次，含 32 次非法约简候选拒绝。另有 32 个后端异常中止。未把中止计作回退。原生 P2P 另有 8 个场景、12 次调用，验证可选分离矩阵的 36 个单元。故障试验不代表原版会主动校验所有未约简候选。
- edge59 检查 15 个世界。520 阶段保留 512 个事件，8 个标明丢弃。group59 在 133 个独立关节、40 子步上每步分为 129 和 4 行两组，每次运行 160 条阶段记录。记录开启时有 35 张矩阵因预算缺失，记录开关两次运行末端受测刚体 x 速度相等。内存耗尽、进程故障和任意规模不在此结论内。
- 两套正式库各对照顺序 18 的 218 条生命周期记录，逐字节一致。宿主四种组合使用顺序 18 安装物回归，917 组、605 个反例、11,184 帧与 215,712 条事件，帧和事件文件与顺序 13 基线逐字节一致。自定义历史 MLCP 世界保持独立，不共享 bullet_p 的求解岛。应用层控制器与跨平台专项未在本轮扩展。
- 独立包仅包含两套生产库、配套 worker 和 provider、头文件、示例、7 个独立原版程序和复验数据。解压后在含空格的新路径编译 C11 头和 C++ 示例、运行 CMake 消费端和四组可公开复验的专项，并对比 CSV。详见 replay.log。

## 复验

在 4090 上执行以下命令。第一组只核验已封存文件。Windows 本地副本也可以用 Python 3.10 及以上运行 gate.py。第二组需要服务器固定依赖，每次会创建新目录。

```bash
cd /home/ai/wangky/physics/D6Adapter
python3 -B history-boundary-v2/gate.py results/d6-history-step19-20261222-01
bash history-boundary-v2/run.sh
```

完整运行依次核对原仓和上轮结果，执行 build.sh、tests.sh、previous.sh、original.sh、cross.sh、宿主 four.sh、package.sh、seal.sh。CTest 原始返回码写入每个配置的 ctest.exit。gate.py 只接受此固定版本已复现的唯一断言差异，并同时要求精确的失败名称、次数、回退轨迹和直调对照。任何其他变化均需重新评估。
