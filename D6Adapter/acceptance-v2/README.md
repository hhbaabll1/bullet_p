# 顺序 19 · 原版数值一致性与完整功能验收

验收工程位于 4090 的 `/home/ai/wangky/physics/D6Adapter/acceptance-v2`。本目录只提供外部验收工具，不改宿主、原仓 D6、SDK 或顺序 1～18 的接口。原始运行数据和交接结论在独立结果目录的 REPORT.md 中。

## 复验

解压 ZIP 后从包含 SHA256SUMS 的根目录开始。先校验数据。后两条命令建议在副本内执行，会重新生成汇总。Python 3.12 标准库即可。

```bash
sha256sum --quiet -c SHA256SUMS
python3 -B acceptance-v2/features/matrix.py "$PWD"
python3 -B acceptance-v2/gate.py "$PWD"
```

gate.py 使用实际断言、XML、测试名、CSV、SDK 构建、路由和证据覆盖状态裁决。缺证或数据不完整会报错。当前数据完整但严格验收未过，返回 3。0 表示脚本登记的门槛均通过，仍应按平台和测试输入限定结论。不要使用 Python -O。step19.csv 是本轮明确登记的子集，完整 540 项见 features/acceptance.csv。矩阵的“部分”包含只验证部分参数、部分反例或只在原仓直跑的情形，不能把这些行全当缺失实现，也不能计作全部通过。

4090 从源码重新运行全部任务使用以下命令。每次重建使用新目录。依赖顺序 1、旧 step13 和顺序 17、18 等冻结工程、原仓、参考 SDK、CMake、C++ 编译器、Python 3.12 及已有归档。复现脚本串行安排各大套件，首轮采集并行运行了相互独立的套件。保留构建时建议预留约 20 GiB。各个子命令的工作目录、原始日志和退出状态保存在当轮结果目录。

```bash
cd /home/ai/wangky/physics/D6Adapter/acceptance-v2
bash reproduce.sh
```

## 代码索引

| 层次 | 位置与职责 |
|---|---|
| 约束构建 | numeric/raw.py 用原始样本比较投影后的几何数据，同时执行 D6XApiV2.prepare 与宿主调用结果比对。tree-v2 工程复测 setter、原始行、输入及非法参数 |
| 后端准备 | tree-v2 复测预处理和准备，sdk/traces.py、fields.cpp.in 与 scan.cpp.in 在构建副本增加原仓诊断。对向约简额外保留 history-v2 的完整／约简空间 |
| 求解 | numeric/live.cpp 真实创建普通 SI、高级 PGS、双阶段 PGS、TGS 世界。numeric/direct.py 仅给原仓驱动副本增加阶段输出。numeric/compare.py 使用原容差，不调整默认 ERP |
| 差异定位 | numeric/sync.py 仅对两个平移场景同步上一帧位置与速度。base/x06.py 对照两路原生导向行和新鲜 SDK 轨迹。profile/ 另以既有 SSE 归档复测原仓和外部历史入口 |
| 原版名册 | base/ 按冻结的 42 个独立原版、各 55 个旧适配器和各 1,996 个宿主命令重跑，另有宿主 33+12 场。sdk/ 以 Release 和 Checked 跑同一名册，checked/build.sh 从固定 Git 树导出源码并与已安装源文件逐一校验 |
| 专项 | sdk/control.py 用相同的 SSE 归档复跑五个重点命令。features/probe.cpp 只在测试对象中设置接近上限的计数器。boundary/ 复用顺序 15 带载程序切换 Bullet 摩擦及陀螺选项 |
| 审查 | features/ 的四份冻结表、分类规则和关联程序生成可追溯的五入口矩阵。gate.py 汇总名称、断言、遗漏、轨迹和阶段误差 |

## 边界

SDK 主套件的 StoredImpulseOracle 和 LatePreparation 需要原仓的 SSE 内核符号，采用冻结的 linux_all 库。34 项同名通用测试也链接此组库。绝大多数 SDK 测试继续沿用顺序 18 的标量归档。两个版本常规 SDK 测试均使用相同源码、预先冻结的命令参数和原阈值。Linux Checked 不能抵扣 Windows Checked。profile 对照使用 SSE 组进行原版与外部对比，避免拿标量结果与 SSE 的阶段次数直接作跨实现裁决。不得利用成功回退的断言将 Newton 记为收敛。

完整功能测试和数值测试独立计数。原始 PGS 和 TGS 跨算法结果仅供观察。同步输入是定位工具，不能代替连续运行。历史 16 个字段取自旧记录的索引，本轮补充程序扩展现有 LatePreparation 审计，记录首个速度超差为止的字段。原先独立的 p154 源码未随原仓保留。原仓连续、近奇异和准备层的失败不会由宿主其他场景通过自动关闭。性能等精度测量与发布另行验收。
