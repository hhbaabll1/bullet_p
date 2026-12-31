# D6 双精度专项 12 交接

服务器的根目录为 `/home/ai/wangky/physics/D6Adapter`。本轮验证和交付工具在 `performance-precision-v2`，本次记录在 `results/d6-fp64-step12-20261221-01`，构建目录同名，位于 build 下。结果解压后请先看 [报告](REPORT.md)、[交互表](dashboard.html)、[分项验收](gate.json)。沿用顺序 11 复核通过的顺序 10 SDK。生产代码、两原仓源码及原有实验目录不改写，无 Git 提交或推送。

## 接口和测量层

| 文件 | 用途 |
|---|---|
| build12.py | 从 performance-v2 的 cost 和 routes 生成独立客户端，链接 D6B::Host_double。修改内容见 precision-build/bindings.patch |
| measure12.py | 在受载链与四路共享世界上扫描 6 个预算，冻结选择再做独立配对 |
| fixed12.py | 对原仓 96 组等工作量场景复跑 7 个精度策略，保留不合格配置及原始轨迹摘要 |
| confirm12.py | 冻结常规预算，交替执行 ABBA 和 BAAB，分别验证原有保护项、跨精度参照和双精度默认入口 |
| audit.py、offline12.py | 前者来自原 performance-v2/cost，后者从命令原始输出及帧记录独立复核择优、签名和统计 |
| view.html.in、package12.py、replay.sh | 生成可离线筛选的成本表、封装原始数据与清单、编排全程 |

**约束构建**　安装包入口加载外部 D6 构行库。原协议的普通外部 SI 用 D6X，默认高级入口用 D6K。扩展测量通过 D6J.create 显式选择 SOURCE32、MIXED64 或 HOST64。所有主机进程均从自身链接的库取得同一 ABI 的对象表。原协议也保留单精度控制组。

**后端准备**　SOURCE32 使用原版精度行更新，MIXED64 使用原版兼容系数与双精度行，HOST64 使用宿主双精度准备与行更新。热启动采用 D6W.configure，另用 D6C.report 核对方向与资格。共享世界的单阶段入口用 D6X.step，升级后的双阶段用 D6V.step 或 D6Z.step。明确选择 RELATIVE64 时采用相对坐标，GRID32 只测纯外部双阶段 PGS 的兼容写回。没有把 GRID32 用到混合世界。

**求解**　方式一与三 A 的外部行在宿主 PGS 求解，方式二与三 B 进入宿主迁入的 PhysX TGS。Bullet 原生 Point2Point 继续走 SI，迁入 Fixed 继续走 TGS。三 A 与三 B 每轮交错。D6J 的 PGS 行策略在 TGS 路由休眠，TGS 上列出的 profile 表示创建和缓存策略，不能按三种不同 TGS 算法解读。原仓 direct 和独立进程均是 FP32，保留用于跨精度比较。

## 复验

在 4090 上复跑全部协议，需要保留原项目、固定构行和求解库、合并顺序 1、19、20 与双精度顺序 10、11 的依赖及冻结记录。使用 Python 3.12、CMake、GNU C++、Bash、taskset、flock、sha256sum。完整脚本自行创建全新目录，请避免 CPU 2 同时运行其他性能任务。

```bash
cd /home/ai/wangky/physics/D6Adapter
bash performance-precision-v2/replay.sh
```

原协议的 before 指独立集成顺序 20 的安装树，after 指顺序 11 的常规重建安装树。首次执行各阶段按依赖单独调度，两次前置检查和编译可以与其他非计时工作并发，计时均串行。replay.sh 整理了相同任务，做过语法核验，未另行从头重跑整套串行脚本。每个阶段可查同名 rc 和 log。打包成功后，退出 3 表示 96 组仍有原版兼容性未达标配置，退出 4 表示无前述差异但发现耗时排查项。若仍有数值差异且同时有性能排查项，以 gate.json 分列为准。脚本核对冻结结果，重跑数值已经变化的修复版本时应另建参考，不覆盖本轮记录。

仅复跑扩展的 540 点扫描和独立配对时，复用已有编译产物，输出父目录要全新。

```bash
cd /home/ai/wangky/physics/D6Adapter
W="$PWD/build/d6-fp64-step12-20261221-01"
I="$PWD/build/d6-fp64-step11-20261220-01/final/install"
R=$(mktemp -d "$PWD/results/step12-extra-XXXXXXXX")
taskset -c 2 python3 -B performance-precision-v2/measure12.py run "$W" "$R" "$I"
```

解压包后从根目录执行以下命令可离线复核。本地 Python 需 3.11 及以上，不依赖原仓、图形界面或另装第三方模块。结果包保留原始输出、单帧耗时和轨迹摘要，未重打包既有 SDK 或原仓。

```bash
python3 -B performance-precision-v2/offline12.py .
```

## 结果索引

- 原仓两轮在 frozen/run1.csv、run2.csv。常规等精度扫描看 cost/grid.csv、best.csv、validated.csv。混用固定预算看 routes/points.csv、comparisons.csv。
- 扩展扫描看 precision/grid.csv 与 best.csv。独立复测看 precision/validated.csv 与 comparisons.csv。原始命令和逐帧输出在 precision/commands.jsonl。每行 profile 只描述客户端选择。实际生效取决于该行的后端。
- 旧版与新版、原版直跑与普通 SI 的独立对照在 confirmation/summary.csv。此表 ratio 是候选时间除参考时间，低于 1 表示候选成本低。原始 cost/validated.csv 的 paired_speedup 和 routes/comparisons.csv 的 speed_ratio 方向相反。
- 96 组的每帧时间和种子计数看 fixed/frames.csv.gz。第一样本完整轨迹的摘要、误差及资格标记见 fixed/trials.csv，两轮汇总见 fixed/cases.csv。未达标组的比值留空。顺序 11 的大坐标平移、注册顺序和 RHS 问题继续参考 route-validation-v2/HANDOFF.md。
