# 等精度成本复测

在原仓直跑、原版外部进程和前后两版宿主间复用顺序 1 的 8 关节单轴负载。原仓使用冻结的 source_cost.cpp 及其物理初始化和验证器，宿主使用同一份 cost_common.hpp。外部独立进程只依赖 d6x/original.h，按同样参数创建 9 个刚体和 8 个原版 D6。

## 用法

在 4090 的验收工程根目录调用。W 和 R 为新的编译与结果父目录。W/tree 和 BASE_TREE 均须完成构建和安装，BASE_TREE 的同级 original/install 提供原版独立进程。使用 Unix Makefiles 和 Python 3.12，保持 CPU 2 空闲，避免同时计时其他性能任务。每次运行使用新目录。

```bash
bash cost/build.sh "$W/cost" "$W/tree" "$BASE_TREE"
taskset -c 2 python3 -B cost/run.py "$R/cost-smoke" "$W/cost" --smoke
taskset -c 2 python3 -B cost/run.py "$R/cost" "$W/cost"
python3 -B cost/audit.py "$R/cost"
```

冒烟模式仅跑 k=32 和一轮，不能用于速度裁决。audit.py 可对已保存的完整结果做离线核验，不依赖编译目录。汇总或核验返回 3 时应查阅 summary.json 中的 errors，先排查物理结果差异。

## 范围

- source 为原始 TwoPhasePGS 直接执行，ipc 为相同原版的单精度 D6XOriginalV2 进程入口。plain 不注入历史，warm 打开热启动，restart 同时打开热启动和速度重启。
- before 与 after 分别为上轮接口和本轮接口，按 float、double 分开编译。bullet 为 Bullet Generic6DofSpring2，builtin_pgs 和 builtin_tgs 为内置 D6，三者都不创建外部 D6 实例。si 为外部普通 PGS，pgs 和 pgs_warm 为高级 PGS，tgs 和 tgs_warm 为迁入的 TGS，phase、phase_warm 和 phase_restart 为宿主双阶段 PGS。带 warm 的路线打开 D6C 自动缓存和实际注入，phase_restart 还启用速度重启。每次计时完成后检查反馈、行数、后端、阶段或缓存掩码。
- 这里测单一类型链，三方交错和共享受力见单独的路线测试。解析目标是沿 X 静止的理想刚性链。结果只反映本任务的等误差性能，不能替代顺序 19 的 SDK 逐帧、角度、近奇异和 RHS 裁决。

## 采样和判定

1. 固定基座，8 个单位质量动态体，零重力、零初速度、无接触。8 处局部 X 锁定，其他轴自由。步长 1/128 秒，链末端施加 ±16 N，每 8 步反向。包括预热在内，40 步的每一步检查所有动态体的绝对位移、相邻间隙和绝对速度峰值。三者分别不超过 1 mm、1 mm、50 mm/s 为宽松目标，不超过 0.1 mm、0.1 mm、5 mm/s 为严格目标。非有限值、偏离轴线或碰撞均报错。
2. 迭代参数 k 从 4、8、16、32、64、128 中选择。单阶段 PGS 分配 k 轮，TGS 分配 k 位置和 1 速度，双阶段 PGS 为 k 位置和 k 速度。同一 k 不能当成同等工作量。
3. 每个配置每轮独立进程。首个世界记录完整轨迹物理指纹及解析误差。随后 5 个全新世界各预热 8 步，再整体计时 32 步并折算每步耗时。第 7 个世界独立记录 32 个单帧耗时。全部计时世界逐项核对末态。计时含加载外力与推进，ipc 包含 change、step 两次通信，不含启动、状态读取和统计计算。
4. 四轮顺序为 AB、BA、AB、BA。先取每轮 5 个整段测量的中位数，再取四轮中位数。单帧 P95 按最近秩取 128 个单帧样本的第 122 个顺序统计量。peak_kib 取各进程自身 VmHWM 的最大值，另列 ipc 工作进程的最大 ru_maxrss。二者并非同一时刻的合计 RSS。
5. 各目标只在达标且四轮物理指纹稳定的预算中挑选最低成本。冻结 before 和 after 各自的获胜预算，再对两种宿主分别启动 10 组交替配对。若同一路线两档目标选到相同预算，验证时复用该进程结果。验证阶段的 P95 来自 320 个单帧计时。未达标或同预算前后物理结果改变的组不参加配对加速比计算。

## 结果

- commands.jsonl、runs.csv 保留实际命令、退出码、指纹、批量耗时、独立单帧耗时及内存。inputs.sha256 与 bins.sha256 区分原始依赖和运行程序。
- grid.csv 包含 300 个扫描点。fixed.csv 比较相同 k 的物理输出，a_over_b 大于 1 表示后者耗时较低。
- best.csv 给出 100 个路线、精度和目标组合，未达标的保留空值。pairs.csv 和 validated.csv 只比较 before 对 after 的独立验证。paired_speedup 为成对旧耗时除以新耗时的中位数。不同预算反映等误差成本，比较时应同时查看两个 k、P95、内存和配对方向数，不能仅由中位数宣称普遍加速。
