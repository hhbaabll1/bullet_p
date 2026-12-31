# 顺序 20 复核说明

## 数据与环境

在 4090 上使用下列环境变量。服务器中本轮的其他试跑留在同级目录，正式复核只认 accepted 和本目录的清单。

```bash
cd /home/ai/wangky/physics/D6Adapter
export A=$PWD S=$PWD/applications-v2
export W=$A/build/d6-applications-step20-20261222-01
export R=$A/results/d6-applications-step20-20261222-01/accepted
export D="$A/../D6/bullet/PhysX D6"
export PYTHONPATH="$W/py" PYTHONDONTWRITEBYTECODE=1
python3 -B "$S/gate.py" "$R"
```

校验使用 CPython 3.12 和 NumPy 2.3.5。离线核对时，将 S 和 R 指向本地对应目录即可。脚本先核对两份 SHA-256 文件清单，再从逐名 JUnit、调用记录、原版日志、CSV、NPZ 和包内程序复算四份汇总。默认返回 0 表示证据可以复核。加 `--strict` 要求原版全通过，当前结果退出 2。不要使用 Python -O，也不要在封存目录内生成缓存。封存使用的 `--emit` 会写汇总，只用于首次收集。

## 离线复跑 Linux 原版

只需本轮包、兼容的 Linux x86-64 C++ 运行库和 Python 3.10 以上。包内 43 个程序来自本轮实际执行记录中的 Linux 标量应用与共用旧构建。用于本项目内部复现，独立于 SDK、策略权重和 D6Adapter 编译目录。复跑包含 46 个注册入口和 35 次额外调用。固定输入录制在包内。回放会停在真实保护处。

```bash
job=$(mktemp -d)
tar -xzf "$R/Applications20-linux-x86_64.tar.gz" -C "$job"
bash "$job/Applications20/replay.sh" "$job/independent replay"
```

程序先验证包内输入，再检查退出码、专项标志和 117 份 CSV。对阶段记录仅去掉每次运行会变化的 pgs_us、correction_us 两列，其余列按顺序比较。其他文件对照原始字节。该测试保留站立超限，不能据此宣称物理对照全通过。

## 在 4090 复跑两组 Linux 与一组 Wine

```bash
bash "$S/rerun.sh"
# 同时重建两套 SDK 测试并核对名称与结果时使用下列命令
bash "$S/rerun.sh" --sdk
```

每次新建 results/d6-applications-step20-recheck.* 及同名 build 目录。复用顺序 19 的 scalar、simd 应用安装树、顺序 1 的无 SDK 程序、本轮私有 MinGW 工具、Wine 运行库、PE 程序和策略数据。新建独立 WINEPREFIX。请在服务器本地执行，避免需要联网安装组件。SDK 测试复用 acceptance-v2/sdk/run.sh 与顺序 14 的 Checked 输入。可单独运行的原版对照命令如下。

```bash
bash "$R/bench/reproduce/replay.sh" reuse
python3 -B "$S/policy/state_machine.py" "$D/examples/microduck"
job=$(mktemp -d "$W/logic.XXXXXXXX")
python3 -B "$S/test_viewer.py" "$D/examples/microduck" "$job/logic.cpp"
g++ -std=c++17 -O2 -include iomanip "$job/logic.cpp" -o "$job/logic"
"$job/logic"
```

CPU 对照采用原项目参考生成器，预先安装的环境和联网复建办法见 bench/reproduce/README.md。导出输入见 inputs，portable 仅将文本换行统一为 LF 并补入受控命令。某些 Linux C++ 数值解析入口会把 CR 留在末列，因此两份都保留。用于受控恢复的场景另见 bench/recovery-controlled 及 bench/reproduce/controlled.py。

## 复查策略输入和闭环输出

在另一个目录建立公开策略副本。models.py 和 fetch_public.py 仅取公开的模型与配套文件，校验 XML、参数和策略哈希。若源文件发生变更，停止并核对版本。测试采用 CPU onnxruntime 1.24.4、numpy 2.3.5。原版基准另用 MuJoCo 3.10.0。权重无需随报告分发。

```bash
job=$(mktemp -d "$W/inference.XXXXXXXX")
cp -r "$S/policy" "$job/policy"
python3 -B "$job/policy/fetch_public.py"
python3 -B "$S/models.py" "$job/data"
python3 -B "$S/audit_records.py" "$job/policy" "$job/data/robot" "$R"
```

Windows 本机也可在相同目录结构下直接用 Python 执行最后一条命令。重算时读取记录的状态与上次动作，独立比较观测、动作、目标，还核对发给运行时的关节排列。跨平台用相同输入复算，与每个平台从自己的状态继续积分是两种测试。详细数据见 deltas.csv 和 onnx-win。

## Windows 独立验证

- 本机编译的原始证据和复现步骤见 native-win/README.md。Zig 0.13.0 的 Clang GNU 目标使用私有 PhysX 头文件副本。evidence/port.patch 记录改动。允许执行的机器可在独立构建目录使用 `python -B verify.py --run`。原生执行受系统策略阻止时停止，保留事件记录。
- 4090 用 MinGW GCC 交叉构建独立版本。toolchain.py 与 libz.py 从 Ubuntu 包元数据校验并私有解包，win64.sh 使用 win/CMakeLists.txt、compat.py、abi.cpp。windows-compat.patch 记录三处 SIMD 成员读取和布局兼容改动。Wine 9 和 x64 程序在私有前缀运行。Linux 控制器通过标准输入输出驱动 Windows 运行时，未以 Wine 代替原生 Windows CTest。
- 有完整本地 D6、MSVC vc143 和 Checked SDK 的机器用以下命令创建新的验证目录。原版脚本哈希和各组名称都受检查。新模板保留原有 SDK 筛选，增加两项左髋和四项整机。用本地实际路径重新生成模板，避免直接运行结果内记录的服务器绝对路径。

```powershell
python -B "$S/make_checked.py" "$D6" "$R" "$NewJob"
& "$NewJob/Verify-Checked.ps1"
```

这里 D6 指向原始 D6 项目根，R 指向本轮 accepted，NewJob 必须是独立且不存在的目录。脚本模板已做 PowerShell 解析核验，执行仍待具备授权的环境。46、95、5、3 合计 149 个执行槽，其中 34 个重叠，覆盖 115 个名称。该历史筛选与 Linux 的 191 个名称分开统计。

## 长程指令

在 rerun.sh 打印的新目录中，保留对应的 W 和 R。以该次独立复跑的目录名替换下方的占位名称。先前短程运行已生成 Windows 程序启动器。

```bash
export R="$A/results/d6-applications-step20-recheck.XXXXXXXX"
export W="$A/build/$(basename "$R")"
export T19="$A/build/d6-history-step19-20261222-01"
bash "$S/long.sh"
```

long.sh 每组从 HOME 重启一次，提交 750 周期的指令。第 0 至 99 周期站立，第 100 至 149 周期启动，第 150 至 349 周期直走，第 350 至 549 周期转向，其余周期停车。运行器用 0 标记自然完成，用 2 标记保护退出，用 1 标记运行错误。批处理保留全部六组，遇到运行错误最终退出 1。本轮确有一组原版残差异常。不要把退出 1 当成脚本安装失败，也不要调整阈值以改变结论。

首次汇总依次使用 collect.py、duration.py、long_recheck.py 和 seal.sh。前两者收集指定实验，long_recheck.py 将复跑核对日志写到标准输出，需重定向到 accepted/long-recheck.log。seal.sh 仅用于此前未封存的结果。

完整输出保留在服务器 results/d6-applications-step20-20261222-01/duration/long。随附的 long 保存控制状态、目标、命令、步记录、阶段数据和错误日志。逐关节的高频 CSV 在服务器保留，long/raw-sha256.json 提供校验。第二次运行的原始结果在 results/d6-applications-step20-recheck.f64JhssF/long 目录。long-recheck.log 记录完整轨迹复核。
