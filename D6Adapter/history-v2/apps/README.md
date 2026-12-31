# 应用专项运行说明

在安装包根目录调用 `bin/d6-apps`。它只在单独进程中启动原版单精度程序，不向宿主传递刚体、矩阵或求解器指针。以下命令在 Linux 上使用 Python 3 标准库，生成每个程序的日志、调用参数、程序摘要和输出摘要。输出应使用独立目录。若尚未安装，使用 `python3 -B apps/run.py`，另加 `--workers <build>/apps/workers`。

```bash
R=$(mktemp -d)
for suite in frozen hinge walking requirements; do
    bin/d6-apps "$suite" --output "$R/$suite" || exit 1
done
```

| 套件 | 处理范围 |
|---|---|
| frozen | 直接调用顺序 1 冻结的左髋 Bullet 和迁入 D6 双后端，以及链条、电机、地面电机的双后端无窗口示例。逐项检查 8 个日志的 SHA-256 和实际路线标志。示例使用原来的 1536 步配置。 |
| hinge | 真实 ContactHingeStage。各后端 200 步，检查铰链接触组、相位次数和承载。d6-guard 的间隙和穿透组须同时在进入求解前被拒绝，入口预期返回 3。 |
| walking | 用 15 个刚体和 14 条带舵机行的关节组成最小测试组，按原版 WalkingPhaseSolver 的分组要求，进入实际应用求解器。分别检查无接触 PGS 与块修正、接触 PGS、Bullet MJCF Dantzig、D6 reference 及两类 recovery 材料。另用显式测试参数检查舵机延迟、整组拒绝和重置。几何、惯量、舵机和接触材料为受控测试输入，此项不构成 HD1910 整机或 ONNX 验收。 |
| requirements | 检查六个条件程序均已生成，对两个后端各调用一次缺少模型的入口，验证拒绝行为。 |

## 条件运行

原始程序位于 `libexec/d6-history-apps/`。以下每个命令还需 `--output <独立目录> --backend bullet|d6 --model-dir <含 model.urdf 和 reference.tsv 的导出目录>`。可以通过 `--timeout` 设置单程序超时秒数。

| 入口 | 额外参数 |
|---|---|
| model | 完整模型和参考姿态检查 |
| runtime | 无窗口运行时 |
| bench | `--params 1910_m6.json --oracle-dir DIR --mode passive|replay|servo` |
| full | `--params 1910_m6.json --initial home.csv --targets targets.csv`，使用已捕获的指令 |
| contact | `--stage foot|stand --foot-data DIR --initial home.csv` |
| walk | `--params 1910_m6.json --initial home.csv --armature armature.csv --foot-data DIR --commands commands.csv --profile pgs|reference|mjcf-dantzig|baseline|active|passive` |

`walk` 的非被动模式需要原版 WalkingCandidate.cpp 的标准输入流，包含 target、push、quit 记录。可直接交给原程序，不经过 Python 重采样。reference 对应 d6 的参考接触模型，mjcf-dantzig 对应原生 Bullet 的校准接触。active、baseline、passive 需另传 `--recovery-dir DIR --pose home|prone|supine`。被动恢复只允许俯卧或仰卧，不需 commands，可传 `--steps N`。baseline 执行应用指定的原始 PGS 对照。不要将应用的 reference 或恢复接触算法等同于宿主刚体 TGS 或通用 D6 PGS。

完整的 HD1910 复现实验还需外部模型、原始控制参数、指令或策略、恢复配置和参考数据。使用独立进程启动控制器时可直接调用安装的 MicroDuckWalkingCandidate 和 FullHd1910Runtime。Windows 专属交互窗口、推搡录制、自由交互超时和告警策略不作为 Linux 无窗口验收。程序启动或缺料拒绝均不能代表整机完成行走、恢复或数值通过。
