# 6BTest：Kinova Mico2 场景的 C++ Bullet 重建与双参考核验

项目接手入口：[Bullet / PhysX 统一接手文档](/home/ai/wangky/physics/bullet_p/docs/physx-integration/HANDOFF.md)。接手五组实验前，先看其中的实际迁移边界和第10～11节；本目录目前的正式结果全部是原生 Bullet，没有迁移 TGS 或混合组结果。

新增：**初态、跟踪点和控制起点估计修正**见 `ALIGNMENT.md`；运行 `./run_aligned.sh`，新结果在 `results/Cube_aligned/`。旧 `Cube_velocity` 继续表示公开原配置，未被新条件替换。新方案的真实关节/标定/命令时刻尚未被独立验证，不能称为严格实物条件已全部恢复。

本目录位于 `/home/ai/wangky/physics/bullet_p/test/6BTest`。主场景是论文 **Quantifying the Reality Gap in Robotic Manipulation Tasks** 的 Experiment3：机械臂分三个阶段运动并尝试推方块。另运行 Experiment1 / Experiment2，专门检查公开代码和历史存档是否对应。

仿真完全由 C++ 执行，链接现有 `/home/ai/wangky/physics/bullet_p` 编译的 BulletRobotics。使用该源码已有的 C++ URDF/Direct 接口，没有调用 Python PyBullet，没有启用迁移后的 PhysX/TGS，没有另下载 Bullet 引擎源码。`upstream` 只提供原始模型、脚本、数据和许可证；Python 仅负责数据读取、核验和画图。

先读 [源码与存档对应审计](correspondence.md)，再读 [实际核验结果](results/report.md)。**已完成 C++ 重建和逐采样核验，但尚未精确复现全部存档，也未证明存档和某一公开脚本版本一一对应。** 推方块主场景的当前公开脚本配置最接近存档；真实实验与原存档本身就有差距。

## 文件

| 文件/目录 | 用途 |
|---|---|
| `test_kinova.cpp` | C++ 建世界、载入完整机械臂/夹爪模型、创建方块/地面、控制关节、执行正向动力学、记录状态 |
| `build.sh` | 仅从当前 bullet_p 源码编译双精度 BulletRobotics 和测试可执行文件 |
| `run_all.sh` | 运行三个实验的历史配置与当前配置，然后核验、画图、记录来源 |
| `evaluate.py` | 与 20 份实测轨迹和 20 份存档 PyBullet 轨迹核验；输出逐帧对齐与误差 |
| `plot_results.py` | 三个实验的位置曲线，实测均值/标准差、存档、两种 C++ 重建 |
| `provenance.py` | 记录数据/代码/引擎关键文件 SHA256，检查旋转矩阵约定 |
| `upstream/` | 原仓库固定版本，未修改其文件 |
| `historical/` | 从上游历史提交导出的模型/控制脚本，仅作对应关系核验 |
| `results/Cube_velocity/` | **推方块主场景，当前公开脚本配置的 C++ 结果** |
| `results/Cube_legacy/` | 历史公开脚本配置的 C++ 对照结果 |
| `results/Single_*`, `results/Double_*` | 判断控制程序版本对应性的辅助实验 |
| `diagnostics/preliminary_pd/` | 前期实验性 PD 调试产物，包含中止运行，**不属于正式结果，不用于比较** |

## 运行

服务器已经编译并完成正式测试。重新执行：

```bash
cd /home/ai/wangky/physics/bullet_p/test/6BTest
./build.sh
./run_all.sh
```

只运行推方块主场景，然后更新核验与图：

```bash
./test_kinova "$PWD" Cube velocity
.venv/bin/python evaluate.py
.venv/bin/python plot_results.py
.venv/bin/python provenance.py
```

构建脚本默认使用服务器已有 CMake；可用 `CMAKE_EXECUTABLE=/path/to/cmake ./build.sh` 指定。若需要重建本目录的数据分析环境：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-analysis.txt
```

`pd` 是上游最后一个提交新增的实验性控制程序，默认不运行，不作为存档生成程序。可执行 `./run_all.sh --include-pd` 额外运行；其 0.0001 s 时间步意味着更多计算。

## 正式输出

每个 `results/<实验>_<配置>/` 包含：

- `trajectory.csv`：时间 + 腕部位置/四元数 + 方块位置/四元数。单位 m、s，四元数 **x,y,z,w**。保持原存档 14 个状态字段的顺序。
- `archive_format.csv`：与原存档相同的 14 列、空格分隔、无表头；用于直接逐列核验。
- `final_state.csv`：积分完整 6 s 或 20 s 后的最终状态。常规采样文件最后一个样本为 5.95 s 或 19.95 s；这两个时刻不能混为最终积分时刻。
- `joints.csv`：按实际 API 关节索引记录角度 rad、角速度 rad/s、目标角度 deg、目标角速度 rad/s。
- `topology.txt`：实际加载的 joint/link 名称、索引和类型。
- `dynamics.csv`：实际质量、碰撞几何产生的惯量、摩擦、回弹、阻尼、碰撞 margin。
- `engine_parameters.json`：实际时间步、求解迭代数、ERP/CFM、摩擦等引擎设置。
- `run_config.json`：成功运行标记与场景/采样配置。
- `aligned_reference.csv`：20 个实测重复分别与 C++、存档对齐，每行保留三套状态。
- `trial_metrics.csv`、`summary.json`：逐实测重复和汇总误差。

总表为 `results/comparison.csv`、`results/summary.json`；图为 `results/Cube_comparison.png/.pdf` 等；来源与旋转约定检查为 `results/provenance.json`。

旧 `Cube_velocity`/`Cube_legacy` 使用公开代码的初态和时序，没有通过调摩擦、改目标轨迹、拟合时间偏移或回放实测位姿来降低误差。新增的 `Cube_aligned*` 使用实测初段估计初态、跟踪帧与运动起点，具体假设和限制见 `ALIGNMENT.md`；随后执行 C++ 闭环正向动力学，不逐帧强制实测位姿。后续后端比较须冻结同一协议，并保留旧结果。
