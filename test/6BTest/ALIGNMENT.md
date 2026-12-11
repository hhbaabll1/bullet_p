# Experiment3 初态、跟踪点和控制起点修正

本次实现的是**带明确假设、可复现的初态/测量帧/时序估计协议**。已修改 C++ 并完成两组各 20 次正向动力学测试。仍然没有实物编码器、安装标定和命令时间日志，因此不能称为已严格恢复实物完整条件。

## C++ 的实际变更

`test_kinova.cpp` 新增 `aligned` 与 `aligned_initial_only` 模式，使用同一个现有 bullet_p 引擎、同一 URDF/网格、同一原生速度电机和接触求解。未增加新 Bullet 源码，没有 PyBullet 运行时，也没有启用 TGS。

1. 读取 `alignment_protocol/repeat_XX.txt` 的关节初态、方块初态、固定跟踪帧和推定控制起点。
2. 检查 API 索引 2～7 对应的实际关节名称及 URDF 限位，然后通过 `resetJointState()` 设置六个关节角。不能直接设置腕部世界坐标。当前仓库的该 C++ wrapper 成功时仍返回 false，因此以实际关节状态回读判定是否成功。
3. 回读角度与角速度；再通过 Bullet 自身 FK 获取 COM 位姿，并与跟踪帧变换组合，核验初始腕部残差。这也独立检查了准备程序使用的 URDF FK 与 Bullet 是否一致。
4. 创建方块时直接填入实测第一帧的 xyz 和完整 xyzw 姿态，随后回读核验。没有写入假的 CSV 第一行。方块和机械臂初速度采用零的预运动假设；不是已测得的速度。
5. 每一个样本都按 `T_world,tracker = T_world,COM * T_COM,tracker` 记录。固定变换包括旋转与跟踪点偏移；另外记录未经变换的 `trajectory_com.csv`。机械臂碰撞几何和真实积分状态不会随测量帧变换而改变。
6. 控制更新与输出采样解耦。延后方案在估计起点之前给原生速度电机零目标速度；起点后执行原来的目标序列和 PID。三次目标切换实际时刻写入 `control_events.csv`。它不是把已经运行好的轨迹在时间上平移。

`aligned_initialization.h` 执行初态加载、关节检查、回读和 FK 审计。引擎时间步仍为 0.01 s，控制/输出间隔仍为 0.05 s，电机力矩上限仍为 10 N·m；质量、摩擦、阻尼等没有重新拟合。

## 输入如何估计

`prepare_alignment.py` 只使用 NumPy/SciPy 做数据处理和 URDF 运动学，不运行物理引擎：

- 数据已经以机器人基座标定坐标输出；公共世界坐标变换显式设置为单位阵。没有把腕部和方块分别移动到不同的世界原点。
- 对每次待测重复，利用**其余 19 次**的前 0.25 s 预运动窗口，在“名义零关节”先验下估计一个固定的 `T_COM,tracker`，并保存矩阵和参与标定的试验号。这是估计外参，不是独立实测外参；恒定关节零点偏差与安装变换不能由这些数据分开识别。
- 使用本次第一帧腕部位置和姿态，对物理 link5 的前五个关节做有界全姿态逆解，并加入近零先验。保留位置和姿态残差，不再做强行消除位置误差、却使姿态恶化的投影。
- 原记录点是 API link6，即物理 link5；它不受第六关节影响。因此第六关节保留名义零值，明确标记不可观测。准备文件还记录了六关节到该跟踪位姿的 Jacobian 秩与第六列零响应。
- 控制起点采用当前试验最初至多 3 s：11 样本中值滤波，初始 0.25 s 位置中值为基准，位移超过 8 mm 并持续 10 样本时认定首次运动。不是从整个仿真/实测轨迹寻找最优 RMSE 延迟。
- 检测到的**运动开始**被用作命令起点估计；真实命令可能更早，驱动响应延迟未知。原目标阶段间隔 8 s 和 6 s 不变，没有分别对后两段重新拟合。

## 两组对照及结果

两组各 20 次，分别对每次实测设置自己的方块/机械臂初态。每次完整运行 20 s、2000 个物理步、400 个输出采样。`evaluate_alignment.py` 独立核验了所有运动帧的跟踪变换、初态回读、实际控制切换时刻、采样时刻和有限值。

| 协议 | 全程腕部位置 RMSE | 全程方块位置 RMSE |
|---|---:|---:|
| 原 C++ COM 输出，即之前报告的口径 | 14.3709 cm | 4.1726 cm |
| 原物理初态，只统一跟踪点 | 14.3517 cm | 4.1726 cm |
| 统一跟踪点、估计初态，仍在 0 s 启动 | 14.7987 cm | 4.0417 cm |
| 统一跟踪点、估计初态及控制起点 | **3.8471 cm** | **4.0409 cm** |

这些是 20 次逐试验 RMSE 的均值。腕部改善主要来自时序，不是更换求解器；方块最终位置误差仍约 9.48 cm，接触/推物效果尚未解决。

为避免把用于初态/起点估计的前缀当成独立预测，还报告未参与这些估计的 3～19.95 s 区间：新方案腕部 RMSE **4.1538 cm**、方块 **4.3819 cm**。全部统计和标准差以生成的 `results/Cube_aligned/summary.json` 为准。

初态检查：最大腕部位置残差约 **0.08167 mm**，最大腕部姿态残差约 **4.8925°**；方块初态分量误差仅数值精度级。**腕部完整姿态没有精确匹配**。`strict_physical_alignment_verified` 为 false，不能把关节回读成功解释为已获得实物真实关节状态。

## 运行和查看

```bash
cd /home/ai/wangky/physics/bullet_p/test/6BTest
./build.sh
./run_aligned.sh
```

只重跑第一组实测对应的主测试：

```bash
./test_kinova "$PWD" Cube aligned 1
.venv/bin/python evaluate_alignment.py
```

准备文件保存在 `alignment_protocol/`；以后五组引擎比较必须共用并固定这份协议，不能根据各引擎误差分别改关节、外参、控制延迟或摩擦。

- 新总报告：`results/Cube_aligned/report.md`。
- 新总表：`results/Cube_aligned/comparison.csv`、`summary.json`。
- 第一组 C++ 输出：`results/Cube_aligned/repeat_01/trajectory.csv`。
- 第一组实测对照：`results/Cube_aligned/repeat_01/aligned_reference.csv`；其中 `native_` 和 `real_` 是同一测量定义。姿态残差不被抹掉。
- 全部实测重复合并对照：`results/Cube_aligned/aligned_reference.csv`，先按 `real_repeat` 筛选，再看 `time_s`。
- 初态逐项回读：`results/Cube_aligned/repeat_01/initialization_readback.csv`。
- 初态限制与误差：`results/Cube_aligned/repeat_01/initialization_audit.json`。
- 真实发生的命令切换：`results/Cube_aligned/repeat_01/control_events.csv`。
- 第一组估计参数/依据：`alignment_protocol/repeat_01.json`；其中初始方块最低角点若低于地面也明确记录，没有暗中抬高方块。
- 无起点修正对照：`results/Cube_aligned_initial_only/repeat_01/`。

原始 `upstream`、存档数据和旧 `Cube_velocity` 结果保留。原存档的生成初态与新测试不同，不应修改其第一帧让它假装符合新条件。

要将本协议提升为严格实物复现，还需要原始关节角/角速度与零点定义、夹爪初态、独立测量安装变换和控制命令时间戳。现有腕部/方块轨迹不足以唯一恢复这些量。
