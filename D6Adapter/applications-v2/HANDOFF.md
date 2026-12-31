# 顺序 20　原版应用专项及跨平台验证交接

**结论为部分完成。** 已恢复完整模型相关的四个入口，补做原版应用、跨构建对照和 Windows 本机可执行的部分。保留 SDK 失败、站立接触超限、长程保护和原始残差异常。缺失的原策略由项目负责人指定为待验。顺序 21 尚未启动。

适配器新增目录为 `/home/ai/wangky/physics/D6Adapter/applications-v2`。正式结果目录为 `D6Adapter/results/d6-applications-step20-20261222-01/accepted`，独立构建目录为 `D6Adapter/build/d6-applications-step20-20261222-01`。两个原始项目均保持原样。本轮没有在 Git 提交或推送。复跑见 [USAGE.md](USAGE.md)。本轮主构建目录约 13 GiB，包含两套 SDK 构建、应用复跑、参考数据、依赖和独立交叉工具。未清理历史构建。

## 先看哪些文件

| 文件 | 含义 |
| --- | --- |
| matrix.csv、summary.json | 专项结论和待验范围。已知失败仍显示 FAIL |
| coverage191.csv | 191 项名称的执行来源。registry191.csv 仅是历史输入，旧状态不作本轮结论 |
| evidence/各构建-final/calls.jsonl | 原程序路径、哈希、命令参数、输入、退出码和日志位置 |
| evidence/各构建-final/compare.tsv、contact-stand.log | 原版数值判定与首个超限步 |
| deltas.csv | 标量、MinGW/Wine 各自相对 Linux SIMD 的同输入最大差值，短程闭环按各自演化的状态比较 |
| duration.csv、long、long-recheck.log | 750 周期请求、收到的状态步、实际写出的步、首个中止原因与复跑 |
| sdk-release、sdk-checked | 原始 XML、标准输出、标准错误和返回码。shared 是同名复测 |
| onnx-win、native-win/evidence | Windows 本机的同输入推理、原生编译证据和系统阻止记录 |
| four、previous.log、before.log、after.log | 宿主四路、顺序 19 和原始依赖检查 |
| Applications20-linux-x86_64.tar.gz、replay.log | 私有 Linux 离线复现包与复跑结果 |

## 约束构建、后端准备和求解分别验证了什么

1. **构建**　原始 MicroDuck 导出器和运行程序使用 15 刚体、14 铰接、38 网格的实模。恢复 URDF 与参考表，验证刚体质量、质心、主惯量、关节轴和标记点，姿态通过 15/15。两种后端按关节名映射目标。固定躯干的运行时复位后对照两次 1000 步，逐关节比较 14014 个样本。
2. **准备**　沿用原版 HD1910 的电机参数、延迟和平滑目标、转子惯量、力矩及摩擦预算。原版准备路径下普通 Bullet 形成 70 行，D6 形成 98 行。测试被动、记录目标回放、伺服、固定躯干 240 步 × 14 关节、接触铰链、脚与站立。零行保护用故意拒绝的请求验证两次 solver_groups=0，预期退出 3。
3. **求解**　应用内 Bullet 基线使用原版项目的 Bullet SI，D6 使用其 TwoPhaseWorld 和 TwoPhasePGS，检查 position、velocity、finalize 和 finish。行走另测 Bullet 的 mjcf-dantzig 与 D6 的 reference 接触修正，以及各自 pgs。短程采用标准输入输出逐周期交互，收到保护标记即停发目标。应用内部的接触修正只在原始应用范围内验证。
4. **宿主边界**　顺序 19 的历史分支复验通过。宿主外接 D6 的方式一、二、三 A、三 B 另跑 917 对与 605 个拒绝用例，frames.csv 与 events.csv 逐字节符合既有基线。此项只证明宿主回归保持。没有把整机控制器迁入 bullet_p，也没有把原版应用的双阶段 PGS 记为宿主 TGS 实验。未引入新的求解器、修改乘子、放宽保护、篡改原始期望或新增自动回退。

## 实际覆盖

- 原始名册 191 个不同名称全部存在 Linux 执行记录。独立入口 46/46，含原有 40、两种后端左髋 2 和整机/运行时 4。SDK Release 为 141/145，Checked 为 142/145，合并去重分别为 187/191 和 188/191。两个配置另有 34/34 同名复测。注册的 46 项里有六个无窗口演示，每个 1536 步。两组 Linux 的通用程序沿用同一旧构建，具备标量和 SIMD 两套应用的项目按对应安装目录运行。
- 两版共同失败为 PhysXPGSImmediateState-trajectory、PhysXPGSVelocityOrigin-trajectory、PhysXDomains-phases。PhysXPGSParameterNormalization 仅 Release 失败。保留原始 SDK 的失败状态与 CTest 返回 8。顺序 19 的子集通过率不能代替本轮完整 SDK 结果。
- Linux 标量、Linux SIMD、MinGW x64/Wine 各执行 81 次，均符合预期的返回码和关键标志。独立复跑三组各 117 份 CSV 与 6 份短程策略数组匹配。另包复现包含 43 个 Linux 程序。程序运行成功和数值判定分开统计。
- 三组均通过被动、回放、伺服、整机驱动、接触铰链和脚接触六项。原版站立比较均未通过。MuJoCo 参考通过，Bullet 在第 49 步约 0.25 秒、D6 在第 19 步约 0.10 秒分别超过 0.15 rad 倾角门槛，两者还有滑移超限，D6 穿透也超限。步号沿用原始日志，从零开始。独立 CPU 参考生成复核了 38 份文件。
- 受控恢复使用单独地面与受控姿态。每组做俯卧、仰卧及两条后端的 4 次被动通路检查，再做基线和主动接口共 12 次脚本回放。每次 40 步，受控指令在第 8 步施扰，倒地起始的用例第 32 步由脚本切回 WALK。触发、残差、超时和继续运行另用原始 C++ 片段及 Python 状态机验证。未据此认定机器人自主起身或恢复稳定。

## 短程和长程不能合并计数

静态 HOME 目标开环的四条行走路线全部触发保护。依次为 Bullet PGS 22 步、Bullet mjcf-dantzig 69 步、D6 PGS 37 步、D6 reference 73 步。公开快照真正闭环时，每组的两个固定躯干场景各完成 120 步，两个带接触修正的路线各完成 200 步。两条 PGS 行走基线分别在 30、46 步触发保护，合计 12/18 达到短测时长。前 50 个行走周期的命令均为站立。

延长后从 HOME 重新开始，按站立、启动、直走、转向、停车提交指令。每个控制周期四个 5 ms 物理步。完整请求为 750 周期、3000 步、15 秒。六项独立复跑结论一致。

| 构建 | Bullet mjcf-dantzig | D6 reference |
| --- | --- | --- |
| Linux 标量 | 转向时第 1717 步触发保护 | 完成 3000 步 |
| Linux SIMD | 停止阶段预接触求解报错 | 完成 3000 步 |
| MinGW x64 在 Wine | 完成 3000 步 | 转向时第 1702 步触发保护 |

Linux SIMD 的 Bullet 命令第 594 次已发出，最后完整状态为第 2372 步，运行时已记录 2375 步。原始 WalkingPrecontactSolver.h 第 282、326 至 327 行限定投影残差为 1e-7 rad/s，实际 2.187325818e-7 rad/s，solver_row 和 owner_row 均为 5。标准错误保存在 long/simd/bullet-mjcf-dantzig/stderr.log。不能从该结果认定宿主 PGS 或外部 D6 内核有缺陷。

Windows 本机 CPU 对 18 份短程轨迹、540 次推理、对应 2148 个物理步重算，观测、动作和目标最大绝对误差均为 0。各自闭环的轨迹已有差异。相对 Linux SIMD，MinGW/Wine 的 D6 reference 在 200 步内最大关节角差为 0.0418209 rad，动作差为 0.149703。固定躯干的 3360 个关节记录中，D6 的最大角度差为 1.87904e-5 rad。相同观测的推理一致性不能推导出求解器轨迹、跨平台长时稳定性或性能等价。

## 仍待验

- Windows 原生使用 Zig/Clang 构建 43 个 PE64 程序，涵盖八个应用、六个图形目标和 46 项注册。系统 Code Integrity 事件 3077 和 WinError 4551 拒绝工具链的未签名冒烟程序。未改策略，原生 C++ 运行、真实交互窗口以及 vc143 Checked SDK 仍待验。Wine 采用独立 MinGW 构建，非上述原生程序。编译期校验对齐为 16 字节。最后一处常量布局修正前后的六组短程轨迹数组一致。
- 原版 open-robotics-main 仍缺 hd1910_velocity_final.onnx、hd1910_standup_best.onnx、hd1910_policies.json、view_walk_recovery.py、microduck_hd1910_recovery_env_cfg.py 及配套配置。按用户要求保留最终策略、真实主动起身、原版带推扰全程、连续恢复及实际按键、画面待验。未伪造策略名称或模型清单。
- H01 与 H04 继续标记部分覆盖。后续复测先核对权重、参数、配置与原始环境版本，在新目录保留各后端的失败轨迹。当前结论不作为修改原项目算法的授权。

## 公开输入

模型取自 [Pollen Robotics 固定版本](https://github.com/pollen-robotics/microduck_rl/blob/8dfc08f33d408e62ca2e9d3ec107d0acbe747a91/src/mjlab_microduck/robot/microduck/robot_walk.xml)，robot_walk.xml 的 SHA-256 为 80fc4424ed71e430ec4919110dfdb5c714dc1c4e1138e1832a16865cf31eb8c8。使用 [HD1910 M6 参数](https://github.com/fanhao375/microduck-replica/blob/master/software/training/src/mjlab_microduck/robot/hd1910/1910_m6.json)，完整校验值见 models.py 和 inputs/provenance.json。

[公开行走快照 iteration 2000](https://github.com/qiaosiyi/microduck_rl_hd1910/tree/hd1910/models/hd1910-walking-iter-2000) 的 ONNX 哈希为 40f7af33cc67218a9b5dc8c8daa4dc0c52260dfcbb76d8a71f66335cd254dec2。61 维观测、14 维动作和 HOME 映射已核对。它的控制参数和训练阶段不能代替原版最终策略。本轮只在独立验证目录使用公开输入。
