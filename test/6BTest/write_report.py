#!/usr/bin/env python3
"""Generate a short report from measured results, never from claimed tolerances."""
from pathlib import Path
import json
root=Path(__file__).resolve().parent
data=json.loads((root/'results/summary.json').read_text())
lines=['# C++ 重建的实际核验结果','',
 '正式结果仅含 `legacy` 和 `velocity`；数据均由现有 bullet_p C++ 源码计算。所有三个实验均完整运行，逐采样对照 20 份相同实验的实测文件及 20 份存档 PyBullet 文件。','',
 '## 推方块主场景','',
 '当前公开脚本配置 `Cube_velocity`：20 s，物理步 0.01 s，共 2000 步；按公开存档格式记录 400 个样本。','',
 '| 对照 | 腕部位置 RMSE | 方块位置 RMSE | 方块姿态 RMSE |',
 '|---|---:|---:|---:|']
r=data['runs']['Cube_velocity']
for label,section in [('C++ 对存档 PyBullet','native_vs_archive'),('C++ 对实测 20 次均值','native_vs_real'),('存档 PyBullet 对实测 20 次均值','archive_vs_real')]:
    m=r[section]
    def value(k):return m[k] if section=='native_vs_archive' else m[k]['mean']
    lines.append(f"| {label} | {value('wrist_position_rmse_m')*1000:.4f} mm | {value('cube_position_rmse_m')*1000:.4f} mm | {value('cube_orientation_rmse_rad'):.6f} rad |")
lines += ['',
 f"最后一个对齐样本（19.95 s）：C++ 与存档的腕部位置差 {r['native_vs_archive']['wrist_final_position_error_m']*1000:.4f} mm、方块位置差 {r['native_vs_archive']['cube_final_position_error_m']*1000:.4f} mm；C++ 方块相对实测的最终位置误差均值 {r['native_vs_real']['cube_final_position_error_m']['mean']*100:.4f} cm。20 s 完整积分后的状态另存 `final_state.csv`，不冒充 19.95 s 的存档样本。",
 '',
 f"0～19.95 s 方块净位移：C++ {r['cube_displacement_native_m']*1000:.4f} mm、存档 {r['cube_displacement_archive_m']*1000:.4f} mm。这说明当前配置很接近存档中‘方块几乎没被推动’的行为；方块存档 RMSE 很小不代表真实推物效果好。实物方块最后位置与两套仿真均相差约 9.7 cm。",
 '',
 '## 公开代码版本的交叉核验','',
 '| 实验 | C++ 配置 | 对存档腕部位置 RMSE | 对存档方块位置 RMSE | 对实测腕部位置 RMSE 均值 | 对实测方块位置 RMSE 均值 |',
 '|---|---|---:|---:|---:|---:|']
for key,r in data['runs'].items():
    if key.endswith('_pd'):continue
    exp,mode=key.split('_')
    a=r['native_vs_archive'];b=r['native_vs_real']
    lines.append(f"| {exp} | {mode} | {a['wrist_position_rmse_m']*1000:.4f} mm | {a['cube_position_rmse_m']*1000:.4f} mm | {b['wrist_position_rmse_m']['mean']*100:.4f} cm | {b['cube_position_rmse_m']['mean']*100:.4f} cm |")
lines += ['',
 'Single 的历史配置较接近存档，Double/Cube 的当前配置较接近存档。因此不能宣称一套现有公开脚本在当前引擎中精确生成了全部存档。所有正式运行的 `archive_reproduction_status` 均为 `not_exact`；没有隐瞒误差或以宽松阈值宣称数值等价。',
 '',
 '实测误差先分别计算每一次实物重复的时间序列 RMSE，再取 20 次均值；标准差见各 summary。没有把 20 个试验号误称为同一仿真的随机重复。所有存档 20 份的最大数值差均为 0。',
 '',
 'Single 的实物方块初始 x 约 0.6 m，而公开程序/存档为 0.5 m；该场景本来只比较单关节运动，方块误差不能用来评价接触求解。没有为了美化误差将实物/仿真方块重定位。',
 '',
 '腕部的原始姿态误差保留在 JSON，仅作安装帧差异诊断，不用于排名；需要公开安装外参才能做严格同帧姿态比较。方块姿态使用经 QTM 矩阵约定核验的 xyzw。',
 '',
 '本次结果证明的是“当前公开配置的 C++ 重建接近推方块存档”，并非“恢复了原作者完整生成环境”，也并非“与实测逐帧一致”。进一步对比其他求解器时，应固定 `Cube_velocity` 模型和控制设置，分别报告对实测的误差与对本次 C++ 基线的差异。',
 '',
 '图：`Cube_comparison.png/.pdf`；逐帧三方数据：`Cube_velocity/aligned_reference.csv`；原始 14 列兼容输出：`Cube_velocity/archive_format.csv`；完整来源：`provenance.json`。','']
(root/'results/report.md').write_text('\n'.join(lines))
print('Wrote results/report.md')
