#!/usr/bin/env python3
"""Score the estimated-initialization protocol without rewriting references."""
from pathlib import Path
import csv,json,hashlib
import numpy as np
from scipy.spatial.transform import Rotation as R
from evaluate import metrics,real_states
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parent
DEST=ROOT/'results/Cube_aligned'
FIELDS=['wrist_x','wrist_y','wrist_z','wrist_qx','wrist_qy','wrist_qz','wrist_qw',
        'cube_x','cube_y','cube_z','cube_qx','cube_qy','cube_qz','cube_qw']
MODES=['baseline_raw','baseline_common_frame','initial_only','initial_and_onset']
def tracking_frame(state,mount):
    result=state.copy();r=R.from_quat(state[:,3:7])
    result[:,:3]=state[:,:3]+r.apply(mount[:3,3])
    result[:,3:7]=(r*R.from_matrix(mount[:3,:3])).as_quat()
    return result
def load_csv(path):return np.loadtxt(path,delimiter=',',skiprows=1,ndmin=2)
base=load_csv(ROOT/'results/Cube_velocity/trajectory.csv')
archive=np.loadtxt(ROOT/'upstream/Data/Simulation/Experiment3/CubeExp_PyBullet_0.csv')
time=base[:,0];later=time>=3.
records=[];plot_data={k:[] for k in MODES+['real','archived_common_frame']}
with (DEST/'aligned_reference.csv').open('w',newline='') as combined:
    all_writer=csv.writer(combined);header=['real_repeat','time_s']+[f'{p}_{k}' for p in ['native','real'] for k in FIELDS];all_writer.writerow(header)
    for repeat in range(1,21):
        protocol=json.loads((ROOT/f'alignment_protocol/repeat_{repeat:02d}.json').read_text())
        mount=np.array(protocol['com_from_tracker'])
        rt,real=real_states(Path(protocol['source']))
        ids=np.rint(time/.01).astype(int)
        np.testing.assert_allclose(rt[ids],time,atol=1e-9,rtol=0)
        real=real[ids]
        arrays={'baseline_raw':base[:,1:],'baseline_common_frame':tracking_frame(base[:,1:],mount)}
        audits={}
        for tag,folder in [('initial_only','Cube_aligned_initial_only'),('initial_and_onset','Cube_aligned')]:
            directory=ROOT/f'results/{folder}/repeat_{repeat:02d}'
            run=json.loads((directory/'run_config.json').read_text())
            if not run['completed']:raise ValueError(f'incomplete run {directory}')
            data=load_csv(directory/'trajectory.csv');np.testing.assert_allclose(data[:,0],time,atol=1e-12,rtol=0)
            if not np.isfinite(data).all():raise ValueError(f'non-finite simulation {directory}')
            arrays[tag]=data[:,1:]
            # Independently check that the C++ tracking transform is applied to
            # the full moving trajectory, not merely its first output sample.
            com=load_csv(directory/'trajectory_com.csv')[:,1:]
            predicted=tracking_frame(com,mount)
            np.testing.assert_allclose(predicted[:,:3],data[:,1:4],atol=1e-12,rtol=0)
            dots=np.abs(np.sum(predicted[:,3:7]*data[:,4:8],axis=1))
            np.testing.assert_allclose(dots,1,atol=1e-12,rtol=0)
            audit=json.loads((directory/'initialization_audit.json').read_text())
            if not audit['joint_state_readback_pass'] or audit['cube_initial_pose_max_abs_error']>1e-10:raise ValueError('initial-state readback failed')
            events=load_csv(directory/'control_events.csv')
            start=protocol['inferred_motion_onset_s'] if tag=='initial_and_onset' else 0.
            np.testing.assert_allclose(events[:,0],[start,start+8,start+14],atol=1e-12,rtol=0)
            audits[tag]=audit
            with (directory/'aligned_reference.csv').open('w',newline='') as f:
                writer=csv.writer(f);writer.writerow(header)
                for t,n,r in zip(time,data[:,1:],real):writer.writerow([repeat,t,*n,*r])
        archived=tracking_frame(archive,mount)
        record={'repeat':repeat,'protocol':protocol,'initialization':audits,'full_window':{},'prediction_window_t_ge_3s':{}}
        for name,state in arrays.items():
            record['full_window'][name]=metrics(state,real)
            record['prediction_window_t_ge_3s'][name]=metrics(state[later],real[later])
            plot_data[name].append(state)
        record['full_window']['archived_common_frame']=metrics(archived,real)
        record['prediction_window_t_ge_3s']['archived_common_frame']=metrics(archived[later],real[later])
        plot_data['archived_common_frame'].append(archived);plot_data['real'].append(real)
        for t,n,r in zip(time,arrays['initial_and_onset'],real):all_writer.writerow([repeat,t,*n,*r])
        records.append(record)
        (ROOT/f'results/Cube_aligned/repeat_{repeat:02d}/summary.json').write_text(json.dumps(record,indent=2)+'\n')
summary={
 'protocol':'estimated_initialization_v1','real_repeats':20,'frames_per_repeat':400,'physics_steps_per_repeat':2000,
 'strict_physical_alignment_verified':False,
 'warning':'Joints, mounting extrinsics, zero initial velocities and command times are estimated/assumed; encoder and hardware calibration logs are absent. Do not claim exact real initial conditions or solver-only causality.',
 'statistics':'mean of 20 per-trial time-series RMSEs; standard deviation between real trials',
 'calibration':'leave-one-repeat-out initial [0,.25] s windows with nominal zero-joint prior; fixed tracker transform per repeat',
 'prediction_window':'3.00..19.95 s; initial pose/onset estimation uses no later data',
 'initial_wrist_position_error_max_m':max(r['initialization']['initial_and_onset']['wrist_position_error_m'] for r in records),
 'initial_wrist_orientation_error_max_rad':max(r['initialization']['initial_and_onset']['wrist_orientation_residual_rad'] for r in records),
 'initial_cube_max_abs_error':max(r['initialization']['initial_and_onset']['cube_initial_pose_max_abs_error'] for r in records),
 'motion_onset_range_s':[min(r['protocol']['inferred_motion_onset_s'] for r in records),max(r['protocol']['inferred_motion_onset_s'] for r in records)],
 'full_window':{},'prediction_window_t_ge_3s':{},'per_trial':records,
}
for window in ['full_window','prediction_window_t_ge_3s']:
    for mode in MODES+['archived_common_frame']:
        summary[window][mode]={k:{'mean':float(np.mean([r[window][mode][k] for r in records])),
                                    'std_between_trials':float(np.std([r[window][mode][k] for r in records]))}
                                for k in records[0][window][mode]}
(DEST/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
with (DEST/'comparison.csv').open('w',newline='') as f:
    writer=csv.writer(f);writer.writerow(['window','mode','wrist_position_rmse_cm','cube_position_rmse_cm','cube_final_position_error_cm'])
    for window in ['full_window','prediction_window_t_ge_3s']:
        for mode,v in summary[window].items():writer.writerow([window,mode,100*v['wrist_position_rmse_m']['mean'],100*v['cube_position_rmse_m']['mean'],100*v['cube_final_position_error_m']['mean']])

labels={'baseline_raw':'Original COM output','baseline_common_frame':'Original physics, same tracker','initial_only':'New initialization, old start','initial_and_onset':'New initialization + inferred start','real':'Real mean'}
colors={'baseline_common_frame':'#1769aa','initial_only':'#d58a14','initial_and_onset':'#c33145','real':'black'}
fig,axes=plt.subplots(2,3,figsize=(13,7),layout='constrained',sharex=True)
for row,body in enumerate(['Wrist','Cube']):
    for col,axis in enumerate('xyz'):
        ax=axes[row,col];index=(0 if row==0 else 7)+col
        real=np.array(plot_data['real'])[:,:,index];mean=real.mean(axis=0);std=real.std(axis=0)
        ax.fill_between(time,mean-std,mean+std,color='black',alpha=.12)
        for mode in ['real','baseline_common_frame','initial_only','initial_and_onset']:
            values=np.array(plot_data[mode])[:,:,index].mean(axis=0)
            ax.plot(time,values,label=labels[mode],color=colors[mode],linestyle='-' if mode=='real' else '--')
        ax.axvline(3,color='gray',linestyle=':',alpha=.5)
        ax.set_title(f'{body} {axis}');ax.set_ylabel('Position [m]');ax.grid(alpha=.2)
        if row==1:ax.set_xlabel('Recording time [s]')
axes[0,0].legend(fontsize=8)
fig.suptitle('Estimated initialization / onset protocol; hardware calibration NOT verified')
fig.savefig(DEST/'comparison.png',dpi=160);fig.savefig(DEST/'comparison.pdf');plt.close(fig)

report=['# 初态、跟踪帧与控制起点修正后的测试','',
 '**这是有明确假设的估计协议，不是已恢复真实编码器和硬件标定的实验。**',
 '20 次实测各自建立一个世界；仍用现有 bullet_p C++ 原生动力学。每个世界从关节状态初始化、从实测位姿创建方块，随后纯正向积分；不回放腕部/方块真实轨迹，不重新调摩擦。',
 '',
 '## 已实际修改与核验','',
 '- 用固定 `T_COM,tracker` 将模型 COM 换算到同一跟踪点和坐标轴，应用于每一帧；另保留原始 COM 轨迹。动捕数据已有基座坐标标定，公共世界变换为单位阵。',
 '- 跟踪外参利用其他 19 次重复的前 0.25 s 静止片段、名义零关节先验估计；不使用本次试验的后续轨迹标定。不能据此证明恢复了实物安装外参。',
 '- 第一帧腕部位姿通过 URDF 全姿态逆解估计前 5 个关节，近零先验消除部分歧义；第 6 关节不可观测，保留名义零。不是把腕部世界坐标直接赋给机器人。',
 '- C++ 逐关节 reset 后回读角度/角速度，检查限位并通过自身正运动学核验跟踪点残差。',
 '- 方块的位置和完整 xyzw 姿态在创建刚体时设置为对应实测第一帧，再回读核验。初始速度假定零。',
 '- 控制起点由初始最多 3 s 的持续运动检测估计；原目标序列整体延后，阶段间仍为 8 s、6 s。延后前由原生速度电机给零目标速度；不强制刚体位姿。',
 '- “只修正初态”仍在 0 s 启动；“初态+起点”采用估计的起点。两组各 20 次、每次 20 s/2000 步/400 个样本。','',
 f"最大初始腕部位置残差：{summary['initial_wrist_position_error_max_m']*1000:.6f} mm；最大初始腕部姿态残差：{np.degrees(summary['initial_wrist_orientation_error_max_rad']):.4f}°。姿态未完全匹配，残差明确保留。",
 f"方块初态最大分量误差：{summary['initial_cube_max_abs_error']:.3g}；推定的首次运动起点范围：{summary['motion_onset_range_s'][0]:.2f}～{summary['motion_onset_range_s'][1]:.2f} s。这是运动起点估计，不是硬件命令时间戳。",'']
names={'baseline_raw':'旧 C++ 原始 COM 输出（原表口径）','baseline_common_frame':'旧物理初态，统一跟踪点后','initial_only':'修正初态，仍在 0 s 启动','initial_and_onset':'修正初态＋估计控制起点','archived_common_frame':'原存档，统一跟踪点后'}
for window,title in [('full_window','全程 0～19.95 s'),('prediction_window_t_ge_3s','未参与初态/起点估计的后续区间 3～19.95 s')]:
    report+=['## '+title,'','| 配置 | 腕部位置 RMSE | 方块位置 RMSE | 最后方块位置误差 |','|---|---:|---:|---:|']
    for mode,v in summary[window].items():report.append(f"| {names[mode]} | {v['wrist_position_rmse_m']['mean']*100:.4f} cm | {v['cube_position_rmse_m']['mean']*100:.4f} cm | {v['cube_final_position_error_m']['mean']*100:.4f} cm |")
    report+=['']
report+=['## 不能据此宣称的内容','',
 '未获得真实初始关节角/角速度、关节零点偏差、夹爪实测初态、独立安装标定和控制命令日志。固定变换与关节零点存在混淆；link5 对关节6没有观测能力。状态回读通过只证明 Bullet 设置成功，不证明估计值就是实物真值。不能把后续误差全部归因于求解器。',
 '',
 '原存档的初态和控制时序没有修改。其对应的是另一个物理初态协议；只作历史参考，不要求其第一帧与新测试一致。','',
 '检查文件：`repeat_01/initialization_readback.csv`、`initialization_audit.json`、`control_events.csv`；每次估计依据在 `../../alignment_protocol/repeat_01.json`。',
 '新主结果：`repeat_01/trajectory.csv`；原始 COM：`repeat_01/trajectory_com.csv`；本次与实测逐采样对照：`repeat_01/aligned_reference.csv`；全部 20 次合并：本目录 `aligned_reference.csv`。',
 '复现命令：在 6BTest 运行 `./build.sh && ./run_aligned.sh`。原 `run_all.sh` 和 `Cube_velocity` 的定义保留。','']
(DEST/'report.md').write_text('\n'.join(report))
code=['test_kinova.cpp','aligned_initialization.h','prepare_alignment.py','evaluate_alignment.py','run_aligned.sh','build.sh']
(DEST/'provenance.json').write_text(json.dumps({'code_sha256':{p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in code},'settings':json.loads((ROOT/'alignment_protocol/settings.json').read_text()),'reference_trial_sha256':{str(r['repeat']):r['protocol']['source_sha256'] for r in records}},indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k!='per_trial'},indent=2))
