#!/usr/bin/env python3
"""Read reference data and C++ outputs; no physics engine is imported."""
from pathlib import Path
import json, csv, sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent
def angular(q,r):
    q=q/np.linalg.norm(q,axis=1)[:,None];r=r/np.linalg.norm(r,axis=1)[:,None]
    return 2*np.arccos(np.clip(np.abs(np.sum(q*r,axis=1)),0,1))
def metrics(a,b):
    d={}
    for name,p,q in [('wrist',0,3),('cube',7,10)]:
        e=np.linalg.norm(a[:,p:p+3]-b[:,p:p+3],axis=1)
        angle=angular(a[:,q:q+4],b[:,q:q+4])
        d[name+'_position_rmse_m']=float(np.sqrt(np.mean(e**2)))
        d[name+'_orientation_rmse_rad']=float(np.sqrt(np.mean(angle**2)))
        d[name+'_final_position_error_m']=float(e[-1])
    return d
def real_states(f):
    a=np.genfromtxt(f,delimiter='\t');out=np.empty((len(a),14))
    for dst,src in [(0,19),(7,36)]:
        out[:,dst:dst+3]=a[:,src:src+3]/1000
        # QTM lists a row-vector/passive matrix. Transpose to Bullet's active
        # column-vector convention; checked against accompanying intrinsic XYZ Euler.
        mat=a[:,src+7:src+16].reshape(-1,3,3).transpose(0,2,1)
        out[:,dst+3:dst+7]=Rotation.from_matrix(mat).as_quat()
    if not np.isfinite(out).all():raise ValueError(f'non-finite real data: {f}')
    return a[:,1],out
def main():
    report={'reference_commit':'2b21d34a506199eefb72c640ff1571dbb433ffea',
      'engine':'existing bullet_p C++ BulletRobotics, no PyBullet runtime',
      'sampling':'archive has no timestamp: k*0.05 s inferred from 20 Hz recording code and duration/row counts; pre-step state',
      'real_units':'positions mm converted to m; QTM stored 3x3 matrix transposed to active column-vector convention, quaternion xyzw',
      'real_statistics':'mean of 20 per-trial RMSEs; standard deviation is between real trials, not repeat C++ runs; no fitted temporal/spatial alignment',
      'wrist_orientation_caveat':'raw marker-frame versus URDF COM-frame orientation; not assumed to share mounting axes; do not rank engines by unaligned wrist angle',
      'runs':{}}
    aggregate=[]
    for exp,pre,rpre in [('Single','Single','Single'),('Double','Double','Double'),('Cube','CubeExp','CubeExp')]:
      adir=ROOT/'upstream/Data/Simulation'/('Experiment'+str(['Single','Double','Cube'].index(exp)+1))
      rdir=ROOT/'upstream/Data/MotionCapture'/adir.name
      archive_files=sorted(adir.glob(pre+'_PyBullet_*.csv'))
      archive=np.loadtxt(adir/(pre+'_PyBullet_0.csv'))
      real_files=[rdir/(rpre+f'{i:04d}_6D.tsv') for i in range(1,21)]
      for mode in ['legacy','velocity']+(['pd'] if '--include-pd' in sys.argv else []):
        out=ROOT/'results'/(exp+'_'+mode);file=out/'trajectory.csv'
        if not file.exists():continue
        native=np.loadtxt(file,delimiter=',',skiprows=1,ndmin=2);t=native[:,0];state=native[:,1:]
        if len(state)!=len(archive):
          if mode=='pd':continue # optional diagnostic may not have been run
          raise ValueError((exp,mode,len(state),len(archive)))
        if not np.isfinite(state).all() or not np.isfinite(archive).all():raise ValueError('non-finite trajectory')
        if not (out/'run_config.json').exists():raise ValueError(f'missing completion metadata: {out}')
        result={'frames':len(state),'native_vs_archive':metrics(state,archive),'archive_repeats':len(archive_files),
                'max_abs_state_difference_from_archive':float(np.max(np.abs(state-archive))),
                'archive_reproduction_status':'exact' if np.array_equal(state,archive) else 'not_exact',
                'archive_repeat_max_abs_difference':float(max(np.max(np.abs(np.loadtxt(f)-archive)) for f in archive_files))}
        measures=[];archive_real=[]
        with (out/'aligned_reference.csv').open('w',newline='') as handle:
          writer=csv.writer(handle);writer.writerow(['real_repeat','time_s']+[f'{prefix}_{k}' for prefix in ['native','archived','real'] for k in ['wrist_x','wrist_y','wrist_z','wrist_qx','wrist_qy','wrist_qz','wrist_qw','cube_x','cube_y','cube_z','cube_qx','cube_qy','cube_qz','cube_qw']])
          for index,f in enumerate(real_files,1):
            rt,rv=real_states(f)
            ids=np.clip(np.searchsorted(rt,t),0,len(rt)-1)
            prev=np.maximum(ids-1,0);ids=np.where(abs(rt[prev]-t)<abs(rt[ids]-t),prev,ids)
            if np.max(abs(rt[ids]-t))>1e-6:raise ValueError('sample timestamps do not align')
            measured=rv[ids];measures.append(metrics(state,measured));archive_real.append(metrics(archive,measured))
            for row in range(len(t)):writer.writerow([index,t[row],*state[row],*archive[row],*measured[row]])
        for key,values in [('native_vs_real',measures),('archive_vs_real',archive_real)]:
          result[key]={k:{'mean':float(np.mean([x[k] for x in values])),'std_between_trials':float(np.std([x[k] for x in values]))} for k in values[0]}
        result['real_repeats_used']=[f.name for f in real_files]
        result['cube_displacement_native_m']=float(np.linalg.norm(state[-1,7:10]-state[0,7:10]))
        result['cube_displacement_archive_m']=float(np.linalg.norm(archive[-1,7:10]-archive[0,7:10]))
        with (out/'trial_metrics.csv').open('w',newline='') as f:
          w=csv.writer(f);w.writerow(['repeat','comparison']+list(measures[0]))
          for i,(n,a) in enumerate(zip(measures,archive_real),1):
            w.writerow([i,'native_vs_real',*n.values()]);w.writerow([i,'archive_vs_real',*a.values()])
        result['extra_real_files_not_in_20_repeat_protocol']=[f.name for f in sorted(rdir.glob('*.tsv')) if f not in real_files]
        (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        report['runs'][exp+'_'+mode]=result
        aggregate.append([exp,mode,result['native_vs_archive']['wrist_position_rmse_m'],result['native_vs_archive']['cube_position_rmse_m'],result['native_vs_real']['wrist_position_rmse_m']['mean'],result['native_vs_real']['cube_position_rmse_m']['mean']])
    (ROOT/'results/summary.json').write_text(json.dumps(report,indent=2)+'\n')
    with (ROOT/'results/comparison.csv').open('w',newline='') as f:
      writer=csv.writer(f);writer.writerow(['experiment','mode','archive_wrist_rmse_m','archive_cube_rmse_m','real_wrist_mean_rmse_m','real_cube_mean_rmse_m']);writer.writerows(aggregate)
    print(json.dumps(aggregate,indent=2))
if __name__=='__main__':main()
