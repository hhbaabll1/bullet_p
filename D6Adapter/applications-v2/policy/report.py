"""Generate the cross-platform replay report without copying model weights."""
import json,io,csv,platform,hashlib,sys,contextlib,subprocess
from pathlib import Path
import numpy as np
import onnxruntime as ort
from policy_probe import HERE,digest,check
from audit_policy import verify_snapshot,replay
robot=Path(sys.argv[1])
evidence=Path(sys.argv[2])
target=Path(sys.argv[3])
original=Path(sys.argv[4])
target.mkdir(exist_ok=False,parents=True)
log=io.StringIO()
cases=[]
with contextlib.redirect_stdout(log):
    verify_snapshot(robot)
    for cpu in ('scalar','simd'):
        dirs=sorted(x.parent for x in (evidence/cpu).glob('*/closed.json'))
        check(len(dirs)==6,'6 cases per CPU profile')
        for d in dirs:
            replay(robot,d)
            row=json.loads(log.getvalue().splitlines()[-1])
            row['profile_build']=cpu
            row['input_sha256']={n:digest(d/n) for n in ['closed.json','closed.npz','commands.csv']}
            cases.append(row)
(target/'replay.log').write_text(log.getvalue(),'utf-8')
with (target/'replay.csv').open('w',newline='',encoding='utf-8') as f:
    writer=csv.writer(f,lineterminator='\n')
    writer.writerow(['profile','scene','control_ticks','substeps','guard','finished','obs_max','action_max','target_max'])
    for c in cases:writer.writerow([c['profile_build'],c['folder'],c['ticks'],c['steps'],int(c['guard']),int(c['complete']),*c['max_abs_obs_action_target']])
summary=dict(offline_replay=True,windows_inference_only=(sys.platform=='win32'),original_final=False,
    platform=platform.platform(),interpreter=sys.version,ort=ort.__version__,numpy=np.__version__,
    model_source='https://github.com/qiaosiyi/microduck_rl_hd1910/tree/hd1910/models/hd1910-walking-iter-2000',
    model_sha256=digest(HERE/'policy.onnx'),source_hashes_sha256=digest(HERE/'source_hashes.json'),
    constants_sha256=digest(HERE/'microduck_constants.py'),mjcf_sha256=digest(robot/'microduck/robot_walk.xml'),
    serializer_sha256=digest(HERE/'policy_probe.py'),audit_sha256=digest(HERE/'audit_policy.py'),
    total_control_ticks=sum(c['ticks'] for c in cases),total_steps=sum(c['steps'] for c in cases),
    max_errors=np.max(np.asarray([c['max_abs_obs_action_target'] for c in cases]),axis=0).tolist(),
    complete=sum(c['complete'] for c in cases),fall_stops=sum(c['guard'] for c in cases),cases=cases)
(target/'summary.json').write_text(json.dumps(summary,indent=2)+'\n','utf-8')
state=subprocess.check_output([sys.executable,'-B',str(HERE/'state_machine.py'),str(original)],text=True)
check(json.loads(state)['result']=='PASS','state unit')
(target/'state_machine.json').write_text(state,'utf-8')
print({k:v for k,v in summary.items() if k in ('total_control_ticks','total_steps','complete','fall_stops','max_errors','platform','ort')})
