"""Independent step-20 evidence checker. Does not treat upstream xfail as green."""
import csv, hashlib, io, json, sys, tarfile
import xml.etree.ElementTree as ET
from pathlib import Path
if not __debug__:raise RuntimeError('Assertions required')
S=Path(__file__).resolve().parent
R=Path(sys.argv[1]).resolve()
emit=sys.argv[2:]==['--emit']
assert emit or sys.argv[2:] in ([],['--strict'])
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return p.read_text(encoding='utf-8')
def verify(base,manifest):
    keep=set()
    for line in read(base/manifest).splitlines():
        sub=line[68:]
        assert line[64:68]=='  ./' and sub not in keep and (base/sub).resolve().is_relative_to(base)
        assert digest(base/sub)==line[:64],sub
        keep.add(sub)
    assert keep and keep=={v.relative_to(base).as_posix() for v in base.rglob('*') if v.is_file() and v!=base/manifest}
def save(name,s):
    if emit:(R/name).write_bytes(s.encode('utf-8'))
    else:assert (R/name).read_bytes()==s.encode('utf-8'),name
def rows(p):return list(csv.DictReader(io.StringIO(read(p))))

import numpy as np,collections,math
if emit and (R/'SHA256SUMS').exists():raise SystemExit('sealed result, refuse to update')
if not emit:
    verify(S,'SOURCE.sha256')
    verify(R,'SHA256SUMS')
def table(name,header,body):
    s=io.StringIO()
    w=csv.writer(s,lineterminator='\n')
    w.writerow(header.split())
    w.writerows(body)
    save(name,s.getvalue())
def parse(p):return json.loads(read(p))
def sdk(name,xml):
    sub=R/('sdk-'+name)
    expected=145 if xml=='results' else 34
    tree=ET.parse(sub/(xml+'.xml')).findall('testcase')
    assert len(tree)==expected and all(t.get('status') in ('run','fail') and t.find('skipped') is None for t in tree)
    d={t.get('name'):('FAIL' if t.find('failure') is not None or t.find('error') is not None else 'PASS') for t in tree}
    assert len(d)==expected
    return d
def failures(d):return sorted(k for k,v in d.items() if v=='FAIL')
def records(p):return [json.loads(s) for s in read(p).splitlines() if s.startswith('{')]
registry={d['name']:d for d in csv.DictReader((R/'registry191.csv').open(encoding='utf-8-sig',newline=''))}
assert len(registry)==191
tpl=parse(R/'template/names.json')
assert {k:len(v) for k,v in tpl.items()}=={'standalone-ctest':46,'sdk-pgs-ctest':95,'shader-ctest':5,'response-ctest':3}
stand=set(tpl['standalone-ctest'])
assert stand=={k for k,v in registry.items() if v['group']=='stage2' or 'standalone' in v['selection']}
for name in ('sdk-pgs','shader','response'):
    assert set(tpl[name+'-ctest'])=={k for k,v in registry.items() if name in v['selection'].split(',')}
sdksets={};shared={}
for cfg in ('release','checked'):
    x=sdksets[cfg]=sdk(cfg,'results')
    y=shared[cfg]=sdk(cfg,'shared')
    assert set(x)==set(registry)-stand and set(y)==stand&set(tpl['sdk-pgs-ctest'])
    assert not failures(y)
    assert set(failures(x))=={'PhysXPGSImmediateState-trajectory','PhysXPGSVelocityOrigin-trajectory','PhysXDomains-phases'}|({'PhysXPGSParameterNormalization'} if cfg=='release' else set())
    assert int(read(R/('sdk-'+cfg)/'ctest.exit'))==8 and int(read(R/('sdk-'+cfg)/'shared.exit'))==0
profiles=['scalar','simd','win64']
calls={};observed={};deltas=[];full={};closes={}
def delta(p,test,k,a,b):
    if a.dtype.kind in ('S','U'):
        assert np.array_equal(a,b)
        return
    assert a.shape==b.shape and a.size and np.all(np.isfinite(a)) and np.all(np.isfinite(b))
    v=np.abs(a.astype('float64')-b.astype('float64'))
    deltas.append([p,'simd',test,k,v.size,format(float(v.max()),'.12g')])
clock={'bullet-fixed':120,'d6-fixed':120,'bullet-mjcf-dantzig':200,'d6-reference':200,'bullet-pgs':30,'d6-pgs':46}
openstop={'bullet-mjcf-dantzig':69,'d6-reference':73,'bullet-pgs':22,'d6-pgs':37}
weight='40f7af33cc67218a9b5dc8c8daa4dc0c52260dfcbb76d8a71f66335cd254dec2'
for p in profiles:
    d=R/'evidence'/(p+'-final')
    data=calls[p]=records(d/'calls.jsonl')
    assert len(data)==81 and all(t['ok'] and t['rc']==t['expected'] and len(t['exe_sha256'])==64 for t in data)
    assert len({(t['group'],t['name']) for t in data})==81
    assert collections.Counter(t['group'] for t in data)==dict(registered=46,bench=6,full=2,contact=6,recovery=16,walk=4,guard=1)
    assert {t['name'] for t in data if t['group']=='registered'}==stand
    for t in data:
        k=t['name'];msg=read(d/t['folder']/(k+'.log'))
        if k.startswith('MicroDuckFullModel-'):
            assert 'pose_cases=15/15' in msg
            assert ('hinges=14 rows=70' if k.endswith('-bullet') else 'hinges=14 finalized_rows=98 finished_rows=98 fallback=0') in msg
        if k.startswith('MicroDuckRuntime-'):assert 'compared_named_joint_samples=14014' in msg
        if 'Demo-headless' in k:assert 'steps=1536' in msg and 'renderer=headless' in msg
        if t['group']=='guard':assert t['rc']==3 and msg.count('solver_groups=0')==2
        if t['group']=='recovery' and '-passive-' not in k:
            r=rows(d/t['folder']/(k.split('-')[0]+'-walking.csv'))
            assert len(r)==40 and r[-1]['phase']=='WALK'
            if not k.endswith('-home'):assert r[0]['phase']=='RECOVERY' and r[32]['phase']=='WALK'
    expected={k:'0' for k in ('bench-passive','bench-replay','bench-servo','full-compare','contact-hinge','contact-foot')}
    expected['contact-stand']='1'
    assert dict(csv.reader(io.StringIO(read(d/'compare.tsv')),delimiter='\t'))==expected
    standlog=read(d/'contact-stand.log')
    for b,step in [('bullet',49),('d6',19)]:
        assert f'backend={b} first_violation=root_tilt_rad step={step} ' in standlog
        assert any('backend='+b+' ' in s and 'result=FAIL' in s for s in standlog.splitlines())
        tab=rows(d/'full'/(b+'-replay.csv'))
        assert len(tab)==3360 and len({(t['step'],t['joint']) for t in tab})==3360
        full[p,b]=tab
    assert any('backend=mujoco ' in s and 'result=PASS' in s for s in standlog.splitlines())
    rec=parse(d/'recovery-compare.json')
    assert len(rec)==4 and all(r['plumbing_pass'] and r['measured_substeps']==40 for r in rec.values())
    for k,n in openstop.items():
        val=parse(d/'walk'/k/'progress.json')
        assert val['last_step']==n and val['guard']
    logs=R/'win-rollout' if p=='win64' else R/'closed20'/p
    info=observed[p]={}
    for k,n in clock.items():
        j=parse(logs/k/'closed.json')
        assert j['exit_code']==0 and j['actual_steps']==n and j['route_verified'] and not j['original_final'] and j['onnx_sha256']==weight
        assert j['completed']==(n>=120) and j['guard']==(n<120)
        info[k]={i:j[i] for i in ('actual_steps','completed','guard','submitted')}
        with np.load(logs/k/'closed.npz',allow_pickle=False) as f:
            closes[p,k]={a:f[a] for a in ('states','obs','action','target','command','phase')}
        assert closes[p,k]['obs'].shape==(j['submitted'],61) and closes[p,k]['action'].shape==(j['submitted'],14)
for p in ('scalar','win64'):
    for b in ('bullet','d6'):
        a,z=full[p,b],full['simd',b]
        assert all((x['step'],x['joint'])==(y['step'],y['joint']) for x,y in zip(a,z))
        for key in ('target_rad','angle_rad','velocity_rad_s','motor_nm'):
            def vector(v):return np.array([float(t[key]) for t in v])
            delta(p,'full-'+b,key,vector(a),vector(z))
    for k in clock:
        for key,t in closes[p,k].items():
            ref=closes['simd',k][key]
            if key!='states':
                delta(p,k,key,t,ref)
                continue
            assert t.shape[1]==37 and np.array_equal(t[:,[0,36]],ref[:,[0,36]])
            for field,i,j in [('position_rad',1,15),('velocity_rad_s',15,29),('quat_component',29,33),('omega_rad_s',33,36)]:
                delta(p,k,field,t[:,i:j],ref[:,i:j])
table('deltas.csv','profile reference case field entries max_abs',deltas)

comparison=parse(R/'alignment-comparison.json')
assert set(comparison)==set(clock) and all(all(d.values()) and len(d)==7 for d in comparison.values())
assert 'PASS x64' in read(R/'abi.log')
native=parse(R/'native-win/evidence/preflight.json')
assert native['pe64']==43 and native['registered']==46 and not native['missing_registered'] and not native['missing_apps'] and not native['ctest_executed']
assert any(t['code']==3077 and t['winerror']==4551 for t in parse(R/'native-win/evidence/policy.json'))
assert 'parse OK' in read(R/'onnx-win/checked-template-parse.log')
assert 'PASS controlled' in read(R/'viewer.log') and 'actual_windows=0' in read(R/'viewer.log')
assert parse(R/'onnx-win/state_machine.json')['result']=='PASS'
win=parse(R/'onnx-win/summary.json')
assert win['windows_inference_only'] and win['model_sha256']==weight and win['max_errors']==[0,0,0]
traces=win['cases']+[{**r,'profile_build':'win64'} for r in records(R/'onnx-win/replay-win64.log') if 'folder' in r]
assert len(traces)==18 and {(t['profile_build'],t['folder']) for t in traces}=={(p,k) for p in profiles for k in clock}
for t in traces:
    j=observed[t['profile_build']][t['folder']]
    assert t['max_abs_obs_action_target']==[0,0,0] and t['offline_replay']
    assert (t['ticks'],t['steps'],t['complete'],t['guard'])==(j['submitted'],j['actual_steps'],j['completed'],j['guard'])
assert sum(t['steps'] for t in traces)==2148 and sum(t['ticks'] for t in traces)==540
assert 'FOUR PASS pairs=917 negatives=605' in read(R/'four.log')
for file,h in [('frames','77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),('events','d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    assert digest(R/'four'/(file+'.csv'))==h
assert 'D6HF PASS' in read(R/'previous.log')
for phase in ('before','after'):
    log=read(R/(phase+'.log'))
    assert all(v in log for v in ['D6 MATCH metadata','bullet_p MATCH metadata','ADAPTER RETAINED PASS --quick'])
assert digest(R/'portable/1910_m6.json')=='ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb'
assert 'BENCH REPLAY PASS files=38' in read(R/'bench-recheck.log')
assert read(R/'rerun.log').count('MATCH 81 invocations, 117 CSV, six policy records')==3
assert 'MATCH 117 CSV' in read(R/'replay.log') and '81 / 81' in read(R/'replay.log')
archive=R/'Applications20-linux-x86_64.tar.gz'
with tarfile.open(archive,mode='r|gz') as tf:
    files={t.name:hashlib.sha256(tf.extractfile(t).read()).hexdigest() for t in tf if t.isfile()}
    assert len([k for k in files if k.startswith('Applications20/bin/')])==43
    for t in calls['scalar']:
        key='Applications20/bin/'+Path(t['command'][0]).name
        assert files[key]==t['exe_sha256']
    for n in ('trajectory.py','run_apps.py'):
        assert files['Applications20/'+n]==digest(S/n)
coverage=[]
for name,row in sorted(registry.items()):
    ran='PASS' if name in stand else '-'
    planned=','.join(label for label,v in tpl.items() if name in v)
    coverage.append([name,row['group'],ran,ran,sdksets['release'].get(name,'-'),sdksets['checked'].get(name,'-'),shared['release'].get(name,'-'),shared['checked'].get(name,'-'),ran,planned or '-',('BLOCKED' if name in stand else 'PENDING_SDK') if planned else 'NOT_SELECTED'])
table('coverage191.csv','name group linux_scalar_apps linux_simd_apps linux_sdk_release linux_sdk_checked linux_shared_release linux_shared_checked mingw_wine windows_planned_groups windows_native_execution',coverage)
import duration
long=duration.summary(R/'long')
assert [r[2] for r in long]==['GUARD','COMPLETED','ERROR','COMPLETED','COMPLETED','GUARD']
assert [r[4] for r in long]==[1717,3000,2372,3000,3000,1702] and long[2][5]==2375
assert 'projected_rad_s=2.187325818e-07' in read(R/'long/simd/bullet-mjcf-dantzig/stderr.log')
assert read(R/'long-recheck.log').count('MATCH')==6
table('duration.csv','profile method status commands_sent last_state_substep logged_physics_steps last_phase',long)
matrix=[
['Linux original test names Release','187/191','FAIL','46 standalone + 145 SDK names. Repeats in 34/34 shared excluded'],
['Linux original test names Checked','188/191','FAIL','34/34 shared repeats excluded. 3 SDK differences'],
['Three application runs','243/243','EXITS_MATCH','3 x 81, including expected guard rejection. See physics tests below'],
['Registered including full robot and runtime','138/138','PASS','46 per build. Common Linux executables reused where applicable'],
['Original numeric comparators','18/21','FAIL','Three stand failures. See each contact-stand.log'],
['Guard-aware open loop','12/12 stopped','GUARD','Playback of home-state inputs, no walking completion'],
['Public CPU ONNX control','12/18 complete','GUARD','Six PGS falls. No original final policy'],
['750-tick public command sequence','3/6 complete','FAIL','Two guard events. One pre-contact certificate error. Six replay outcomes reproduced'],
['Windows native inference replay','540 ticks','PASS','Same captured inputs only, 18 trajectories'],
['Recovery passive plumbing','12/12','CONTROLLED','Controlled plane. No physical parity claim'],
['Active and baseline protocol','36/36','CONTROLLED','40 steps each. Mode commands and perturbation, no trained stand-up'],
['Viewer and transition logic','2 fixtures','CONTROLLED','Six headless demos per build. No interactive rendering'],
['Original final policy and active recovery','0','PENDING','Requires original open-robotics-main assets and config'],
['Native Windows build','43 PE64','COMPILED','Zig/Clang. 46 registered. Eight apps'],
['Native Windows execution','0/46','BLOCKED','Code integrity 3077, WinError 4551, no policy changes'],
['Windows vc143 Checked','0/103 SDK slots','PENDING','PowerShell syntax and names checked only. 34 overlap'],
['Interactive viewer','0','PENDING','Actual GUI input, rendering and live interaction pending'],
['Host four routes','917 pairs + 605 negatives','PASS','Frozen host reference traces. Separate from original application runs'],
['Private offline Linux replay','117 CSV','MATCH','Only pgs_us and correction_us excluded']
]
table('matrix.csv','test count status scope',matrix)
summary=dict(step=20,verdict='PARTIAL',original_policy=False,windows_native_cpp_run=False,
    sdk_failures={k:failures(v) for k,v in sdksets.items()},linux_unique_names=191,apps_per_profile=81,
    profiles=profiles,open_loop_stops=openstop,closed_loop=observed,windows_offline_ticks=540,
    duration=long,physics_failures=['contact-stand','long-simd-bullet-precontact'],external_inputs_pending=['hd1910_velocity_final.onnx','hd1910_standup_best.onnx','hd1910_policies.json','view_walk_recovery.py','microduck_hd1910_recovery_env_cfg.py'],
    package_sha256=digest(archive))
save('summary.json',json.dumps(summary,indent=2,sort_keys=True)+'\n')
print('Evidence MATCH. Step 20 PARTIAL. Linux 187/191 and 188/191. Stand fails. Policy snapshot only. Windows native C++ pending.')
if '--strict' in sys.argv:sys.exit(2)
