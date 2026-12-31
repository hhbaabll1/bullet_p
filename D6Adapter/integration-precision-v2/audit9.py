"""Report the continuous integration contract separately from FP32 trajectory equality."""
from pathlib import Path
import sys,subprocess as sp,zipfile,csv,json,hashlib,shutil,re
if not __debug__:raise RuntimeError('assertions disabled')
s=Path(__file__).resolve().parent
w,r=map(lambda a:Path(a).resolve(),sys.argv[1:3])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def text(p):return (r/p).read_text()
def rows(name):
    with (r/name).open(newline='') as f:return list(csv.DictReader(f))
def verify(d,f):
    sp.run(['sha256sum','-c','--quiet',f],cwd=d,check=True)
def jsonfile(n):return json.loads(text(n))
verify(s,'SOURCE.sha256')
for name in ['before','after','compat','final','checked','phases','gridvalid','dist','xyz','workercheck','routes','loads','evolution']:
    assert int(text(name+'.rc'))==0,name
assert sha(r/'before.git')==sha(r/'after.git')
for k in ['final','public2']:
    verify(w/k/'install',r/k/'install.sha256')
for d in [r,r/'public2']:verify(d,r/'baseline.sha256')
for k in ['src-candidate','src-loads','src-evolution']:
    if not (r/k).exists():continue
    verify(r/k,'SOURCE.sha256')
    for line in text(k+'/SOURCE.sha256').splitlines():
        digest,name=line.split('  ',1)
        if k=='src-candidate' and name=='replay.sh':
            before=text(k+'/replay.sh')
            assert before.count('run xyz python3')==1
            assert (s/name).read_text()==before.replace('run xyz python3','run loads python3 -B "$S/loads9.py" "$W" "$R"\nrun evolution python3 -B "$S/evolution9.py" "$W" "$R"\nrun xyz python3')
        else:assert sha(s/name)==digest,name
assert 'FP9 CROSS-WIDTH PASS cases=64 fields=1152' in text('loads.log')
assert text('evolution.log').count('FP9 ANALYTIC PASS')==2
evolution=rows('evolution/evolution_double.csv')
assert len(evolution)==6 and all(int(z['frames'])==512 for z in evolution)
routes=jsonfile('paired-routes/results.json')
assert len(routes)==16 and all(v['rc']==0 and 'PASS' in v['output'] for v in routes.values())
for k in ['final','checked']:
    assert '100% tests passed out of 184' in text(k+'/ctest.log')
    x=text(k+'/ordered/observed.log')
    for token in ['FP6 LIVE PASS width=4 routes=4 worlds=8','FP6 LIVE PASS width=8 routes=4 worlds=24',
                  'FP6 VECTOR PASS host=8 arithmetic=8 modes=3 rows=6144','FP6 LIFE PASS']:
        assert token in x,token
    assert x.count('original_fields=86016')==2 and x.count('FP6 REPLAY PASS rows=2240 fields=33600')==2
    for n in ['oracle','corpus','replay_float','replay_double']:
        assert 'differences=0' in text(k+'/'+n+'.log')
    for file in ['warm.hpp','warm_seed.inc','warm_api.inc']:
        assert sha(Path('/home/ai/wangky/physics/D6Adapter/cache-precision-v2')/file)==sha(w/k/'precision'/file)
    assert sha(s/'host.h')==sha(r/k/'continuous/host.h')
    o=text(k+'/continuous/observed.log')
    for token in ['MOTION PASS host=4 frames=163','MOTION PASS host=8 frames=489',
                  'SHARED PASS host=4 worlds=24 steps=72','SHARED PASS host=8 worlds=48 steps=144',
                  'STATE PASS host=4 records=18 restores=3','STATE PASS host=8 records=54 restores=9']:
        assert 'FP9 '+token in o,token
    for p in ['float','double']:
        for t in ['motion','state','shared']:
            f='continuous/fp9'+t+'_'+p+'.csv'
            assert sha(r/'final'/f)==sha(r/k/f),f
    assert sha(w/k/'precision/gyro32.inc')==sha(w/'final/precision/gyro32.inc')
    paired=text(k+'/paired/observed.log')
    for token in ['FP8 PHASE PASS host=4 frames=18','FP8 PHASE PASS host=8 frames=54',
                  'FP8 FEEDBACK PASS host=4 samples=22 breaks=6','FP8 FEEDBACK PASS host=8 samples=66 breaks=18']:
        assert token in paired,token
    assert paired.count('FP8 CROSS PASS worlds=24 boundaries=24 tiny=12 sweeps=256')==2
    for p in ['float','double']:
        for t in ['phase','feedback','cross']:
            f='paired/fp8'+t+'_'+p+'.csv'
            assert sha(r/'final'/f)==sha(r/k/f)
        for x in rows(k+'/paired/fp8phase_'+p+'.csv'):
            if x['case']=='half-ulp':
                assert float(x['position'])==0 and float(x['final'])==2.**(-24 if int(x['policy'])==1 else -53)
            if x['case']=='spin-reject':assert int(x['admission'])==8
    h=text(k+'/warm/observed.log')
    for token in ['FP7 ROUTES PASS width=4 worlds=160','FP7 ROUTES PASS width=8 worlds=480',
                  'FP7 PHASE PASS host=4 frames=13','FP7 PHASE PASS host=8 frames=39',
                  'FP7 BASIS PASS host=8 policy=3 accepted=11 rejected=9']:
        assert token in h,token
    if k=='checked':
        for f in ['fp7phase_double','fp7phase_float','fp7routes_double','fp7routes_float']:
            assert sha(r/'final/warm'/(f+'.csv'))==sha(r/'checked/warm'/(f+'.csv'))
for k in ['float','double']:assert 'PASS V1 tests=55' in text('final/v1-'+k+'.log')
for k in ['tree','public2']:
    assert '100% tests passed out of 93' in text('continuous-'+k+'.tests.log')
    x=text('continuous-'+k+'.xml')
    assert x.count('FP6 XYZ host=')==2 and x.count('FP6 EDGE PASS')==4
    assert x.count('FP7 BOUNDS PASS')==4 and 'FP7 STATE PASS' in x
assert text('xyz.log').count('checks=53760 negative_zero=3044 differences=0')==4
assert jsonfile('matrix/summary.json')['matched']==196
def key(t):return (t['case'],int(t['frame']),int(t['row']),t['field'])
profiles=['numeric','native','source32','mixed64','host64']
metrics={}
trace={}
oracle=list(csv.DictReader((r.parent/'d6-fp64-audit-01-03-20261219-1319/trace/source.ops.csv').open()))
for name in profiles:
    phase={key(x):x for x in rows(name+'/phase-deltas.csv') if x['precision']=='double'}
    assert len(phase)==2688
    trace[name]=phase
    summary=jsonfile(name+'/summary.json')
    assert summary['samples']==15360 and not any(summary['raw_differences'].values())
    assert int(text('numeric.rc' if name=='numeric' else name+'/numeric.rc'))==int(bool(summary['unexpected']))
    assert set(phase)==set(trace['numeric'])
    assert all(all(phase[k][f]==trace['numeric'][k][f] for f in ['source','tolerance']) for k in phase)
    m=metrics[name]=dict(phase=summary['phase']['double'],unexpected=summary['unexpected'],
          outside=sum(x['inside']=='0' for x in phase.values()))
    if name in ['numeric','native']:continue
    for suffix in ['.csv','.phase.csv']:assert sha(r/name/('double'+suffix))==sha(r/name/('captured'+suffix))
    ops=rows(name+'/ops.csv')
    assert len(ops)==len(oracle)==2240
    assert all(all(x[k]==y[k] for k in ('case','frame','seq','sweep','row')) for x,y in zip(ops,oracle))
    diffs={k:sum(float(x[k])!=float(y[k]) for x,y in zip(ops,oracle)) for k in list(ops[0])[6:]}
    assert diffs==jsonfile(name+'/ops.json')['different']
    g=jsonfile(name+'-grid/summary.json')
    assert g['grid_total']==96 and g['frames_per_engine']==3920 and len(rows(name+'-grid/trials.csv'))==98
    assert int(text(name+'-grid/grid.rc'))==int(not g['accepted'])
    m.update(operation_differences=diffs,grid_passed=g['grid_passed'],matrix_accepted=g['accepted'],
             seed_drift=g['seed_mismatch_indices'],outside_by_field=g['outside_by_field'],max_position=g['maxima']['max_position'],
             pressure={x['joints']:dict(passed=bool(x['physical']),max_position=x['max_position']) for x in g['pressure']})
old=r.parent/'d6-fp64-step08-20261220-0002'
for name in profiles[2:]:
    prev={key(x):x for x in csv.DictReader((old/name/'phase-deltas.csv').open()) if x['precision']=='double'}
    assert prev.keys()==trace[name].keys()
    new=trace[name]
    assert all(new[k]['source']==prev[k]['source'] and new[k]['tolerance']==prev[k]['tolerance'] for k in new)
    metrics[name]['phase_changes']=dict(previous_outside=sum(v['inside']=='0' for v in prev.values()),
        changed=sum(float(v['v2'])!=float(prev[k]['v2']) for k,v in new.items()),
        fixed=sum(v['inside']=='1' and prev[k]['inside']=='0' for k,v in new.items()),
        regressed=sum(v['inside']=='0' and prev[k]['inside']=='1' for k,v in new.items()))
    z=metrics[name]['observations']=jsonfile(name+'-grid/seeds.json')
    counts=[0]*9
    with (r/(name+'-grid/observations.csv')).open() as data:
        for i,line in enumerate(csv.reader(data),1):
            assert len(line)==9
            for axis,v in enumerate(line):counts[axis]+=int(v)
    assert i==z['joint_frames']==171560
    assert counts[2:]==[z[k] for k in ['position','velocity','low_position','low_velocity','square','rectangular','moving']]
    assert counts[2:4]==[689130,314496]
    if name=='host64':assert counts[2:4]==counts[4:6]
    if name=='source32':assert counts[4:6]==[0,0]
worker=jsonfile('worker9check/summary.json')
assert len(worker)==4
for k,stats in worker.items():
    assert stats['fields']==8396 and stats['outside']==0
    for field in ['position_initial','velocity_initial']:
        assert stats['seeds'][field]['exact']==stats['seeds'][field]['samples']==356
assert text('workercheck.log').count('FP7 ROUTES PASS')==2
t=r/'D6Adapter-Integration-Linux-x86_64.tar.gz'
for k,stats in worker.items():
    stats['exact']=sum(v['exact'] for v in stats['seeds'].values())
    assert sum(v['samples'] for v in stats['seeds'].values())==8396
    prior=old/'worker8check'/(k+'.csv')
    stats['previous_exact']=sum(float(x['absolute_error'])==0 for x in csv.DictReader(prior.open()))
    assert stats['exact']>=stats['previous_exact']
    if k=='float-1':assert stats['exact']==8396
    if k=='double-1':assert all(v['samples']==v['exact'] for field,v in stats['seeds'].items() if field!='basis')
assert all(metrics['source32']['operation_differences'][k]==0 for k in ['stored','storedDelta','applied'])
assert all(v==0 for k,v in metrics['source32']['phase']['maxima'].items() if k.endswith('total'))
assert worker['double-1']['exact']==8396 and not metrics['source32']['unexpected']
assert metrics['source32']['matrix_accepted'] and metrics['source32']['grid_passed']==96
assert metrics['source32']['phase_changes']['fixed']==44 and not metrics['source32']['phase_changes']['regressed']
for name in ['host64','mixed64']:
    assert metrics[name]['phase_changes']['changed']==0 and metrics[name]['observations']['changed']==0
gate=dict(routes=routes,independent_trajectory=evolution,scope='Continuous motion and writeback',phase_contract=True,
          integration_contract=True,source32_accepted=(not metrics['source32']['unexpected'] and metrics['source32']['matrix_accepted']),
          motion_frames=652,shared_steps=216,restore_count=12,gyroscopic_cross_checks=1152,original_worker=worker,
          all_original_tolerances=all(not metrics[m]['unexpected'] and metrics[m]['matrix_accepted'] for m in profiles[2:]),
          normal=184,sanitized=184,v1_per_width=55,relocated_per_profile=93,compat_traces=196,
          vector_per_mode=2048,xyz_calls=2240,xyz_signed_checks_per_build=53760,xyz_bit_differences=0,
          profiles=metrics,sdk_sha256=sha(t),source_manifest_sha256=sha(s/'SOURCE.sha256'),baseline='unchanged')
print('PAIRED',gate['phase_contract'],'PHASE',[v['outside'] for v in metrics.values()],'ALL',gate['all_original_tolerances'],'SDK',sha(t))
if '--dry' in sys.argv:raise SystemExit(0)
with (r/'phase-comparison.csv').open('x',newline='') as f:
    c=csv.writer(f)
    c.writerow(['case','frame','row','field','source','tolerance']+profiles+[m+'_inside' for m in profiles])
    for k in sorted(trace['numeric']):
        x=trace['numeric'][k]
        c.writerow(list(k)+[x['source'],x['tolerance']]+[trace[m][k]['v2'] for m in profiles]+[trace[m][k]['inside'] for m in profiles])
(r/'gate.json').write_text(json.dumps(gate,indent=2)+'\n')
files={}
def add(p,n=None):
    assert p.is_file(),str(p)
    files[n or str(p.relative_to(r))]=p
for p in s.rglob('*'):
    if p.is_file():add(p,'integration-precision-v2/'+str(p.relative_to(s)))
for name in ('HANDOFF.md','REPORT.md'):
    shutil.copyfile(s/name,r/name);add(r/name)
for key in ('final','checked'):
    for name in ('ctest.log','build.log','configure.log','commands.log','results.xml','ordered/ordered.patch','ordered/observed.log','ordered/host.h','ordered/fp6-double.csv','ordered/fp6-float.csv','oracle.log','corpus.log','replay_float.log','replay_double.log','precision.patch'):
        add(r/key/name)
for key in ('tree','public2'):
    for ext in ('tests.log','xml'):add(r/('continuous-'+key+'.'+ext))
for name in ('before.log','after.log','before.git','after.git','gate.json','phase-comparison.csv','final/v1-float.log','final/v1-double.log','final/install.sha256','final/consumer.log','public2/install.sha256','public2/numeric.rc','public2/numeric.log','public2.log','numeric.log','numeric.rc','baseline.log','baseline.sha256','dist.log','phases.log','matrix.log','gridvalid.log','workercheck.log','xyz.log','routes.log','loads.log','evolution.log','final/ordered/reference.csv'):
    add(r/name)
for ln in text('baseline.sha256').splitlines():
    name=ln.split('  ',1)[1]
    add(r/name);add(r/'public2'/name)
for name in ('matrix','native','xyz','final/continuous','checked/continuous','evolution','loads','final/paired','checked/paired','paired-routes','final/warm','checked/warm','worker9check','source32','mixed64','host64','source32-grid','mixed64-grid','host64-grid'):
    for p in (r/name).iterdir():
        if p.is_file():add(p)
for name in ['before','after','compat','final','checked','phases','gridvalid','dist','xyz','workercheck','routes','loads','evolution']:add(r/(name+'.rc'))
for name in ['source.ops.csv','source.inputs.csv']:add(r.parent/'d6-fp64-audit-01-03-20261219-1319/trace'/name,'original/'+name)
for name in ['mixed64.inc','prepared64.inc','gyro32.inc','advance32.cpp']:add(w/'final/precision'/name,'generated/'+name)
add(t)
manifest=''.join(sha(p)+'  '+n+'\n' for n,p in sorted(files.items()))
(r/'bundle.sha256').write_text(manifest)
with zipfile.ZipFile(r/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4,strict_timestamps=False) as z:
    for name,p in sorted(files.items()):z.write(p,name)
    z.writestr('SHA256SUMS',manifest)
print('ZIP',len(files),sha(r/'audit.zip'),gate['all_original_tolerances'])
