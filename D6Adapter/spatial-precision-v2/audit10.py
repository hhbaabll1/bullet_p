"""Audit source compatibility separately from high precision geometry."""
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
a=Path('/home/ai/wangky/physics/D6Adapter')
v=a/'integration-precision-v2'
old=r.parent/'d6-fp64-step09-20261220-01'
verify(v,'SOURCE.sha256')
jobs='before after normal checked compat phases default relative64 grid32 large reference sanity dist xyz workercheck routes relative_routes loads evolution'.split()
for name in jobs:assert int(text(name+'.rc'))==0,name
assert sha(r/'before.git')==sha(r/'after.git')==sha(old/'after.git')
for k in ['final','public2']:verify(w/k/'install',r/k/'install.sha256')
for base in [r,r/'public2']:verify(base,r/'baseline.sha256')
# The original run used separate staging directories for compilation and clients.
for folder,names in {'candidate':['test.sh','relative.inc','CMakeLists.txt','host.h','extend10.py','include/d6q/revision.h'],
                    'tests':['grid10.py'],'reference':['tests10.py','fp10state.cpp','fp10reference.cpp'],
                    'large':['large10.py','measure.inc'],'extra':['routes10.py'],
                    'package':['package10.py','client10.cmake','fp10layout.c','fp10reference.cpp','fp10geometry.cpp','fp10shared.cpp','fp10state.cpp','host.h'],
                    'sanity':['sanity10.py','fp10reference.cpp','fp10geometry.cpp','fp10shared.cpp','fp10state.cpp']}.items():
    root=r/('src-'+folder)
    if root.exists():
        verify(root,'SOURCE.sha256')
        for name in names:assert sha(s/name)==sha(root/name),name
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
    assert sha(v/'host.h')==sha(r/k/'continuous/host.h')
    assert sha(s/'host.h')==sha(r/k/'spatial/host.h')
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
    assert '100% tests passed out of 99' in text('spatial-'+k+'.tests.log')
    x=text('spatial-'+k+'.xml')
    assert x.count('FP6 XYZ host=')==2 and x.count('FP6 EDGE PASS')==4
    assert x.count('FP7 BOUNDS PASS')==4 and 'FP7 STATE PASS' in x
assert text('xyz.log').count('checks=53760 negative_zero=3044 differences=0')==4
assert jsonfile('matrix/summary.json')['matched']==196

from itertools import product
from collections import Counter
import math
assert sha(r/'final/spatial/spatial.patch')==sha(r/'checked/spatial/spatial.patch')
route=jsonfile('relative-routes/results.json')
assert len(route)==7 and all(q['rc']==0 and 'PASS' in q['output'] for q in route.values())
assert text('sanity.log').count('MATCH fp10')==5
for name in ('fp10state_float','fp10state_double','fp10reference_double','fp10shared_double','fp10geometry_double'):
    f=name+'.csv'
    assert sha(r/'sanity'/('final-'+f))==sha(r/'sanity'/('checked-'+f))
    if (r/'reference'/f).exists():assert sha(r/'reference'/f)==sha(r/'sanity'/('final-'+f))
assert len(rows('sanity/final-fp10state_double.csv'))==84
assert len(rows('sanity/final-fp10shared_double.csv'))==144
geom=rows('sanity/final-fp10geometry_double.csv')
assert len(geom)==48
for g in geom:
    base,=[v for v in geom if v['shift']=='0' and all(v[k]==g[k] for k in ('kind','policy','sign'))]
    assert all(g[k]==base[k] for k in ('rows','error','position_impulse','gap'))
    assert (g['rows']=='0')==(int(g['kind'])>=2 and g['sign']=='-1')
models=rows('reference/fp10reference_double.csv')
assert len(models)==192 and all(z['frames']=='40' and z['accepted']=='1' for z in models)
def peak(data,key):
    vals=[float(s[key]) for s in data]
    assert all(math.isfinite(x) and x>=0 for x in vals)
    return max(vals)
oracle={}
for n,p in [('mixed64','2'),('host64','3')]:
    subset=[q for q in models if q['policy']==p]
    assert len(subset)==96 and len({tuple(q[k] for k in ['topology','joints','scaled','restart','shift']) for q in subset})==96
    oracle[n]={k:peak(subset,k) for k in subset[0] if k.startswith('max_')}
    for q in subset:
        for k in oracle[n]:
            limit='impulse_limit' if 'impulse' in k else ('v_limit' if 'max_v' in k else 'x_limit')
            assert float(q[k])<=float(q[limit])
worker=jsonfile('worker9check/summary.json')
assert len(worker)==4 and all(q['fields']==8396 and not q['outside'] for q in worker.values())
assert text('workercheck.log').count('FP7 ROUTES PASS')==2
profiles=['source32','mixed64','host64']
phases={}
for key in profiles:
    phase=rows(key+'/phase-deltas.csv')
    prior=list(csv.DictReader((old/key/'phase-deltas.csv').open()))
    assert phase==prior
    x=[q for q in phase if q['precision']=='double']
    assert len(x)==2688
    phases[key]=dict(Counter(q['field'] for q in x if q['inside']=='0'))
    assert sum(phases[key].values())=={'source32':0,'mixed64':53,'host64':50}[key]
modes=['default-source32',*[v+'-'+p for v,p in product(('default','relative64','grid32'),profiles[1:])]]
grid={}
refs=rows('large/reference.csv')
assert len(refs)==192
verify(r,'large/inputs.sha256')
assert len({(q['n'],q['chain'],q['improved'],q['scaled'],q['mode']) for q in refs})==192
for q in refs:
    for ext,k in [('bin','joined'),('raw','sha')]:assert sha(w/'large/direct'/(q['id']+'.'+ext))==q[k]
direct={q['sha'] for q in refs}
summary={}
tols=dict(position=1e-5,angle=1e-5,speed=1e-4,omega=1e-4,p_impulse=2e-5,v_impulse=2e-5)
checks=['position','relative','anchor_world','anchor_local','speed','omega','angle','anchor_speed','p_impulse','v_impulse']
for label in modes:
    mode,p=label.split('-')
    path=mode+'/'+p+'-grid/'
    g=jsonfile(path+'summary.json');seed=jsonfile(path+'seeds.json')
    assert g['tolerances']==dict(max_position=1e-5,dangle=1e-5,dv=1e-4,domega=1e-4,dimpulse=2e-5)
    assert g['grid_total']==96 and g['reference_frame_checks']==3920 and not g['seed_mismatch_indices']
    cases=rows(path+'trials.csv')
    assert len(cases)==98 and all(c['original_sha'] in direct for c in cases)
    assert int(text(path+'grid.rc'))==int(not g['accepted'])
    assert seed['joint_frames']==171560 and seed['position']==689130 and seed['velocity']==314496
    if mode=='default':assert seed['changed']==0
    if p=='source32' or mode=='grid32':assert g['accepted'] and g['grid_passed']==96 and all(q['physical'] for q in g['pressure'])
    grid[label]=dict(passed=g['grid_passed'],passed_pressure=sum(x['physical'] for x in g['pressure']),
        maxima=g['maxima'],outside=g['outside_by_field'],pressure={x['joints']:x['max_position'] for x in g['pressure']},seeds=seed)
    result=rows('large/'+label+'.csv')
    assert len(result)==(272 if mode=='grid32' else 816)
    assert len({tuple(q[k] for k in ('id','comparison','x','y','z')) for q in result})==len(result)
    record=summary[label]={}
    for kind,n in [('original',192),('isolated',80),('translation',544)]:
        if mode=='grid32' and kind=='translation':continue
        data=[x for x in result if x['comparison']==kind]
        assert len(data)==n and all(float(x['signal'])>0 for x in data)
        assert all(int(q['seed_frames'])==0 for q in data)
        obs={k:peak(data,k) for k in checks+['integral','signal']}
        if mode!='default':
            obs.update(raw_error=peak(data,'raw_error'),gap_error=peak(data,'gap_error'))
            assert obs['gap_error']<1e-10
        if mode=='relative64':
            assert obs['integral']<1e-10 and obs['raw_error']<1e-7
        if kind=='original':
            assert [q['id'] for q in data]==[str(i) for i in range(192)]
            obs['within_original']=sum(all(float(z[k])<=tol for k,tol in tols.items()) for z in data)
            if p=='source32' or mode=='grid32':assert obs['within_original']==192
        if kind=='isolated':assert max(obs[k] for k in checks)<1e-15
        if kind=='translation' and mode=='relative64':
            assert max(obs[k] for k in checks)<1e-8
            assert max(obs[k] for k in checks[:4])<1e-9
            assert obs['position']<summary['default-'+p]['translation']['position']
        record[kind]=dict(samples=n,**obs)
sdk=r/'D6Adapter-Spatial-Linux-x86_64.tar.gz'
gate=dict(step=10,validated=True,grid32_compatibility=True,relative64_physics=True,
          relative64_matches_original=all(grid['relative64-'+p]['passed']==96 for p in profiles[1:]),
          all_original_tolerances=all(q['passed']==96 and q['passed_pressure']==2 for q in grid.values()) and not any(phases.values()),
          normal=184,sanitized=184,installed=99,compatibility_traces=196,independent_model=oracle,
          grids=grid,extended=summary,prior_phase_outside=phases,constrained_1d=192,geometry=48,shared=144,
          original_source_unchanged=True,sdk_sha256=sha(sdk),source_manifest_sha256=sha(s/'SOURCE.sha256'))
print('STEP 10',gate['validated'],'ALL PROFILES',gate['all_original_tolerances'],'SDK',sha(sdk),flush=True)
if '--dry' in sys.argv:raise SystemExit(0)
(r/'gate.json').write_text(json.dumps(gate,indent=2,allow_nan=False)+'\n')
files={}
def add(p):files[str(p.relative_to(r))]=p
dest=r/'spatial-precision-v2'
shutil.copytree(s,dest)
for p in dest.rglob('*'):
    if p.is_file():add(p)
for n in ('HANDOFF.md','REPORT.md'):
    shutil.copyfile(s/n,r/n);add(r/n)
for n in jobs:
    for ext in ('.log','.rc'):add(r/(n+ext))
for n in ('gate.json','before.git','after.git','matrix.log','numeric.rc','numeric.log','baseline.sha256','baseline.log',
          'public2/install.sha256','final/install.sha256','final/v1-float.log','final/v1-double.log',
          'public2.log','public2/numeric.rc','public2/numeric.log','final/consumer.log'):add(r/n)
for line in text('baseline.sha256').splitlines():
    k=line.split('  ',1)[1];add(r/k);add(r/'public2'/k)
for k in ['tree','public2']:
    for ext in ['.tests.log','.xml']:add(r/('spatial-'+k+ext))
for name in ('final','checked'):
    for f in ('build.log','ctest.log','configure.log','commands.log','results.xml','oracle.log','corpus.log','replay_float.log','replay_double.log'):
        add(r/name/f)
    for d in ('ordered','warm','paired','continuous','spatial'):
        for p in (r/name/d).iterdir():
            if p.is_file():add(p)
for sub in ['reference','sanity','relative-routes','paired-routes','default','relative64','grid32','large','matrix','xyz','worker9check','evolution','loads','source32','mixed64','host64','native']:
    for p in (r/sub).rglob('*'):
        if p.is_file():add(p)
add(sdk)
assert all(p.is_file() and not p.is_symlink() for p in files.values())
manifest=''.join(sha(p)+'  '+n+'\n' for n,p in sorted(files.items()))
(r/'bundle.sha256').write_text(manifest)
verify(r,'bundle.sha256')
with zipfile.ZipFile(r/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4,strict_timestamps=False) as z:
    for name,p in sorted(files.items()):z.write(p,name)
    z.writestr('SHA256SUMS',manifest)
print('PACKAGE',len(files),sha(r/'audit.zip'))
