#!/usr/bin/env python3
"""Fixed-budget companion to the equal-error scan, using the frozen 96 PGS cases.
Usage: python3 -B fixed12.py build|smoke|run BUILD RESULTS INSTALL
Run the two measurement modes under taskset -c 2. No IPC or mixed-world sampling here.
"""
import ast
import csv
import difflib
import gzip
import hashlib
import io
import json
import math
import os
import re
import shlex
import shutil
import subprocess as sp
import sys
import tempfile
import time
from pathlib import Path
from statistics import mean, median

if not __debug__:
    raise RuntimeError('assertions required')
action, build_root, result_root, install = sys.argv[1:]
assert action in ('build', 'smoke', 'run')
os.umask(0o077)
for name in ('LD_LIBRARY_PATH','LD_PRELOAD','CPLUS_INCLUDE_PATH','CPATH','D6FP_SHIFT','D6FP_PROJECT'):
    os.environ.pop(name,None)
os.environ.update(LC_ALL='C.UTF-8', OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
A = Path('/home/ai/wangky/physics/D6Adapter')
S = A/'performance-v2/fixed'
F = A/'results/d6-fp64-step10-20261220-01'
direct = A/'build/d6-external-v2-step20-20261219-0346/release/final/new/matrix_direct'
I = Path(install).resolve(strict=True)
lib = (I/'lib/libD6Build.so.2').resolve(strict=True)
assert I in lib.parents
W = Path(build_root).resolve(strict=True)/'fixed'
R = Path(result_root).resolve(strict=True)/('fixed' if action=='run' else 'fixed-'+action)
R.mkdir()
app = W/'bin/matrix_double'
keys=['topology','joints','preprocessing','scaled','mode']
modes=['plain','observe','warm','restart']
engines=['direct','source32','mixed64','host64','mixed64_grid32','host64_grid32',
         'mixed64_relative64','host64_relative64']
drivers={'direct':(direct,'-','-')}
for code,name in enumerate(engines[1:],1):
    drivers[name]=(app,lib,str(code))

def read(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))

def sha(data):
    return hashlib.sha256(data).hexdigest()

def write(name,rows):
    with (R/name).open('x',newline='') as h:
        wr=csv.DictWriter(h,fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)

def pin(path):
    return sha(path.read_bytes())+'  '+str(path)+'\n'

def verify():
    sp.run(['sha256sum','--quiet','-c',W/'inputs.sha256'],check=True,cwd=W)

tests=read(S/'oracle.csv')
assert len(tests)==len({tuple(r[k] for k in keys) for r in tests})==96
assert all((t['samples'],t['warmup'],t['frames'])==('5','8','32') for t in tests)
refs={}
paths=[S/'matrix.cpp',S/'CMakeLists.txt',S/'run.py',S/'oracle.csv',direct,lib,
       I/'lib/libD6BuildHost_double.a',I/'host/lib/double/libBulletDynamics.a']
for name in engines[1:]:
    policy,_,space=name.partition('_')
    path=F/(space or 'default')/(policy+'-grid')/'trials.csv'
    paths.append(path)
    refs[name]=[x for x in read(path) if x['grid']=='1']
    assert len(refs[name])==96
    for i,(row,cell) in enumerate(zip(refs[name],tests)):
        assert int(row['case'])==i and all(row[k]==cell[k] for k in keys)
        assert row['original_sha']==refs['source32'][i]['original_sha'] and row['seed_match']=='1'

def compile_client():
    """Use the original workload and clock. Select row and spatial policies outside timing."""
    W.mkdir()
    original=(S/'matrix.cpp').read_text()
    x=original
    for key,replacement in [
        ('#include <d6x/host.hpp>','#include <d6x/host.hpp>\n#include <d6z/host.h>'),
        ('D6KHostV2 k{};', '''D6KHostV2 k{};
    D6JHostV2 rows{};D6WHostV2 warm{};D6VHostV2 precise{};D6ZHostV2 spatial{};
    unsigned rowPolicy=0,space=0;'''),
        ('REQUIRE_FP(phases.scalar_bytes==sizeof(btScalar));','''REQUIRE_FP(phases.scalar_bytes==8 && sizeof(btScalar)==8);
            SUCCESS(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
            SUCCESS(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
            SUCCESS(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof precise,&precise));
            SUCCESS(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
            const int code=std::atoi(path);
            REQUIRE_FP(code>=1 && code<=7);
            rowPolicy=code==1?D6J_SOURCE32:(code%2==0?D6J_MIXED64:D6J_HOST64);
            space=code<=3?0u:unsigned(code<=5?D6Z_GRID32:D6Z_RELATIVE64);'''),
        ('a.k.create(a.session,w,&h,sizeof h,0,&id)','a.rows.create(a.session,w,&h,sizeof h,0,a.rowPolicy,&id)'),
        ('a.cache.configure(w,id,&c,sizeof c)','a.warm.configure(w,id,&c,sizeof c)'),
        ('else SUCCESS(a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick));',
         '''else if(a.space)SUCCESS(a.spatial.step(w,&opt,sizeof opt,&tick,sizeof tick,a.space));
        else SUCCESS(a.precise.step(w,&opt,sizeof opt,&tick,sizeof tick));'''),
        ('                    count(p,r);','''                    D6WTraceV2 active{};
                    SUCCESS(a.warm.read(w,id,&active,sizeof active));
                    REQUIRE_FP(active.policy==a.rowPolicy && active.count==6);
                    REQUIRE_FP(p.capture==D6_REUSE_READY && active.capture==p.capture && active.admission==p.admission);
                    if(p.admission==D6_REUSE_READY)++r.ready;
                    for(int k=0;k<6;++k){
                        const auto& row=x.rows[k];
                        REQUIRE_FP(active.active[1][k]==row.position_total && active.active[2][k]==row.velocity_total);
                        if(p.position_seed_rows&(1u<<k)){
                            REQUIRE_FP(row.position_initial==active.seed[0][k]);
                            ++r.p;r.nz+=active.seed[0][k]!=0;
                        }
                        if(p.velocity_seed_rows&(1u<<k)){
                            REQUIRE_FP(row.velocity_initial==active.seed[1][k]);
                            ++r.v;r.nz+=active.seed[1][k]!=0;
                        }
                    }''')]:
        assert x.count(key)==1,key
        x=x.replace(key,replacement)
    (W/'matrix.cpp').write_text(x)
    shutil.copy2(S/'CMakeLists.txt',W)
    (R/'driver.patch').write_text(''.join(difflib.unified_diff(
        original.splitlines(True),x.splitlines(True),'original/matrix.cpp','fixed/matrix.cpp')))
    with (R/'build.log').open('x') as log:
        for cmd in [['cmake','-S',W,'-B',W/'bin','-DCMAKE_BUILD_TYPE=Release',
                     '-DCMAKE_PREFIX_PATH='+str(I),'-DD6Construction_DIR='+str(I/'lib/cmake/D6Construction')],
                    ['cmake','--build',W/'bin','--target','matrix_double','--parallel','2']]:
            print(shlex.join(list(map(str,cmd))),file=log,flush=True)
            sp.run(cmd,cwd=W,check=True,stdout=log,stderr=sp.STDOUT)
    for p in [W/'matrix.cpp',W/'bin/compile_commands.json',W/'bin/CMakeFiles/matrix_double.dir/link.txt']:
        shutil.copy2(p,R)
    (W/'inputs.sha256').write_text(''.join(map(pin,paths+[app,W/'matrix.cpp',W/'CMakeLists.txt'])))
    verify()
    shutil.copy2(W/'inputs.sha256',R)
    print('FP12 FIXED BUILD PASS',app)

if action=='build':
    compile_client()
    sys.exit(0)

assert sorted(os.sched_getaffinity(0))==[2],'pin to CPU 2'
verify()
# Reuse only the original parser, launch, timing and tolerance helpers. The
# upstream top-level runner also invokes the historical IPC suites, excluded here.
code=(S/'run.py').read_text()
functions=[f for f in ast.parse(code).body if isinstance(f,ast.FunctionDef)
           and f.name in ('errors','one','percentile')]
assert len(functions)==3
exec(compile(ast.Module(body=functions,type_ignores=[]),str(S/'run.py'),'exec'),globals())
shutil.copy2(S/'oracle.csv',R)
shutil.copy2(W/'inputs.sha256',R)
(R/'helpers.py').write_text('\n\n'.join(ast.get_source_segment(code,f) for f in functions)+'\n')
smoke=action=='smoke'
samples=1 if smoke else 5
rounds=1 if smoke else 2
todo=[0,1,2,3,79,95] if smoke else list(range(96))
meta=dict(cpu=sorted(os.sched_getaffinity(0)),start=time.strftime('%FT%T%z'),load=os.getloadavg(),
          smoke=smoke,iterations=[4,1],dt=1/128,warmup=8,samples=samples,rounds=rounds,engines=engines)
(R/'metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
problems=[]
trials=[]
paired={}
all_ns={}
start=time.monotonic()
with tempfile.TemporaryDirectory(dir=W) as tmp, gzip.open(R/'frames.csv.gz','xt',newline='',compresslevel=2) as f, \
        (R/'commands.jsonl').open('x') as commands:
    raw=csv.writer(f)
    raw.writerow('trial case engine sample frame step_ns ready pseeds vseeds nonzero digest'.split())
    for trial in range(1,rounds+1):
        for j,i in enumerate(todo if trial==1 else todo[::-1]):
            group=tests[i]
            assert group['mode']==modes[i%4]
            labels=engines if (i+trial)%2 else engines[::-1]
            data={}
            for name in labels:
                item=one(name,group,i,trial,Path(tmp)/'run.bin')
                if item is None:
                    raise RuntimeError(problems[-1])
                data[name]=item
            base,reference=data['direct']
            assert base['trace_sha']==refs['source32'][i]['original_sha'] and base['checksum_match'],i
            for name,(r,content) in data.items():
                key=(name,i)
                prev=paired.setdefault(key,[])
                r['repeat']=int(not prev or all(r[k]==prev[0][k] for k in ('trace_sha','frame_seed_sha')))
                r['frame_seed_match']=int(r['frame_seed_sha']==base['frame_seed_sha'])
                err=errors(reference,content,int(group['joints']))
                for field,v in zip(('dx','dangle','dv','domega','dimpulse','first_off'),err):
                    r[field]=v
                r['physical']=int(not err[-1])
                r['frozen_match']=int(name=='direct' or (r['trace_sha']==refs[name][i]['native_sha']
                                     and r['physical']==int(refs[name][i]['physical'])))
                r['admissible']=int(all(r[x] for x in ('seed_counts','frame_seed_match','physical','repeat','frozen_match')))
                trials.append(r)
                prev.append(r)
                assert r['repeat'] and r['seed_counts'] and r['frame_seed_match'] and r['frozen_match'],r
            if j%8==7 or j+1==len(todo):
                print('trial',trial,'cases',j+1,'elapsed',round(time.monotonic()-start,1),flush=True)
assert len(trials)==len(todo)*len(engines)*rounds
write('trials.csv',trials)
with gzip.open(R/'frames.csv.gz','rt',newline='') as f:
    for v in csv.DictReader(f):
        if int(v['frame'])>8:
            all_ns.setdefault((v['engine'],int(v['case'])),[]).append(int(v['step_ns']))
cases=[]
for i in todo:
    ref=median(v['median_sample_us'] for v in paired['direct',i])
    for name in engines:
        group=paired[name,i]
        assert len(group)==rounds
        ok=all(v['admissible'] for v in group)
        t=median(v['median_sample_us'] for v in group)
        ns=all_ns[name,i]
        assert len(ns)==rounds*samples*32 and min(ns)>0
        cases.append(dict(case=i,engine=name,**{k:tests[i][k] for k in keys},admissible=int(ok),
                          median_us=t,p95_us=.001*percentile(ns),direct_us=ref,
                          ratio_to_direct=t/ref if ok else '',physical=group[0]['physical'],
                          **{k:group[0][k] for k in ('dx','dangle','dv','domega','dimpulse','first_off')}))
write('cases.csv',cases)
accepted={e:[v for v in cases if v['engine']==e and v['admissible']] for e in engines}
common=[i for i in todo if all(all(v['admissible'] for v in paired[n,i]) for n in engines)]
summary=dict(cases=len(todo),launches=len(trials),frames=len(trials)*40*samples,
             timed_frames=len(trials)*32*samples,smoke=smoke,elapsed=time.monotonic()-start,
             passed={e:len(valid) for e,valid in accepted.items()},common_count=len(common),
             common_cases=common,final_load=os.getloadavg())
if not smoke:
    assert summary['passed']=={e:(56 if e in ('mixed64','host64','mixed64_relative64','host64_relative64') else 96)
                               for e in engines},summary
    assert len(common)==56
    summary['common_ratio_to_direct']={e:median(v['ratio_to_direct'] for v in valid if v['case'] in common)
                                      for e,valid in accepted.items()}
    summary['compatible_ratio_to_direct']={e:median(v['ratio_to_direct'] for v in valid)
                                          for e,valid in accepted.items()}
verify()
(R/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('FP12 FIXED COMPLETE',summary['passed'],'common',len(common),'seconds',round(summary['elapsed'],2))
