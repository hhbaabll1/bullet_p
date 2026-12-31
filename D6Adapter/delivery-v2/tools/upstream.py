"""Execute unmodified original examples and rebuild all 33 source units with profiling."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import sys, csv, shlex, json, subprocess as sp, hashlib, re
R,W=map(Path,sys.argv[1:])
A=R.parents[2]
F=A/'build/step01-20261215-122702-3tByYx'
src=F/'input/D6/bullet/PhysX D6'
bridge=F/'d6/bridge'
R.mkdir();W.mkdir()
log=(R/'commands.log').open('x')
def run(args,*,dir=W):
    print(shlex.join(list(map(str,args))),file=log,flush=True)
    return sp.run(args,cwd=dir,check=True)
def trial(exe,tag,args):
    cmd=list(map(str,[exe,*args]))
    print(shlex.join(cmd),file=log,flush=True)
    with (R/(tag+'.csv')).open('xb') as out,(R/(tag+'.log')).open('xb') as err:
        sp.run(cmd,cwd=W,stdout=out,stderr=err,check=True)
    lines=(R/(tag+'.log')).read_text().splitlines()+(R/(tag+'.csv')).read_text().splitlines()
    return next(x for x in lines if x.startswith('completed,') or 'failures=0' in x)
def flags(name):
    f=bridge/'CMakeFiles'/(name+'.dir')/'flags.make'
    return sum([shlex.split(line.split('=',1)[1]) for line in f.read_text().splitlines() if line.startswith('CXX_')],[])
samples=[]
for exe in ['BulletD6OriginalExample','PhysXBridgeD6Example','PhysXBridgePgsExample']:
    for spec in (['cold','warm','restart','scaled'] if 'Pgs' in exe else ['drive','lock']):
        key='--mode=' if 'Pgs' in exe else '--case='
        label=exe+'-'+spec
        status=trial(bridge/exe,label,[key+spec,'--steps=240','--check'])
        assert 'completed,' in status and 'steps=240' in status,status
        samples.append(dict(executable=exe,mode=spec,status=status,trajectory=label+'.csv'))
(R/'cases.json').write_text(json.dumps(samples,indent=2)+'\n')
archive=bridge/'libPhysXPrepBridge.a'
units=sp.check_output(['ar','t',archive],text=True).splitlines()
assert len(set(units))==len(units)==33
def compile_one(obj):
    name=obj[:-2]
    f=src/name
    assert f.is_file() and f.read_bytes()==(A.parent/'D6/bullet/PhysX D6'/name).read_bytes()
    run(['c++',*flags('PhysXPrepBridge'),'-DPHYSX_BRIDGE_PROFILE_PREP=1','-c',f,'-o',obj])
with ThreadPoolExecutor(4) as pool:list(pool.map(compile_one,units))
run(['ar','rcs','profile.a',*units])
name='PhysXBridgePgsBenchmark'
libs=[F/'d6/bullet3/src'/k/('lib'+k+'.a') for k in ['BulletDynamics','BulletCollision','LinearMath']]
run(['c++',*flags(name),'-DPHYSX_BRIDGE_PROFILE_PREP=1',src/'examples/PgsBenchmark.cpp','profile.a',*libs,'-o','profile'])
args=['--run','--joints=8,32,128','--samples=5','--warmup=8','--frames=32']
for exe,label in [(bridge/name,'regular'),(W/'profile','profile')]:
    for cmd,suffix in [(['--check'],'check'),(['--first-step-check'],'first'),(args,'full')]:
        assert 'failures=0' in trial(exe,label+'-'+suffix,cmd)
def read(f):return list(csv.DictReader(f.open()))
def same(a,b):
    assert len(a)==len(b)
    for x,y in zip(a,b):
        for k in x:
            if not k.endswith('_us'):assert x[k]==y[k],(k,x[k],y[k])
a=read(R/'regular-full.csv')
b=read(R/'profile-full.csv')
c=read(R/'regular-first.csv')
d=read(R/'profile-first.csv')
assert len(a)==96 and len(c)==32
same(a,b);same(c,d)
same(a,read(A/'results/d6-external-v2-step20-20261219-0346/frozen/run1.csv'))
stages=[k for k in b[0] if k.endswith('_calls')]
assert stages and any(float(v[k])>0 for v in b for k in stages)
assert not any(int(v[k]) for v in c for k in ('position_seed_rows','velocity_seed_rows','nonzero_seed_rows'))
(R/'profile.json').write_text(json.dumps(dict(ordinary_examples=len(samples),source_units=len(units),full_identical=len(a),first_identical=len(c),profile_stages=stages,scope="diagnostic only, timings not for ranking"),indent=2)+'\n')
print('UPSTREAM MATCH',len(a),len(c),len(stages))
