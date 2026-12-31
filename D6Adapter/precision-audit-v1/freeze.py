"""Re-run the frozen binaries and retain all numerical oracles, including failures."""
from common import *
import gzip,platform
D=R/'freeze';D.mkdir()
U=W/'freeze';U.mkdir()
C=(D/'commands.log').open('x')
def run(args,expect=0):
    print(shlex.join(list(map(str,args))),file=C,flush=True)
    a=sp.run(args,cwd=U,capture_output=True)
    if a.returncode!=expect:raise RuntimeError((args,a.returncode,a.stderr[-1500:]))
    return a
pins=[S/'numeric/executables.sha256',S/'numeric/inputs.sha256',B/'fixed/inputs.sha256',B/'pressure/bin/inputs.sha256',
    P/'fixed/run.py',P/'fixed/matrix.cpp',A/'acceptance-v2/numeric/compare.py',A/'acceptance-v2/numeric/live.cpp',
    S/'review/gate.json',S/'review/matrix/acceptance.csv',S/'numeric/phase-deltas.csv',S/'numeric/summary.json',
    M/'fixed/trials.csv',M/'clean/pressure/trials.csv',M/'fixed/frames.csv.gz',M/'checked/assessment/excluded.csv',A/'tests/final_cases.hpp',
    F/'d6/bullet3/src/BulletDynamics/CMakeFiles/BulletDynamics.dir/flags.make',T/'numeric/compile_commands.json',
    T/'tree/overlay/src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp',
    F/'input/D6/bullet/bullet3-master/src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp']
for p in ('float','double'):
    pins.extend([T/'tree/CMakeFiles'/('extension_'+p+'.dir')/'flags.make',T/'numeric/CMakeFiles'/('live_'+p+'.dir')/'link.txt'])
for f in pins[:4]:
    check=f
    if f in pins[2:4]:
        check=D/(f.parent.name+'-resolved.sha256')
        check.write_text(f.read_text().replace(str(B/'original/install/lib')+'/',str(T/'batch/install/lib')+'/'))
    run(['sha256sum','--quiet','-c',check])
    (D/(f.parent.name+'-'+f.name)).write_bytes(f.read_bytes())
(D/'pinned.sha256').write_text(''.join(sha(p.read_bytes())+'  '+str(p)+'\n' for p in pins))
(D/'flags.txt').write_text('\n'.join(str(f)+'\n'+f.read_text() for f in pins if f.name in ['flags.make','compile_commands.json','link.txt']))
(D/'environment.txt').write_text(platform.platform()+'\n'+run(['c++','--version']).stdout.decode()+run(['lscpu']).stdout.decode()+run(['c++','-O3','-Q','--help=target']).stdout.decode())
(D/'criteria.json').write_text(json.dumps(dict(phase_relative=2e-5,phase_floor=1e-32,position_m=1e-5,rotation_rad=1e-5,velocity_m_s=1e-4,spin_rad_s=1e-4,matrix_impulse=2e-5,dt=1/128,iterations=[4,1],small_frames=32,large_frames=40,warmup=8),indent=2))
N=T/'numeric'
for name,args,f in [('sdk',[],'sdk.csv'),('sdk',['raw'],'sdk.rows'),('direct',[],'source.csv')]:
    a=run([N/name,*args]);(D/f).write_bytes(a.stdout)
    if name=='direct':(D/'source.phase.csv').write_bytes(a.stderr)
for p in ['float','double']:
    for k,suffix in [('live','.csv'),('legacy','.legacy.csv'),('raw','.rows')]:
        args=[N/(k+'_'+p),plug]
        if k=='live':args+=[D/(p+'.phase.csv')]
        a=run(args);(D/(p+suffix)).write_bytes(a.stdout)
a=run(['python3','-B',A/'acceptance-v2/numeric/compare.py',D],1)
(D/'numeric.log').write_bytes(a.stdout+a.stderr)
(D/'numeric.rc').write_text(str(a.returncode)+'\n')
seen=0
for line in (S/'review/numerics.sha256').read_text().splitlines():
    h,n=line.split('  ',1);f=D/Path(n).name
    assert sha(f.read_bytes())==h,n
    seen+=1
assert seen==16
bad=[x for x in read(D/'phase-deltas.csv') if x['inside']=='0']
assert len(bad)==53 and all(x['precision']=='double' for x in bad)
table(D/'outside53.csv',bad)
print('16 numeric files identical. Strict failure reproduced',flush=True)
apps=T/'pack1 new location/clients'
routes=[]
for profile in ['tree','public2']:
 for p in ['float','double']:
  for i,label in enumerate(('1','2','3A','3B'),1):
    for mode in ([1,2,3] if i in (1,3) else [1]):
        cmd=[apps/profile/('routes_'+p),apps.parent/'sdk'/profile/'install/lib/libD6Build.so.2',str(i),str(mode),'1']
        z=run(cmd).stdout.decode().split(',')
        assert float(z[7])>0 and int(z[10])==(6 if i>=3 else 0)
        routes.append(dict(profile=profile,precision=p,route=label,policy=mode,signature=','.join(z[:11])))
table(D/'routes.csv',routes)
files=read(M/'fixed/trials.csv')
lookup={(int(x['case']),x['engine']):x for x in files if x['trial']=='1'}
pressure={(int(x['joints']),x['engine']):x for x in read(M/'clean/pressure/trials.csv')}
modes=['plain','observe','warm','restart']
expected={}
with gzip.open(M/'fixed/frames.csv.gz','rt') as f:
    for row in csv.reader(f):
        if row[0]=='1' and row[2] in ['direct','new_float','new_double']:
            expected.setdefault((int(row[1]),row[2]),[]).append(row[6:])
exec('def errors'+(P/'fixed/run.py').read_text().split('def errors',1)[1].split('return [pos,rot,vel,spin,imp,first]',1)[0]+'return [pos,rot,vel,spin,imp,first]')
rows=[]
for case in range(98):
    ctrl=case>=96
    box=B/('pressure/bin' if ctrl else 'fixed')
    samples=1 if ctrl else 5
    cell=lookup[case,'direct'] if not ctrl else dict(joints=[1,256][case-96],topology='chain',preprocessing='legacy',scaled='0',mode='warm')
    n=int(cell['joints'])
    for eng in ['direct','new_float','new_double']:
        e=eng.split('_')[-1]
        old=pressure[n,eng] if ctrl else lookup[case,eng]
        dst=U/'single.bin'
        cmd=[box/'new'/('matrix_'+e),'0','-' if eng=='direct' else (box/'new.provider').read_text().strip(),'-',str(n),
          str(int(cell['topology']=='chain')),str(int(cell['preprocessing']=='improved-slerp')),cell['scaled'],str(modes.index(cell['mode'])),str(samples),dst]
        a=run(cmd)
        raw=dst.read_bytes()
        entries=[row[3:] for row in list(csv.reader(io.StringIO(a.stdout.decode())))[1:]]
        assert len(entries)==40*samples and sha(raw)==old['trace_sha'],(eng,case,'trajectory')
        if not ctrl:assert expected[case,eng]==entries,(eng,case,'frame')
        if e=='direct':ref=raw;seeds=[v[:4] for v in entries]
        assert seeds==[v[:4] for v in entries]
        values=errors(ref,raw,n)
        for f,v in zip(['dx','dangle','dv','domega','dimpulse','first_off'],values):
            assert float(old[f])==v,(case,eng,f,old[f],v)
        rows.append(dict(case=case if not ctrl else 'extra'+str(n),engine=eng,n=n,topology=cell['topology'],scaled=cell['scaled'],
            mode=cell['mode'],prep=cell['preprocessing'],sha=sha(raw),count=len(entries),seed_sha=sha(str(seeds).encode()),**dict(zip('dx dangle dv domega dimpulse first_off'.split(),values))))
    if case%16==0:print(case,flush=True)
table(D/'replay.csv',rows)
failures=[r for r in rows if r['first_off'] and type(r['case'])==int]
assert len(failures)==40 and all(x['engine']=='new_double' and x['dx']>1e-5 for x in failures)
assert [(r['case'],r['engine']) for r in rows if r['first_off'] and type(r['case'])!=int]==[('extra256','new_double')]
table(D/'outside40.csv',failures)
dump(D/'summary-freeze.json',dict(files=seen,small_outside=len(bad),matrix=96,large_outside=len(failures),routes=len(routes),frames=sum(r['count'] for r in rows),sha_matches=len(rows),strict=False))
print('freeze complete')
