import os,hashlib,subprocess as sp,json,sys,csv,shutil
from pathlib import Path
assert __debug__
L,J,O,A=[Path(os.environ[k]) for k in ('L','J','O','A')]
def digest(b):return hashlib.sha256(b).hexdigest()
def inventory(folder):
    return {str(f.relative_to(folder)):(os.readlink(f) if f.is_symlink() else digest(f.read_bytes())) for f in sorted(folder.rglob('*')) if f.is_file() or f.is_symlink()}
def archive(path):
    # Read archive members in order, including duplicate basenames.
    data=path.read_bytes()
    assert data.startswith(b'!<arch>\n')
    i=8;files=[]
    while i<len(data):
        h=data[i:i+60];size=int(h[48:58])
        n=h[:16].strip()
        assert h[58:]==b'\x60\n'
        if n not in (b'/',b'//',b'/SYM64/'):files.append(digest(data[i+60:i+60+size]))
        i+=60+size+(size%2)
    names=sp.check_output(['ar','t',path],text=True).splitlines()
    assert len(names)==len(files)
    return names,files
report=[]
for mode in ('release','san','trace'):
    base=L/('san' if mode=='san' else 'release')/'install';dest=J/mode/'install'
    a,b=inventory(base),inventory(dest)
    assert set(a)==set(b)
    assert {k for k in a if a[k]!=b[k]}=={f'host/lib/{p}/libBulletDynamics.a' for p in ('float','double')}
    for p in ('float','double'):
        k=f'host/lib/{p}/libBulletDynamics.a'
        old,x=archive(base/k);new,y=archive(dest/k)
        assert old==new
        diff=[n for n,u,v in zip(old,x,y) if u!=v]
        assert sorted(diff)==['btPhysXTgsDynamicsWorld.cpp.o','btSequentialImpulseConstraintSolver.cpp.o']
        sym=sp.check_output(['nm','-C',dest/k],text=True,stderr=sp.DEVNULL)
        assert ('d6hc_trace' in sym)==(mode=='trace')
        assert 'btStepWithSolverHooks(' in sym
        report.append(dict(build=mode,scalar=p,files=len(a),members=len(old),changed=diff,before=a[k],after=b[k]))
for p in ('float','double'):
    assert (O/('trace-api/'+p+'-transition.csv')).read_bytes()==(O/('old-api/'+p+'-transition.csv')).read_bytes()
    for mode in ('release','san'):
        for name in ('edit','rotation','main','transition'):
            assert (O/(mode+'-api')/(p+'-'+name+'.csv')).read_bytes()==(O/'old-api'/(p+'-'+name+'.csv')).read_bytes()
before=A/'results/d6-recovery-step18-20261221-01/accepted'
for mode in ('release','san'):
    files=list((O/('test-'+mode)).glob('*.csv'))
    assert len(files)==40
    delta=[]
    for f in files:
        ref=before/('final-'+mode)/f.name
        if f.read_bytes()!=ref.read_bytes():delta.append(f.name)
    print(mode,'observations',len(files),'byte differences',delta)
    if delta:
        for n in delta:shutil.copyfile(before/('final-'+mode)/n,O/('test-'+mode)/(n+'.reference'))
(O/'archive.json').write_text(json.dumps(report,indent=2)+'\n')
print('archive and client comparisons MATCH')
# Only the SI member may change from installed Step 21.
prev=Path(os.environ['V21'])/'release/install'
now=J/'release/install'
x,y=inventory(prev),inventory(now)
assert set(x)==set(y) and {k for k in x if x[k]!=y[k]}=={f'host/lib/{p}/libBulletDynamics.a' for p in ('float','double')}
delta=[]
for p in ('float','double'):
    k=f'host/lib/{p}/libBulletDynamics.a'
    m,a=archive(prev/k);n,b=archive(now/k)
    assert m==n and [name for name,i,j in zip(m,a,b) if i!=j]==['btSequentialImpulseConstraintSolver.cpp.o']
    sym=sp.check_output(['nm','-C',now/k],text=True,stderr=sp.DEVNULL)
    assert all(s not in sym for s in ('pgsMark','pgsLevel','pgsHits','d6hc_trace'))
    delta.append(dict(precision=p,members=len(m),before=x[k],after=y[k],changed=['btSequentialImpulseConstraintSolver.cpp.o']))
(O/'vs21.json').write_text(json.dumps(delta,indent=2)+'\n')
print('isolated SI archive MATCH')
