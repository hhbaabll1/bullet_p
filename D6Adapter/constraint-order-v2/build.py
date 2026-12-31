"""Rebuild two private world members. Do not change source projects or solver kernels."""
from pathlib import Path
import os,sys,hashlib,difflib,shlex,shutil,subprocess as sp,concurrent.futures,json
assert __debug__
S,W,R,BASE,R3,W4,L=[Path(os.environ[k]) for k in 'S W R BASE R3 W4 L'.split()]
kind=sys.argv[1]
assert kind in ('release','san')
q=W/kind; i=q/'install'; original=W4/kind/'install';out=R/('build-'+kind)
for d in [q,out]:d.mkdir(parents=True,exist_ok=True)
assert q.resolve()==q and not q.is_relative_to(W4)
if not (W/'deps').exists():(W/'deps').symlink_to((BASE/'deps').resolve())
if not i.exists():shutil.copytree(original,i,symlinks=True)
assert i.resolve()==i
(i/'include/d6order').mkdir(exist_ok=True)
shutil.copyfile(S/'order.hpp',i/'include/d6order/scope.hpp')
def sha(x):return hashlib.sha256(x.read_bytes()).hexdigest()
bt=L/kind/'btDiscreteDynamicsWorld.cpp'
tg=BASE/kind/'btPhysXTgsDynamicsWorld.cpp'
assert sha(bt)=='0de8cb6c69b1b1c7a84eea13bd096b8cb4224e62a9a894ab7d77f7fabc973796'
assert sha(tg)=='df0fa560e80926421f304b2dc9c25f3d735966c6dbd494009df753daac2d67f4'
patch=[]
def change(a,b,count=1):
    global t
    assert t.count(a)==count,(a,t.count(a))
    t=t.replace(a,b)
def save(file):
    (q/file.name).write_text(t)
    patch.extend(difflib.unified_diff(file.read_text().splitlines(True),t.splitlines(True),'before/'+file.name,'after/'+file.name))
t=bt.read_text()
inc='#include "btDiscreteDynamicsWorld.h"'
change(inc,inc+'''
#include <d6order/scope.hpp>
d6order::Scope*& d6order::Scope::top() noexcept {
    static thread_local Scope* current=nullptr;
    return current;
}
''')
sel='const int* orderIndex=d6order::Scope::select(this,m_constraints,d6order::Scope::Stage::'
change('m_sortedConstraints.resize(m_constraints.size());',sel+'discrete);\n\tm_sortedConstraints.resize(m_constraints.size());')
change('m_sortedConstraints[i] = m_constraints[i];','m_sortedConstraints[i] = m_constraints[orderIndex ? orderIndex[i] : i];')
a='int numConstraints = int(m_constraints.size());'
change(a,sel+'islands);\n\t\t'+a)
change('\n\t\t\tbtTypedConstraint* constraint = m_constraints[i];',
       '\n\t\t\tbtTypedConstraint* constraint = m_constraints[orderIndex ? orderIndex[i] : i];')
save(bt)
t=tg.read_text()
inc='#include "coupled.inc"'
change(inc,inc+'\n#include <d6order/scope.hpp>')
a='''    for(int i=0;i<m_constraints.size();++i)
    {
        btTypedConstraint* owner=m_constraints[i];'''
change(a,'    '+sel+'''mixed);
    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        btTypedConstraint* owner=m_constraints[i];''',2)
a='''    for(int i=0;i<m_constraints.size();++i)
        if((i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_BULLET)
            bulletConstraints.push_back(m_constraints[i]);'''
change(a,'''    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        if((i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_BULLET)
            bulletConstraints.push_back(m_constraints[i]);
    }''',2)
save(tg)
(out/'overlay.diff').write_text(''.join(patch))
def build(p):
    rel=Path('host/lib')/p/'libBulletDynamics.a'
    old=original/rel;lib=i/rel
    dest=q/p/lib.name;dest.parent.mkdir(exist_ok=True)
    shutil.copyfile(old,dest)
    objs=[]
    for file,proof in ((bt,L),(tg,BASE)):
        obj=dest.parent/(file.name+'.o')
        assert sp.check_output(['ar','p',old,obj.name])==(proof/kind/p/obj.name).read_bytes()
        cmd=shlex.split((R3/('build-'+kind)/(p+'.cmd')).read_text())
        cmd[cmd.index('-o')+1]=str(obj);cmd[cmd.index('-c')+1]=str(q/file.name)
        cmd.insert(1,'-I'+str(i/'include'))
        (out/(p+'-'+file.name+'.cmd')).write_text(shlex.join(cmd)+'\n')
        with (out/(p+'-'+file.name+'.log')).open('w') as f:sp.run(cmd,stdout=f,stderr=sp.STDOUT,check=True)
        objs.append(obj)
    sp.run(['ar','rcs',dest,*objs],check=True)
    def members(f):return sp.check_output(['ar','t',f]).decode().splitlines()
    keys=members(old)
    assert keys==members(dest) and len(keys)==len(set(keys))
    changed=[k for k in keys if sp.check_output(['ar','p',old,k])!=sp.check_output(['ar','p',dest,k])]
    assert sorted(changed)==sorted(k.name for k in objs),changed
    dest.replace(lib)
    return dict(precision=p,changed=changed,objects=len(keys),old=sha(old),new=sha(lib))
with concurrent.futures.ThreadPoolExecutor(2) as pool:
    results=list(pool.map(build,['float','double']))
changes=sorted(str(f.relative_to(i)) for f in i.rglob('*') if f.is_file() and (not (original/f.relative_to(i)).exists() or sha(f)!=sha(original/f.relative_to(i))))
assert changes==['host/lib/double/libBulletDynamics.a','host/lib/float/libBulletDynamics.a','include/d6order/scope.hpp'],changes
(out/'changes.json').write_text(json.dumps(dict(files=changes,archives=results,inputs=[sha(bt),sha(tg)]),indent=2))
print(kind,'verified',changes,flush=True)
