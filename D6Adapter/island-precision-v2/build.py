"""Add a double-host D6-only source precision domain to the pinned 22.1 package."""
from pathlib import Path
import os,sys,shlex,subprocess as sp,difflib,json,hashlib,shutil,concurrent.futures
if not __debug__:raise SystemExit('assertions required')
A,S,S1,BASE,R1,J,W,R=[Path(os.environ[k]) for k in ('A','S','S1','BASE','R1','J','W','R')]
kind=sys.argv[1]
assert kind in ('release','san')
base=BASE/kind
obj=W/kind
report=R/('build-'+kind)
override=obj/'override'
I=obj/'install'
for d in [obj,report,override]:d.mkdir(parents=True,exist_ok=True)
if not I.exists():shutil.copytree(base/'install',I,symlinks=True)
assert I.resolve()==I and I.is_relative_to(W) and W.resolve()==W
if not (W/'deps').exists():(W/'deps').symlink_to(J/'deps')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def one(s,a,b):
    assert s.count(a)==1,(a,s.count(a))
    return s.replace(a,b)
diff=[]
def save(rel,x):
    p=base/rel
    dest=obj/rel
    dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text(x)
    diff.extend(difflib.unified_diff(p.read_text().splitlines(True),x.splitlines(True),'before/'+rel,'after/'+rel))
pins=json.loads((R1/'accepted'/('build-'+kind)/'changes.json').read_text())
old=base/'install/lib/libD6BuildHost_double.a'
assert sha(old)==pins['candidate']
for part in ['v1/src','v2/src']:
    if not (obj/part).exists():shutil.copytree(base/part,obj/part)
zh='install/include/d6z/host.h'
z=one((base/zh).read_text(),'D6Z_RHS32=3 };','''D6Z_RHS32=3, D6Z_ISLAND32=4 };
/* D6-only two-phase island on a double host. Explicit D6J_SOURCE32 only.
   Reproduce the source inertia, response and full COM integration on active
   D6 endpoints. Unrelated bodies stay at host width. No native constraints,
   interleaving, contacts or CCD. Absolute positions use the source grid. */''')
save(zh,z)
(override/'d6x').mkdir(exist_ok=True)
shutil.copyfile(I/'include/d6x/host.hpp',override/'d6x/host.hpp')
(override/'d6z').mkdir(exist_ok=True)
shutil.copyfile(obj/zh,override/'d6z/host.h')
host='v2/src/host.cpp'
h=(base/host).read_text()
h=one(h,'if(spatial==D6Z_RHS32){','if(spatial==D6Z_RHS32 || spatial==D6Z_ISLAND32){')
h=one(h,'if(mode!=D6Z_RHS32','if(mode!=D6Z_ISLAND32 && mode!=D6Z_RHS32')
h=one(h,'(mode==D6Z_GRID32 &&','((mode==D6Z_GRID32 || mode==D6Z_ISLAND32) &&')
h=one(h,'if(s.jPolicy!=D6J_SOURCE32)return D6_UNSUPPORTED;', '''if(s.jPolicy!=D6J_SOURCE32)return D6_UNSUPPORTED;
                        if(spatial==D6Z_ISLAND32)for(const auto& e:s.ends)
                            if(e.body && e.body->getCcdMotionThreshold()!=0)return D6_UNSUPPORTED;''')
save(host,h)
state='v1/src/state.hpp'
a=one((base/state).read_text(),'call && call->spatial==D6Z_RHS32 &&','call && (call->spatial==D6Z_RHS32 || call->spatial==D6Z_ISLAND32) &&')
save(state,a)
advanced='v1/src/advanced.cpp'
a=one((base/advanced).read_text(),'#include "state.hpp"','#include "state.hpp"\n#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>\n#include "island.hpp"')
a=one(a,'bool assemble(const Endpoint* e,D6MetricV1& m)', 'bool assemble(const Endpoint* e,D6MetricV1& m,bool island)')
a=one(a,'    if (!assemble(ends,metric))', '''    auto* driver=btTwo::get(world);
    if (!assemble(ends,metric,simulation && driver && driver->spatial==D6Z_ISLAND32))''')
a=one(a,'    auto* driver=btTwo::get(world);\n    const bool local=', '    const bool local=')
a=one(a,'        const auto& r=b->getCenterOfMassTransform().getBasis();','''        if(island){
            m.inverse_mass[i]=island32::narrow(b->getInvMass());
            m.local[i]=pack(d);
            island32::metric(*b,m,i);
            continue;
        }
        const auto& r=b->getCenterOfMassTransform().getBasis();''')
save(advanced,a)
world='v1/src/world.cpp'
v=one((base/world).read_text(),'#include <BulletDynamics/ConstraintSolver/btSolverBody.h>','#include <BulletDynamics/ConstraintSolver/btSolverBody.h>\n#include "island.hpp"')
v=one(v,'        const btVector3 inertiaA=ra.getInvInertiaTensorWorld()*aa;', '''        const auto* step=btTwo::get(s.world);
        const bool island=step && step->spatial==D6Z_ISLAND32;
        btVector3 inertiaA,inertiaB;
        btScalar response;
        float base32=0;
        if(island){
            if(s.response64)return reject();
            response=island32::prepare(ra,rb,row,scale,scaled,plan.metric,base32);
        }else{
        inertiaA=ra.getInvInertiaTensorWorld()*aa;''')
v=one(v,'        const btVector3 inertiaB=rb.getInvInertiaTensorWorld()*ab;', '        inertiaB=rb.getInvInertiaTensorWorld()*ab;')
v=one(v,'btScalar response=s.response64 ?', 'response=s.response64 ?')
v=one(v,'        float r=0;\n        d6e::Metric metric;', '        }\n        float r=0;\n        d6e::Metric metric;')
start=v.index('        const auto unscaled=[&]()')
end=v.index('        response=s.response64 ?',start)
block=v[start:end]
v=v[:start]+v[end:]
v=one(v,'        float base32=0;',block+'        float base32=0;')
v=one(v,'const btScalar native=unscaled();','const btScalar native=island?btScalar(base32):unscaled();')
save(world,v)
(report/'adapter.patch').write_text(''.join(diff))
def compile1(ref):
    cmd=shlex.split((R1/'accepted'/('build-'+kind)/(ref+'.cmd')).read_text())
    cmd=[v.replace(str(base),str(obj)) for v in cmd]
    cmd.insert(1,'-I'+str(S))
    assert cmd[-1].startswith(str(obj))
    (report/(ref+'.cmd')).write_text(shlex.join(cmd)+'\n')
    sp.run(cmd,check=True)
    return obj/(ref+'.o')
with concurrent.futures.ThreadPoolExecutor(3) as pool:objs=list(pool.map(compile1,['host.cpp','world.cpp','advanced.cpp','joint.cpp','checkpoint.cpp','lifecycle.cpp']))
lib=I/'lib/libD6BuildHost_double.a'
tmp=obj/'candidate.a'
shutil.copyfile(old,tmp)
sp.run(['ar','rcs',tmp,*objs],check=True)
def members(p):return sp.check_output(['ar','t',p],text=True).splitlines()
assert members(tmp)==members(old)
changes=[k for k in members(old) if sp.check_output(['ar','p',old,k])!=sp.check_output(['ar','p',tmp,k])]
assert {'host.cpp.o','world.cpp.o','advanced.cpp.o'}.issubset(changes)
tmp.replace(lib)
modified=sorted(p.relative_to(I).as_posix() for p in I.rglob('*') if p.is_file() and sha(p)!=sha(base/'install'/p.relative_to(I)))
assert modified==['include/d6z/host.h','lib/libD6BuildHost_double.a'],modified
(report/'changes.json').write_text(json.dumps(dict(objects=changes,files=modified,original=sha(old),candidate=sha(lib)),indent=2))
print('Built',kind,modified,flush=True)
