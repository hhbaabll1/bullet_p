"""Rebuild just the world object against the pinned independent 22.2 SDK."""
import os,sys,shutil,hashlib,shlex,subprocess as sp,json,difflib,concurrent.futures
from pathlib import Path
assert __debug__
S,W,R,J,BASE,OLD=[Path(os.environ[k]) for k in 'S W R J BASE OLD'.split()]
kind=sys.argv[1]
assert kind in ('release','san')
q=W/kind
out=R/('build-'+kind)
for p in [q,out]:p.mkdir(parents=True,exist_ok=True)
assert q.resolve()==q and W!=BASE and q!=J/kind
if not (W/'deps').exists():(W/'deps').symlink_to(J/'deps')
orig=BASE/kind/'install'
i=q/'install'
if not i.exists():shutil.copytree(orig,i,symlinks=True)
assert i.resolve()==i
(i/'include/d6block').mkdir(exist_ok=True)
shutil.copyfile(S/'solve.hpp',i/'include/d6block/solve.hpp')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
world='btPhysXTgsDynamicsWorld.cpp'
src=J/kind/world
assert sha(src)=='2eff96c930bb86a0f8353cac4b99290f2d6c2febf6718e61df6d043ac2bca51e'
t=src.read_text()
def one(a,b,n=1):
    global t
    assert t.count(a)==n,(a,t.count(a))
    t=t.replace(a,b)
at='#include "BulletDynamics/ConstraintSolver/btInterleavedInternal.h"'
one(at,at+'\n#include "coupled.inc"')
hook='    const int totalIterations=btMax(bulletIterations,tgsIterations);'
one(hook,hook+'\n    auto* coupledStats=d6block::Scope::active(this);',2)
at='    else for(int iteration=0;iteration<totalIterations;++iteration)\n    {'
one(at,at+'''
        if(coupledStats && iteration<bulletIterations && iteration<tgsIterations){
            if(!iteration)++coupledStats->steps;
            if(step.isPositionIteration(iteration))++coupledStats->positionVisits;
            else ++coupledStats->velocityVisits;
        }''',2)
for plain in (True,False):
    call=('bullet.iteratePlain(iteration,collisionBodies,manifolds,bulletConstraints,\n                getSolverInfo(),getDebugDrawer());' if plain else
          'bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());')
    guards='' if plain else '''
                    if(cross && cross->warm)valid=false;
                    if(siRun){
                        if(siRun->scaled)valid=false;
                        for(const auto& r:siRun->si.rows)if(r.custom || r.seeded)valid=false;
                    }
                    if(tgsWatch)for(const auto& r:tgsWatch->batch.rows)if(r.custom || r.seeded)valid=false;'''
    start='!iteration' if plain else '(!iteration || (cross && !cross->single && cross->restart && iteration==cross->positions))'
    one('            '+call,'''            if(coupledStats && '''+start+''' && tgsIterations && rows.size() && m_bulletJointRowCount &&
               !m_nativeFloatArithmetic && !m_bulletContactRowCount && !hasTgsContacts &&
               !manifolds.size() && bullet.scalarRows() && !getSolverInfo().m_solverMode) {
                    d6block::FirstVisit visit;
                    bool valid=true;'''+guards+'''
                    if(valid)visit.prepare(*coupledStats,bullet.jointPool(),rows,bodies,solveOrder,bullet.pool(),iteration!=0);
                    '''+call+'''
            } else '''+call)
(q/world).write_text(t)
(out/'overlay.diff').write_text(''.join(difflib.unified_diff(src.read_text().splitlines(True),t.splitlines(True),'before/'+world,'after/'+world)))
def build(p):
    obj=q/p/(world+'.o')
    obj.parent.mkdir(exist_ok=True)
    cmd=shlex.split((OLD/('build-'+kind)/(p+'-'+obj.name+'.cmd')).read_text())
    cmd[cmd.index('-o')+1]=str(obj)
    cmd[cmd.index('-c')+1]=str(q/world)
    cmd[1:1]=['-I'+str(i/'include'),'-I'+str(S)]
    (out/(p+'.cmd')).write_text(shlex.join(cmd)+'\n')
    with (out/(p+'.log')).open('w') as f:sp.run(cmd,stdout=f,stderr=sp.STDOUT,check=True)
    rel=Path('host/lib')/p/'libBulletDynamics.a'
    old=orig/rel
    lib=i/rel
    dest=obj.parent/lib.name
    shutil.copyfile(old,dest)
    sp.run(['ar','rcs',dest,obj],check=True)
    def members(f):return sp.check_output(['ar','t',f]).decode().splitlines()
    keys=members(old)
    assert keys==members(dest) and len(keys)==len(set(keys))
    changed=[k for k in keys if sp.check_output(['ar','p',old,k])!=sp.check_output(['ar','p',dest,k])]
    assert changed==[obj.name],changed
    dest.replace(lib)
    return dict(precision=p,changed=changed,objects=len(keys),old=sha(old),new=sha(lib))
with concurrent.futures.ThreadPoolExecutor(2) as pool:
    results=list(pool.map(build,['float','double']))
changes=sorted(str(f.relative_to(i)) for f in i.rglob('*') if f.is_file() and (not (orig/f.relative_to(i)).exists() or sha(f)!=sha(orig/f.relative_to(i))))
assert changes==['host/lib/double/libBulletDynamics.a','host/lib/float/libBulletDynamics.a','include/d6block/solve.hpp'],changes
(out/'changes.json').write_text(json.dumps(dict(files=changes,archives=results,world=sha(src)),indent=2))
print(kind,'verified',changes,flush=True)
