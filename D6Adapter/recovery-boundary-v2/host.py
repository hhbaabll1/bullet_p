"""Generate private objects on the step16 SDK, using the frozen toolchain."""
from pathlib import Path
import os,sys,subprocess,shutil,hashlib,shlex,json,difflib,concurrent.futures
assert __debug__
S=Path(__file__).resolve().parent
A=S.parent
T=A/'build/d6-fp64-step13-20261221-01/final'
V=A/'build/d6-contact-step16-20261221-01/release'
W=Path(sys.argv[1]).resolve()
assert W.is_relative_to(A/'build') and W.name in ('release','san') and W.parent.name.startswith('d6-recovery-step18-')
W.mkdir(exist_ok=True)
I=W/'install'
if not I.exists():shutil.copytree(V/'install',I,symlinks=True)
(I/'include/d6lr').mkdir(exist_ok=True)
shutil.copyfile(S/'host.h',I/'include/d6lr/host.h')
def sub(t,x,y):
    assert t.count(x)==1,(x,t.count(x))
    return t.replace(x,y)
commands=json.loads((T/'compile_commands.json').read_text())
oldhost=T/'mapping/base/overlay/v2/src/host.cpp'
world=T/'overlay/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp'
scene=A.parent/'bullet_p/src/BulletDynamics/Dynamics/btPhysXContactScene.cpp'
discrete=scene.with_name('btDiscreteDynamicsWorld.cpp')
island=A.parent/'bullet_p/src/BulletCollision/CollisionDispatch/btSimulationIslandManager.cpp'
diff=[]
def emit(f,t):
    old=V/f.name if f==world else f
    t='#include "attempt.hpp"\n'+t
    (W/f.name).write_text(t)
    diff.extend(difflib.unified_diff(old.read_text().splitlines(True),t.splitlines(True),'before/'+f.name,'after/'+f.name))
    print(f.name,hashlib.sha256(old.read_bytes()).hexdigest(),hashlib.sha256(t.encode()).hexdigest())
t='#include <d6lr/host.h>\n'+oldhost.read_text()
t=sub(t,'    D6LStatsV2 life{};', '    D6LStatsV2 life{};\n    bool whole=false,quarantined=false;')
t=sub(t,'struct LifecycleAccess {','''struct LifecycleAccess {
    static void constraintAt(World& w,int i,btTypedConstraint* q) noexcept {
        w.m_constraints[i]=q;
    }''')
a=t.index('template<class F>D6Status protectedStep(')
b=t.index('D6Status createImpl(',a)
guard,api=(S/'transaction.inc').read_text().split('extern "C" D6Status d6r_protect(')
t=t[:a]+(S/'reorder.inc').read_text()+guard+'\n'+t[b:]
t=sub(t,'extern "C" D6Status d6l_query(', 'extern "C" D6Status d6r_protect('+api+'\nextern "C" D6Status d6l_query(')
t=sub(t,'c.life.active=enable;return D6_OK;', 'if(c.quarantined)return D6_INTERNAL;\n                c.whole=false;c.life.active=enable;return D6_OK;')
t=sub(t,'{ return fn(c,request,dt); }','''{
        if(c.quarantined)return D6_INTERNAL;
        if(c.whole)return recover(c,true,[&]{return fn(c,request,dt);});
        return fn(c,request,dt);
    }''')
emit(oldhost,t)
t=(V/world.name).read_text()
t='thread_local d6lr::Attempt* d6lr::current=nullptr;\n'+t
t=sub(t,'    m_lifecycle.beginSimulation();',(S/'actors.inc').read_text()+'    m_lifecycle.beginSimulation();')
t=sub(t,'    m_lifecycle.beginSimulation();\n    const int result=btDiscreteDynamicsWorld::stepSimulation(dt,maxSubSteps,fixedDt);','''    int result=-1;
    try{
        m_lifecycle.beginSimulation();
        result=btDiscreteDynamicsWorld::stepSimulation(dt,maxSubSteps,fixedDt);
    }catch(...){
        if(!guarded)throw;
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"protected callback failure");
    }''')
emit(world,t)
import re
t=discrete.read_text()
guard='\n\tif(d6lr::current && d6lr::current->world==this)return;'
t,n=re.subn(r'void btDiscreteDynamicsWorld::(?:addRigidBody|addCollisionObject|addAction|removeAction|setConstraintSolver)\([^\n]*\)\n\{',lambda m:m[0]+guard,t)
assert n==6,n
emit(discrete,'#include "btPhysXTgsDynamicsWorld.h"\n'+t)
t=island.read_text()
call='callback->processIsland(&m_islandBodies[0], m_islandBodies.size(), startManifold, numIslandManifolds, islandId);'
t=sub(t,call,'''try { '''+call+''' }
                catch (...) {
                    // Normal cleanup after processIsland is bypassed on rejection.
                    // No body or manifold from this island may enter the retry.
                    m_islandBodies.resize(0);
                    m_islandmanifold.resize(0);
                    throw;
                }''')
emit(island,t)
t=scene.read_text()
t=sub(t,'\tm_scene->m_substep = substep;', (S/'scene.inc').read_text()+'\tm_scene->m_substep = substep;')
emit(scene,t)
(W/'host.patch').write_text(''.join(diff))
def run(cmd):
    print(shlex.join(map(str,cmd)),flush=True)
    subprocess.run(cmd,check=True)
def build(p):
    objects=[]
    for f in (scene,world,discrete,oldhost,island):
        ref=f if f==oldhost else world
        cc,=[shlex.split(x['command']) for x in commands if x['file']==str(ref) and ('-DBT_USE_DOUBLE_PRECISION' in x['command'])==(p=='double')]
        cc=cc[:cc.index('-o')]+['-I'+str(q) for q in [S,A/'special-contact-v2',I/'include',f.parent]]
        cc+=['-std=c++17','-DD6_HOST_BYTES='+('8' if p=='double' else '4'),'-fmax-errors=5']
        if W.name=='san':cc+=['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer']
        d=W/p;d.mkdir(exist_ok=True)
        obj=d/(f.name+'.o')
        key=hashlib.sha256((W/f.name).read_bytes()+(S/'attempt.hpp').read_bytes()+(S/'host.h').read_bytes()+str(cc).encode()).hexdigest()
        if not obj.exists() or not obj.with_suffix('.key').exists() or obj.with_suffix('.key').read_text()!=key:
            run(cc+['-o',obj,'-c',W/f.name])
            obj.with_suffix('.key').write_text(key)
        objects.append(obj)
    collision=I/'host/lib'/p/'libBulletCollision.a'
    shutil.copyfile(W.parent/'deps/build/native-complex-20261215'/p/'src/BulletCollision/libBulletCollision.a',collision)
    for lib,objs in [(I/'host/lib'/p/'libBulletDynamics.a',objects[:3]),(I/'lib'/('libD6BuildHost_'+p+'.a'),objects[3:4]),(collision,objects[4:])]:
        original=subprocess.check_output(['ar','t',lib],text=True).splitlines()
        assert all(original.count(o.name)==1 for o in objs)
        run(['ar','rcs',lib,*objs])
        assert subprocess.check_output(['ar','t',lib],text=True).splitlines()==original
        for obj in objs:assert subprocess.check_output(['ar','p',lib,obj.name])==obj.read_bytes()
with concurrent.futures.ThreadPoolExecutor(2) as pool:list(pool.map(build,['float','double']))
cm=Path('lib/cmake/D6Construction/D6ConstructionConfig.cmake')
(I/cm).write_text(sub((V/'install'/cm).read_text(),'${L}/BulletCollision/libBulletCollision.a','${D6B_HOOK_PREFIX}/lib/${p}/libBulletCollision.a'))
print('HOST PASS')
