"""Rebuild five private translation units. No published class changes."""
from pathlib import Path
import shlex,subprocess,json,shutil,sys,hashlib,concurrent.futures
S=Path(__file__).resolve().parent
A=S.parent
Q=A/'build/d6-fp64-step13-20261221-01'
B=A.parent/'bullet_p/src/BulletDynamics'
T=Q/'final'
if not __debug__:raise RuntimeError('requires assertions')
W=Path(sys.argv[1]).resolve()
assert W.is_relative_to(A/'build') and W!=Q
san='--sanitize' in sys.argv
I=W/'install'
W.mkdir(exist_ok=True)
original=Q/'release/sdk/tree/install'
shutil.copytree(original,I,symlinks=True)
(I/'include/d6s').mkdir(exist_ok=True)
shutil.copy2(S/'host.h',I/'include/d6s/host.h')
def sub(t,x,y):
    assert t.count(x)==1,(x,t.count(x))
    return t.replace(x,y)
def emit(f,t):
    name=W/f.name
    name.write_text('// D6Adapter special-contact-v2 private derivative\n#include "special.hpp"\n'+t)
    print(f.name,hashlib.sha256(f.read_bytes()).hexdigest(),hashlib.sha256(name.read_bytes()).hexdigest())
world=T/'overlay/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp'
t=world.read_text()
t=sub(t,'    auto& cpu=m_contactRouting.m_cpu;',"""    auto& cpu=m_contactRouting.m_cpu;
    if(auto* call=d6s::active){
        if(call->world && call->world!=this)d6s::reject(D6S_ROUTE);
        call->world=this;
        ++call->info.substeps;
        call->blocks.clear();
        call->gyroCap=getSolverInfo().m_maxGyroscopicForce;
    }""")
t=sub(t,'if (body->getPhysXRuntime().enabled()) continue;',"""if (body->getPhysXRuntime().enabled()) continue;
        btVector3 gyroBase=state.initialAngular;
        if(d6s::enabled(D6S_GYRO))
            gyroBase+=d6s::active->gyro(*body,dt,siInfo.m_maxGyroscopicForce);""")
t=sub(t,'prepareNativeVelocity(state.initialAngular *','prepareNativeVelocity(gyroBase *')
t=sub(t,'angular=(state.initialAngular+','angular=(gyroBase+')
emit(world,t)
cpu=B/'Dynamics/btPhysXCpuScene.cpp'
x='btVector3 v=b.getLinearVelocity(), w=b.getAngularVelocity();'
emit(cpu,sub(cpu.read_text(),x,x+"""
        if(d6s::enabled(D6S_GYRO))
            w+=d6s::active->gyro(b,m_dt,d6s::active->gyroCap);"""))
runtime=B/'Dynamics/btPhysXSceneRuntime.cpp'
t=runtime.read_text()
t=sub(t,'btVector3 angular = b.getAngularVelocity() + load.angularDelta(dt)',"""btVector3 baseAngular=b.getAngularVelocity();
        if(d6s::enabled(D6S_GYRO))
            baseAngular+=d6s::active->gyro(b,dt,m_world.getSolverInfo().m_maxGyroscopicForce);
        btVector3 angular = baseAngular + load.angularDelta(dt)""")
t=sub(t,'angular=b.getAngularVelocity();','angular=baseAngular;')
emit(runtime,t)
routing=B/'Dynamics/btPhysXContactRouting.cpp'
t=routing.read_text()
t=sub(t,'if (!sceneFrame && !supportedManifold(manifold))\n\t\t{',
    'if (!sceneFrame && !supportedManifold(manifold))\n\t\t{\n            if(d6s::active)d6s::reject(D6S_ENDPOINT);')
t=sub(t,'if (sceneFrame ? usesScenePatchFriction(manifold) : settings.m_enablePatchFriction)',"""const bool patch=sceneFrame ? usesScenePatchFriction(manifold) : settings.m_enablePatchFriction;
                if(auto* call=d6s::active){
                    bool moving=false;
                    for(int p=0;p<frame.m_input.m_points.size();++p)
                        moving|=!frame.m_input.m_points[p].m_targetVelocity.isZero();
                    for(int p=0;p<manifold.getNumContacts();++p){
                        const auto& pt=manifold.getContactPoint(p);
                        moving|=pt.m_contactMotion1!=0 || pt.m_contactMotion2!=0;
                    }
                    call->bind(&block.m_solver,a,b,patch,moving);
                }
                if (patch)""")
t=sub(t,'sameShapes ? &previous->m_cache','sameShapes && !d6s::enabled(D6S_COLD) ? &previous->m_cache')
t=sub(t,'if (!sceneFrame) bulletManifolds.push_back(&manifold);','if(d6s::active)d6s::reject(D6S_ROUTE);\n            if (!sceneFrame) bulletManifolds.push_back(&manifold);')
emit(routing,t)
hard=B/'ConstraintSolver/btPhysXHardContactTgs.cpp'
t=hard.read_text()
t=sub(t,'next.m_extended = a.m_articulation || b.m_articulation;',"""next.m_extended = a.m_articulation || b.m_articulation;
    auto* d6pair=d6s::active?d6s::active->find(this):nullptr;
    if(d6pair && next.m_extended)d6s::reject(D6S_ENDPOINT);""")
t=sub(t,'const btVector3 axes[] = {t0, normal.cross(t0).normalized()};',"""btVector3 axes[] = {t0, normal.cross(t0).normalized()};
                if(d6pair && d6pair->slide)d6pair->tangents(axes,normal);""")
t=sub(t,'point, targetPoint, normalLengthSquared);','point, targetPoint, d6pair && d6pair->slide ? btScalar(-1) : normalLengthSquared);')
t=sub(t,'axis, crossA, crossB, normalLengthSquared, true);','axis, crossA, crossB, normalLengthSquared<0 ? axis.length2() : normalLengthSquared, true);')
t=sub(t,'next.m_patches.push_back(patch);',(S/'prepare.inc').read_text()+'        next.m_patches.push_back(patch);')
x='const btSpatialMotionVector velocities[] = {btSpatialMotionVector(angular[0], linear[0]), btSpatialMotionVector(angular[1], linear[1])};'
t=sub(t,x,(S/'solve.inc').read_text()+'    '+x)
emit(hard,t)
commands=json.loads((T/'compile_commands.json').read_text())
def run(cmd):
    print(shlex.join(map(str,cmd)),flush=True)
    subprocess.run(cmd,check=True)
def build(p):
    cc,=[shlex.split(x['command']) for x in commands if x['file']==str(world) and ('-DBT_USE_DOUBLE_PRECISION' in x['command'])==(p=='double')]
    cc=cc[:cc.index('-o')]+['-I'+str(S),'-I'+str(I/'include'),'-DD6_HOST_BYTES='+('8' if p=='double' else '4')]
    if san:cc+=['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer']
    d=W/p;d.mkdir(exist_ok=True)
    lib=I/'host/lib'/p/'libBulletDynamics.a'
    originals=subprocess.check_output(['ar','t',lib],text=True).splitlines()
    objs=[]
    for f in [S/'special.cpp',W/hard.name,W/routing.name,W/world.name,W/cpu.name,W/runtime.name]:
        obj=d/(f.name+'.o')
        assert originals.count(obj.name)==(0 if f.parent==S else 1)
        run(cc+['-o',obj,'-c',f])
        objs.append(obj)
    run(['ar','rcs',lib,*objs])
    current=subprocess.check_output(['ar','t',lib],text=True).splitlines()
    for obj in objs:
        assert current.count(obj.name)==1 and subprocess.check_output(['ar','p',lib,obj.name])==obj.read_bytes()
    assert sorted(current)==sorted(originals+['special.cpp.o'])
    for path in ['lib/libD6BuildHost_'+p+'.a','lib/libD6Build.so.2.0.0']:
        assert (original/path).read_bytes()==(I/path).read_bytes()
with concurrent.futures.ThreadPoolExecutor(2) as pool:list(pool.map(build,['float','double']))
print('OVERLAY PASS')
