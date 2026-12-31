"""Extend the pinned Step 12 build copies. Keep original repositories read-only."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'mode-one.patch').is_file() and not (w/'interleaved.patch').exists()
diff=[]
def sub(s,k,v,n=1):
    if s.count(k)!=n:raise ValueError('anchor: '+k+' count='+str(s.count(k)))
    return s.replace(k,v)
def edit(f,fn):
    old=f.read_text()
    new=fn(old)
    if old==new:raise ValueError(str(f))
    name=f.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(new)
def insert(s,k,text):return sub(s,k,text+k)
def between(s,a,b):
    i=s.index(a)
    return s[i:s.index(b,i)]
def part(name):return (src/(name+'.inc')).read_text()
edit(inc/'btBackendPreparation.h',lambda s:sub(s,'    bool native=false,contacts=false;', '''    bool interleaved=false,single=false;
    bool native=false,contacts=false;'''))
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
def api(s):
    s='#include <d6i/host.h>\n'+s
    s=sub(s,'    if(!o.position_iterations || !o.velocity_iterations ||','''    const bool cross=o.flags&D6T_INTERLEAVED;
    if(cross && (!(o.flags&D6T_NATIVE) || (o.flags&D6T_CONTACTS) ||
       (!o.position_iterations && (o.flags&D6T_RESTART))))return D6_UNSUPPORTED;
    if((!cross && !o.position_iterations) || !o.velocity_iterations ||''')
    s=sub(s,'o.flags&~63u','o.flags&~127u')
    s=insert(s,'        plan.native=o.flags&D6T_NATIVE;', '''        plan.interleaved=cross;
        plan.single=cross && !o.position_iterations;
''')
    s=insert(s,'            const btVector3 one(1,1,1),zero(0,0,0);\n            for(int i=0;i<world.getNumConstraints();++i){','''            bool external=false,tgs=false;
            if(cross && (info.m_splitImpulse || (info.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER))))return false;
''')
    s=sub(s,'''                if(world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET)return false;
                if(plan.owners.count(a)){''','''                if(cross && a->getOverrideNumSolverIterations()>0)return false;
                if(world.getConstraintBackend(a)==BT_CONSTRAINT_BACKEND_PHYSX_TGS){
                    if(!cross || plan.owners.count(a) || dynamic_cast<btBackendPreparation*>(a))return false;
                    tgs=true;
                }else if(world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET)return false;
                else if(plan.owners.count(a)){
                    external=true;''')
    s=sub(s,'            return true;\n        };\n        if(!plan.preflight())','            return !cross || (external && tgs);\n        };\n        if(!plan.preflight())')
    return s
edit(o/'v2/src/host.cpp',api)
edit(o/'v1/src/advanced.cpp',lambda s:sub(s,'const auto* keys=(!tgs && !e.mixed)?btTwo::nativePeers():nullptr;',
    'const auto* keys=!tgs?btTwo::nativePeers():nullptr;'))
def binding(s):
    # A single SI sweep family uses position RHS throughout; expose its one
    # impulse in velocity fields, as in the existing single-stage cache.
    k='            if(it==call.history.end() || p.positionCount!=call.positions || p.velocityCount!=call.velocities ||'
    s=sub(s,k,'''            const auto finalTotal=call.single?p.positionImpulse:p.velocityImpulse;
            if(it==call.history.end() || p.positionCount!=(call.single?call.velocities:call.positions) ||
               p.velocityCount!=(call.single?0:call.velocities) ||''')
    s=sub(s,'p.program.failed || !std::isfinite(p.velocityImpulse)','p.program.failed || !std::isfinite(finalTotal)')
    s=sub(s,'''            t.rows[i]={pair.position,p.positionImpulse,pair.velocity,p.velocityImpulse,
                       p.lastPositionRhs,p.lastVelocityRhs,p.lower,p.upper};
            totals[i]=detail::narrow(p.velocityImpulse);''','''            if(call.single)
                t.rows[i]={0,0,pair.velocity,finalTotal,0,p.lastPositionRhs,p.lower,p.upper};
            else
                t.rows[i]={pair.position,p.positionImpulse,pair.velocity,finalTotal,
                           p.lastPositionRhs,p.lastVelocityRhs,p.lower,p.upper};
            totals[i]=detail::narrow(finalTotal);''')
    return sub(s,'const auto impulse=p.velocityImpulse;', 'const auto impulse=finalTotal;')
edit(o/'v1/src/world.cpp',binding)
# Factor the validated native/D6 row discovery, target switch and cache
# response into functions shared by the two regular and interleaved SI paths.
def solver(s):
    group=between(s,'static thread_local const btTwo::Peers* pending=', '\n}\n#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>')
    declarations=group.replace('static thread_local const btTwo::Peers* pending=nullptr;', 'extern thread_local const btTwo::Peers* pending;').replace('static thread_local btTwo::Session* group=nullptr;', 'extern thread_local btTwo::Session* group;')
    s=sub(s,group,'''thread_local const btTwo::Peers* pending=nullptr;
thread_local btTwo::Session* group=nullptr;''')
    s=sub(s,'#include "btModeOneTargets.h"','#include "btModeOneTargets.h"\n#include "btInterleavedInternal.h"')
    s=sub(s,'p.single=false;p.positions=call->positions;', 'p.single=call->single;p.positions=call->positions;')
    active=between(s,'            std::vector<btPrepared1D*> active;','            btContactSolverInfo phase=infoGlobal;')
    rhs=between(s,'            // Conclude each row before the very first velocity observation.', '            if(plan->normalVelocity.size()')
    warm=between(s,'                    // These totals were validated in the first phase.', '\n                }\n            }\n            for(int i=0;i<pool.size();++i)\n                if(active[i])plan->history')
    key='const bool scalar=getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();'
    s=sub(s,active,'            auto active=btModeOne::bindRows(plan,run,pool,infoGlobal);\n')
    s=sub(s,rhs,'            btModeOne::conclude(pool,active);\n')
    s=sub(s,warm,'                    '+key+'\n                    btModeOne::velocitySeeds(plan,pool,bodiesPool,active,scalar);')
    intro='''#pragma once
#include "btBackendPreparation.h"
#include "btSolverHooksInternal.h"
#include "btSolverBody.h"
#include "btSolverConstraint.h"
#include "btTypedConstraint.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
namespace btModeOne {
'''+declarations+'''
typedef std::vector<btPrepared1D*> Slots;
typedef btAlignedObjectArray<btSolverConstraint> Rows;
typedef btAlignedObjectArray<btSolverBody> Bodies;
Slots bindRows(btTwo::Session*,btHook::Run*,Rows&,const btContactSolverInfo&);
void conclude(Rows&,const Slots&);
void velocitySeeds(btTwo::Session*,Rows&,Bodies&,const Slots&,bool);
void replayNative(Rows&,Bodies&,const Slots&,bool);
}
'''
    (inc/'btInterleavedInternal.h').write_text(intro)
    return s+'''
namespace btModeOne {
Slots bindRows(btTwo::Session* plan,btHook::Run* run,Rows& pool,const btContactSolverInfo& infoGlobal){
'''+active+'''
    if(plan->single)for(auto* p:active)if(p){
        auto& h=plan->history.at(p);
        h.velocity=h.position;h.velocityApplied=h.positionApplied;
        h.position=0;h.positionApplied=false;
    }
    return active;
}
void conclude(Rows& pool,const Slots& active){
'''+rhs+'''
}
void velocitySeeds(btTwo::Session* plan,Rows& pool,Bodies& bodiesPool,const Slots& active,bool scalar){
'''+sub(warm,key,'')+'''
}
void replayNative(Rows& pool,Bodies& bodies,const Slots& active,bool scalar){
    // Native joints were prepared once, with an invariant response in SI.
    // Rebuild J^T lambda in the scratch pool, leaving their lambda intact.
    for(int i=0;i<pool.size();++i){
        auto& r=pool[i];
        if(active[i]){r.m_appliedImpulse=0;continue;}
        const btScalar value=r.m_appliedImpulse;
        btHook::siValidate(r,value);
        if(value!=0)btHook::siApplyPair(r,bodies[r.m_solverBodyIdA],bodies[r.m_solverBodyIdB],value,scalar);
    }
}
}
'''
edit(inc/'btSequentialImpulseConstraintSolver.cpp',solver)
def dynamics(s):
    s=insert(s,'class btPhysXTgsBulletSolver : public btSequentialImpulseConstraintSolver',
        '#include "BulletDynamics/ConstraintSolver/btInterleavedInternal.h"\n')
    s=insert(s,'    int jointRowCount() const', '''    btModeOne::Rows& jointPool(){return m_tmpSolverNonContactConstraintPool;}
    btModeOne::Slots slots;
    bool scalarRows(){return getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();}
''')
    s=sub(s,'m_preparedSweeps.begin(iteration,true,m_tgsStep.isPositionIteration(iteration));',
'''m_preparedSweeps.begin(iteration,true,(btModeOne::group && btModeOne::group->single) ||
            m_tgsStep.isPositionIteration(iteration));''')
    s=insert(s,'    NativeBodyState native;','''    struct Retained {
        btVector3 linear{0,0,0},angular{0,0,0};
        physx::PxVec3 nativeV{0.f},nativeW{0.f};
    };
    Retained* retained=nullptr;
''')
    s=insert(s,'    s.body->setLinearVelocity(s.body->getLinearVelocity()+', '''    if(s.retained){
        s.retained->linear+=(lin*s.linearMask)*(impulse*s.body->getInvMass()*linearScale);
        s.retained->angular+=(s.inverseInertia*ang)*(impulse*angularScale);
    }
''')
    for a,b in [('a','A'),('b','B')]:
        k='        V3StoreU(V3ScaleAdd(projectedLinear'+b+', FMul(impulse, mass'+b+'),'
        s=insert(s,k,'''        if(@a@.retained){
            auto& t=*@a@.retained;
            V3StoreU(V3ScaleAdd(projectedLinear@b@,FMul(impulse,mass@b@),V3LoadU(t.nativeV)),t.nativeV);
            V3StoreU(V3ScaleAdd(angular@b@,FMul(impulse,scale@b@),V3LoadU(t.nativeW)),t.nativeW);
        }
'''.replace('@a@',a).replace('@b@',b))
    s=insert(s,'physx::PxVec3 prepareNativeVelocity(',part('boundary'))
    s=sub(s,'    if(btTwo::get(this)) {\n        if(cpu.enabled()', '''    auto* cross=btTwo::get(this);
    if(cross && !cross->interleaved)cross=nullptr;
    if(cross && (cpu.enabled() || !hasTgsJoints || m_contactRouting.hasRequests()))
        btHook::fail("interleaved phases require ordinary rigid TGS joints without contact routing");
    if(!cross && btTwo::get(this)) {
        if(cpu.enabled()''')
    s=insert(s,'    btConstraintValueArray<btPhysXTgsJointRows> inputs;', '''    if(cross && !cross->preflight())btHook::fail("changed interleaved topology");
''')
    s=insert(s,'    if (!cpu.enabled()) wakeIslands();', '''    btAlignedObjectArray<BodyState::Retained> retained;
    if(cross){
        if(!btHook::forWorld(this) || !cross->preflight() || cpu.enabled() ||
           m_contactRouting.hasRequests() || !rows.size() ||
           (!cross->single && (step.m_positions!=cross->positions || step.m_iterations<=step.m_positions)))
            btHook::fail("effective phase budget or interleaved policy mismatch");
        for(int i=0;i<getDispatcher()->getNumManifolds();++i){
            auto* m=getDispatcher()->getManifoldByIndexInternal(i);
            if(m->getNumContacts() && getDispatcher()->needsResponse(m->getBody0(),m->getBody1()))
                btHook::fail("interleaved contact retraction not qualified");
        }
        if(cross->restart){
            retained.resize(bodies.size());
            for(int j=0;j<bodies.size();++j)if(bodies[j].tgsOwned)bodies[j].retained=&retained[j];
        }
    }
''')
    # Do not modify the original solver policy or the TGS integration budget.
    # Save and restore external forces even when setup or allocation rejects.
    k='    // TGS-owned bodies use PhysX-style unconstrained velocity preparation.'
    s=insert(s,k,'''    btContactSolverInfo localSI;
    if(cross){
        localSI=getSolverInfo();
        localSI.m_numIterations=cross->positions+cross->velocities;
        localSI.m_timeStep=dt;
        localSI.m_leastSquaresResidualThreshold=-1;
    }
    const auto& siInfo=cross?localSI:getSolverInfo();
    struct LoadGuard {
        btAlignedObjectArray<BodyState>& states;
        explicit LoadGuard(btAlignedObjectArray<BodyState>& s):states(s){}
        void restore(){
            for(int i=0;i<states.size();++i){
                auto& s=states[i];
                if(!s.loadsHeld)continue;
                s.body->setFlags(s.savedFlags);
                s.body->applyCentralForce(s.savedForce);s.body->applyTorque(s.savedTorque);
                s.loadsHeld=false;
            }
        }
        ~LoadGuard(){restore();}
    } loads(bodies);
''')
    s=sub(s,'    int savedFlags;', '    bool loadsHeld=false;\n    int savedFlags;')
    s=sub(s,'        body->clearForces();\n        body->setFlags(state.savedFlags', '        body->clearForces();state.loadsHeld=true;\n        body->setFlags(state.savedFlags')
    k='    bullet.begin(collisionBodies,manifolds,bulletConstraints,getSolverInfo(),getDebugDrawer());'
    old=between(s,k,'    // All shared forces and gyro flags are restored')
    s=sub(s,old,'''    btModeOne::Island shared(cross,bulletConstraints.size()?&bulletConstraints[0]:nullptr,bulletConstraints.size());
    if(cross && btModeOne::group!=cross)btHook::fail("no enabled D6 in interleaved group");
    bullet.begin(collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());
    m_bulletJointRowCount=bullet.jointRowCount();
    m_bulletContactRowCount=bullet.contactRowCount();
    loads.restore();
''')
    s=sub(s,'    if (siRun) bullet.notifyPrepared(getSolverInfo());', '''    if(siRun){
        if(cross && (m_bulletContactRowCount || (siRun->scaled && (cross->restart || cross->warm) &&
            !(cross->warm && cross->allowScaled))))btHook::fail("unsupported interleaved response policy");
        btModeOne::Neighbours scope(bulletConstraints.size()?&bulletConstraints[0]:nullptr,
            bulletConstraints.size(),manifolds.size()?&manifolds[0]:nullptr,manifolds.size());
        scope.keys.push_back(uintptr_t(step.m_positions));
        scope.keys.push_back(uintptr_t(step.m_iterations));
        scope.keys.push_back(uintptr_t(m_nativeFloatArithmetic));
        for(int i=0;i<owners.size();++i){
            scope.keys.push_back(reinterpret_cast<uintptr_t>(owners[i]));
            scope.keys.push_back(reinterpret_cast<uintptr_t>(&owners[i]->getRigidBodyA()));
            scope.keys.push_back(reinterpret_cast<uintptr_t>(&owners[i]->getRigidBodyB()));
            scope.keys.push_back(uintptr_t(inputs[i].m_rows.size()));
        }
        bullet.notifyPrepared(siInfo);
        if(cross)bullet.slots=btModeOne::bindRows(cross,siRun,bullet.jointPool(),siInfo);
    }''')
    s=sub(s,'const int bulletIterations=bullet.iterationCount(getSolverInfo());','const int bulletIterations=bullet.iterationCount(siInfo);')
    s=sub(s,'''            if (siRun) siRun->siPhase=step.isPositionIteration(iteration)?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
            bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,
                getSolverInfo(),getDebugDrawer());''','''            if(cross && !cross->single && iteration==cross->positions)
                enterVelocity(*cross,bullet,bodies,m_nativeFloatArithmetic);
            if(siRun)siRun->siPhase=(cross && cross->single)?BT_HOOK_SINGLE:
                (step.isPositionIteration(iteration)?BT_HOOK_POSITION:BT_HOOK_VELOCITY);
            bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());''')
    s=sub(s,'                if (exchangeVelocities) bullet.importVelocitiesAndTransforms();\n            }\n        }\n    }',
    '''                if (exchangeVelocities) bullet.importVelocitiesAndTransforms();
                if(cross && iteration+1==step.m_positions){
                    for(int i=0;i<bodies.size();++i)if(isDynamic(bodies[i]) && bodies[i].body->isActive()){
                        auto* b=bodies[i].body;
                        auto& m=cross->motion[b];
                        m.linear=b->getLinearVelocity();m.angular=b->getAngularVelocity();
                        m.integrated=true;
                    }
                }
            }
        }
    }''')
    s=sub(s,'    bullet.finish(collisionBodies,getSolverInfo());', '''    if(cross)for(auto& f:cross->stage)f(false);
    bullet.finish(collisionBodies,siInfo);''')
    s=sub(s,'    updateAabbs();\n    updateActions(dt);','''    if(cross)for(auto& kv:cross->motion){
        kv.second.finalLinear=kv.first->getLinearVelocity();
        kv.second.finalAngular=kv.first->getAngularVelocity();
    }
    updateAabbs();
    updateActions(dt);''')
    return sub(s,'    if(m_internalTickCallback)(*m_internalTickCallback)(this,dt);\n}', '''    if(m_internalTickCallback)(*m_internalTickCallback)(this,dt);
    if(cross)for(auto& f:cross->stage)f(true);
}''')
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',dynamics)
edit(o/'prepared.cpp',lambda s:'#include <d6i/host.h>\n#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>\n'+
    insert(s,'        sim.removeConstraint(&point);',part('example')))
(w/'interleaved.patch').write_text(''.join(diff))
