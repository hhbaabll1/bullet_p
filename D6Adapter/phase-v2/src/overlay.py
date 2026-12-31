"""Attach the two-phase SI execution only to new build copies."""
from pathlib import Path
import sys,difflib,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'cache.patch').is_file() and not (w/'phase.patch').exists()
diff=[]
def sub(s,k,v):
    if s.count(k)!=1:raise ValueError('anchor: '+k)
    return s.replace(k,v)
def edit(p,f):
    old=p.read_text()
    new=f(old)
    name=p.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    p.write_text(new)
def part(name):return (src/(name+'.inc')).read_text()
def insert(s,key,text):return sub(s,key,text+key)

import hashlib
d6=Path(sys.argv[2])/'D6/bullet/PhysX D6'
def pinned(ext,sha):
    b=(d6/('btPhysXTwoPhase.'+ext)).read_bytes()
    if hashlib.sha256(b).hexdigest()!=sha:raise ValueError("source changed")
    return b.decode().replace('\r\n','\n')
header=pinned('h','c8e923cd8884d8ad43fa4588e4007ea3365127ccf17e10d9670571c9ad05d638')
cpp=pinned('cpp','5691751befcd06d901c4f3f19a5e09b8352b63dd8b9bb6656d90ecd84343e0c8')
restart=header.split('void restartVelocity()',1)[1].split('\n};',1)[0].strip()
assert restart.count('m_appliedImpulse=0;')==4 and restart.count('setZero();')==2
capture='\n'.join(line.strip() for line in cpp.splitlines() if 'snapshot.linear=b.m_linearVelocity+' in line or 'snapshot.angular=b.m_angularVelocity+' in line)
assert len(capture.splitlines())==2
edit(inc/'btBackendPreparation.h',lambda s:insert(s,'struct btPrepared1D {',part('session')))
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
edit(inc/'btSolverHooks.cpp',lambda s:s+'''
thread_local btTwo::Session* btTwo::current=nullptr;
unsigned btTwo::version(){return 0x00020000u;}
''')
def solver(s):
    k='            p.groupScaled=run.scaled;'
    s=insert(s,k,'''            if(auto* call=btTwo::get(run.world)){
                p.single=false;p.positions=call->positions;p.velocities=call->velocities;
            }
''')
    k='        sweeps.bind(m_tmpSolverNonContactConstraintPool,constraints,numConstraints);'
    if k not in s:k='\t\tsweeps.bind(m_tmpSolverNonContactConstraintPool,constraints,numConstraints);'
    s=sub(s,k,k+'\n'+part('solve').replace('@CAPTURE@',capture).replace('@RESTART@',restart))
    k='const btContactSolverInfo& infoGlobal, btIDebugDraw* debugDrawer, btDispatcher* /*dispatcher*/)'
    s=sub(s,k,k.replace('infoGlobal','requested'))
    k='\tconst unsigned long savedSeed = hookRun ? m_btSeed2 : 0;'
    s=insert(s,k,'''    const auto* plan=hookRun?btTwo::get(hookRun->world):nullptr;
    btContactSolverInfo strict;
    if(plan){
        strict=requested;
        strict.m_numIterations=plan->positions;
        strict.m_leastSquaresResidualThreshold=-1;
    }
    const auto& infoGlobal=plan?strict:requested;
''')
    k='\t\t\tbtHook::siBegin(*hookRun,'
    s=insert(s,k,'''            if(plan && hookRun->scaled && (plan->restart || plan->warm) &&
               !(plan->warm && plan->allowScaled))btHook::fail("strict scaled group requires warm and scale permission");
''')
    return s
edit(inc/'btSequentialImpulseConstraintSolver.cpp',solver)
def world(s):
    # Only strict calls own motion. Reuse Bullet's fast SI step text, including
    # both callbacks, discrete detection and activation, with one scoped swap.
    source=Path(sys.argv[2])/'bullet_p/src/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp'
    body=source.read_text().split('void btDiscreteDynamicsWorld::internalSingleStepSimulation(btScalar timeStep)',1)[1].split('void btDiscreteDynamicsWorld::setGravity',1)[0].strip()
    body=sub(body,'BT_PROFILE("internalSingleStepSimulation");','')
    body=sub(body,'solveConstraints(getSolverInfo());',part('integration'))
    body=sub(body,'\tintegrateTransforms(timeStep);','')
    body=body[:body.rindex('}')]+'''    for(auto& f:paired->stage)f(true);
    return;
    }'''
    k='    if(!cpu.enabled()&&!hasTgsJoints&&!m_contactRouting.hasRequests())'
    return insert(s,k,'''    if(btTwo::get(this)) {
        if(cpu.enabled() || hasTgsJoints || m_contactRouting.hasRequests())
            btHook::fail("strict phase driver does not own TGS motion");
        const btScalar timeStep=dt;
    '''+body+'\n    }\n')
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',world)
def state(s):
    s=insert(s,'    int sweeps=-1;', '    std::unique_ptr<D6TTraceV2> phase;\n')
    s=insert(s,'        rowSample=false;', '        if(!phase || !phase->broken || !owner()->isBroken())phase.reset();\n')
    s=insert(s,'        if (advanced) commitCache(ok,dt);','        if((!ok || !diag.hasLastBatch) && !(phase && phase->broken && owner()->isBroken()))phase.reset();\n')
    return '#include <d6t/host.h>\n'+s
edit(o/'v1/src/state.hpp',state)
edit(o/'v1/include/d6adapter/joint.hpp',lambda s:'#include <d6t/host.h>\n'+insert(s,'    D6Status rowPolicy(bool);','    D6Status phaseSample(D6TTraceV2&) const;\n'))
def binding(s):
    s='#include <stdexcept>\n#include "force.hpp"\n'+s
    s=insert(s,'    void onExtensionRowSolved(int index,btScalar impulse,btScalar dt) override {',part('feedback'))
    s=insert(s,'        btPhysXOrdinaryRigidJoint::onExtensionRowSolved(index,impulse,dt);','        if(s.phase)return; // committed after both phases and post-tick\n')
    k='        if(s.preparedRoute==Backend::PGS && s.sweeps && s.sweeps>=s.world->getSolverInfo().m_numIterations)'
    s=sub(s,k,'''        auto* pair=btTwo::get(s.world);
        if(pair){
            if(!pair->owners.count(this) || s.preparedRoute!=Backend::PGS)return D6_UNSUPPORTED;
            s.phase.reset(new D6TTraceV2{});
            pair->stage.push_back([this,pair](bool commit){phaseFeedback(*pair,commit);});
        }
        if(!pair && s.preparedRoute==Backend::PGS && s.sweeps && s.sweeps>=s.world->getSolverInfo().m_numIterations)''')
    s=sub(s,'            v.positionSweeps=s.sweeps;', '            v.positionSweeps=pair?pair->positions:s.sweeps;')
    s=insert(s,'    dropCache(D6_REUSE_PARAMETERS_CHANGED);','    if(!phase || !phase->broken || !owner()->isBroken())phase.reset();\n')
    s=sub(s,'        if(h->common && h->common->options.flags){','        if(btTwo::get(this) || (h->common && h->common->options.flags)){')
    return s
edit(o/'v1/src/world.cpp',binding)
def cache(s):
    s=insert(s,'    if(h.common)return false;', '    if(btTwo::get(this))return false;\n')
    s=insert(s,'D6Status Joint::cachePolicy(','''D6Status Joint::phaseSample(D6TTraceV2& out) const {
    if(!alive() || state_->sweeps<0)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    if(!state_->phase || !state_->phase->completed ||
       (!state_->diag.hasLastBatch && !(state_->phase->broken && state_->owner()->isBroken())))return D6X_NO_SAMPLE;
    out=*state_->phase;return D6_OK;
}
''')
    s=sub(s,'    const bool request=(c.options.flags&D6C_APPLY)!=0;', '''    auto* pair=btTwo::get(world);
    const bool request=(c.options.flags&D6C_APPLY)!=0 && (!pair || pair->warm);''')
    s=insert(s,'    if(e.single)x.flags|=D6_REUSE_SINGLE_STAGE;', '    if(pair && pair->restart)x.flags|=D6_REUSE_RESTART_VELOCITY;\n')
    s=sub(s,'        (unsigned(!e.velocities)<<8);','        (unsigned(!e.velocities)<<8)|(unsigned(pair!=nullptr)<<9)|(pair?(pair->flags<<10):0u);')
    s=insert(s,'        checked[i]=actual;', '''        if(pair && pair->restart && request){
            auto& h=pair->history[q];
            const btScalar v=d.candidate.velocity[i];
            if(!std::isfinite(v)){d.admission=D6_REUSE_INVALID_INPUT;return;}
            h.velocitySeed=btClamped(v,q->lower,q->upper);
            if(h.velocitySeed!=v)d.clamped_rows|=1u<<i;
        }
''')
    s=insert(s,'    total=btScalar(d.seed[active]);','''    if(auto* pair=btTwo::get(s.world))if(pair->restart && pair->warm){
        auto& entry=pair->history.at(row);
        entry.hasVelocity=true;
        if(entry.velocitySeed!=0)d.nonzero_seed_rows|=bit;
        d.velocity_seed_rows|=bit;
    }
''')
    s=insert(s,'    for(int i=0;i<2;++i)v.after[i]=poseOf(ends[i]);','''    if(auto* pair=btTwo::get(world))for(unsigned i=0;i<n;++i)if(d.velocity_seed_rows&(1u<<i)){
        const auto& entry=pair->history.at(ext->prepared1D(int(i)));
        v.info.maxSeed=btMax(v.info.maxSeed,btFabs(entry.velocitySeed));
    }
''')
    s=insert(s,'    if(common){finishCache(ok,dt);return;}','''    if(!common && btTwo::get(world)){
        advanced->cache.valid=0;advanced->reusable=false;advanced->info=CacheInfo();return;
    }
''')
    return s
edit(o/'v1/src/advanced.cpp',cache)
edit(o/'v2/src/internal.hpp',lambda s:insert(s,'D6Status historyTable(', 'D6Status phaseTable(uint32_t,void*);\n'))
def core(s):
    return '#include <d6t/host.h>\n'+insert(s,'        if(id==D6C_EXT_HOST){','''        if(id==D6T_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return phaseTable(n,out);
        }
''')
edit(o/'v2/src/core.cpp',core)
def api(s):
    ops,table=part('api').split('} // private')
    s=insert(s,'} // private',ops)
    return '#include <d6t/host.h>\n#include <BulletCollision/CollisionDispatch/btSimulationIslandManager.h>\n'+insert(s,'D6Status historyTable(',table)
edit(o/'v2/src/host.cpp',api)
def example(s):
    s=insert(s,'    OK(host.destroy(world,joint));', '''    if(d.backend==D6X_PGS){
        sim.getSolverInfo().m_splitImpulse=false;
        sim.getSolverInfo().m_solverMode=0;
        D6THostV2 phases{};
        OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
        mode.flags|=D6C_APPLY;
        OK(history.configure(world,joint,&mode,sizeof mode));
        D6TOptionsV2 p{D6T_ABI_V2,sizeof p,4,2,D6T_RESTART|D6T_WARM,0};
        for(int i=0;i<2;++i){
            OK(phases.step(world,&p,sizeof p,&step,sizeof step));
            D6TTraceV2 sample{};
            OK(phases.read(world,joint,&sample,sizeof sample));
            REQUIRE(sample.integrated==2 && sample.count==1 && sample.position_iterations==4 &&
                    sample.velocity_iterations==2 && sample.velocity_seed_rows==unsigned(i));
        }
    }
''')
    return '#include <d6t/host.h>\n'+s
edit(o/'prepared.cpp',example)
(w/'phase.patch').write_text(''.join(diff))
