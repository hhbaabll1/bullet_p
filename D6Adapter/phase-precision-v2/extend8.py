"""Generate a paired precision extension only inside an isolated build tree."""
from pathlib import Path
import sys,hashlib,shutil,difflib
w=Path(sys.argv[1]).resolve()
src=Path(__file__).resolve().parent

g=w/'precision'
v=w/'mapping/base/overlay'
q=w/'overlay/src/BulletDynamics/ConstraintSolver'
(g/'include/d6h').mkdir()
shutil.copy(src/'host.h',g/'include/d6h')
delta=[]
def edit(path,items):
    p=path if isinstance(path,Path) else v/path
    assert p.resolve().is_relative_to(w)
    old=x=p.read_text()
    for key,repl in items:
        if isinstance(key,tuple):key=x[x.index(key[0]):x.index(key[1],x.index(key[0]))]
        if x.count(key)!=1:raise ValueError((p,key,x.count(key)))
        x=x.replace(key,repl)
    label=str(p.relative_to(w))
    delta.extend(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/'+label,'b/'+label))
    p.write_text(x)

edit('v1/src/state.hpp',[
 ('#include <d6t/host.h>','#include <d6h/host.h>'),
 ('    std::unique_ptr<D6TTraceV2> phase;','''    std::unique_ptr<D6TTraceV2> phase;
    std::unique_ptr<D6HTraceV2> phasePrecision, sparePrecision;'''),
 ('void retirePhase(){','void retirePhase(){if(phasePrecision)sparePrecision=std::move(phasePrecision);')])
edit('v1/src/advanced.cpp',[
 ('(pair?(pair->flags<<10):0u);','(pair?(pair->flags<<10):0u)|(pair && pair->ordered?1u<<28:0u);')])
edit('v2/src/internal.hpp',[('D6Status wTable(', 'D6Status hTable(uint32_t,void*);\nD6Status wTable(')])
edit('v2/src/core.cpp',[
 ('#include <d6w/host.h>','#include <d6h/host.h>'),
 ('if(id==D6W_EXT_HOST)', 'if(id==D6H_EXT_HOST)return hTable(n,out);\n        if(id==D6W_EXT_HOST)')])
sig='(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size)'
edit('v2/src/host.cpp',[
 ('#include "warm.hpp"','#include "warm.hpp"\n#include <d6h/host.h>'),
 ('D6Status phaseStep'+sig,'static D6Status runPhases'+sig[:-1]+',bool ordered)'),
 ('plan.interleaved=cross;', '''plan.interleaved=cross;
        plan.ordered=ordered;
        if(ordered && !d6n::environment())return D6_UNSUPPORTED;'''),
 ('if(q)plan.owners.insert(q);','''if(q){
                if(ordered && q->isEnabled() && !q->isPhysXBroken()){
                    const auto& s=Access::state(item.second.joint);
                    if(!s.jPolicy || (s.common && s.common->options.flags && !s.common->ordered))
                        return D6_UNSUPPORTED;
                }
                plan.owners.insert(q);
            }'''),
 ('plan.stage.clear();plan.motion.clear();','plan.stage.clear();plan.motion.clear();plan.cuts.clear();'),
 ('D6Status readPhase(H w,','''D6Status phaseStep'''+sig+'''{
    return runPhases(w,opt,bytes,tick,size,false);
}
D6Status preciseStep'''+sig+'''{
    return runPhases(w,opt,bytes,tick,size,true);
}
D6Status preciseRead(H w,H j,D6HTraceV2* out,uint32_t n){
    return publish(out,n,[&](D6HTraceV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.phasePrecision)return D6X_NO_SAMPLE;
            v=*s.phasePrecision;
            return e.joint.phaseSample(v.phase);
        });
    });
}
D6Status readPhase(H w,'''),
 ('D6Status wTable(uint32_t n,void* out){','''D6Status hTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6HHostV2))return D6_BUFFER_SIZE;
    const D6HHostV2 v{D6H_ABI_V2,n,sizeof(btScalar),sizeof(D6HTraceV2),preciseStep,preciseRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status wTable(uint32_t n,void* out){''')])
edit(q/'btBackendPreparation.h',[
 ('struct Session {','''struct Cut {
    unsigned bytes=0,mask=0;
    double sample[7][6]{};
};
struct Session {
    bool ordered=false;
    std::unordered_map<btRigidBody*,Cut> cuts;'''),
 ('extern thread_local Session* current;','''extern thread_local Session* current;
inline unsigned width(const Session& p,btRigidBody* b){
    auto i=p.cuts.find(b);
    return i==p.cuts.end()?sizeof(btScalar):i->second.bytes;
}
inline btVector3 sum(unsigned bytes,const btVector3& a,const btVector3& b,const btVector3& c){
    if(bytes!=4)return (a+b)+c;
    btVector3 out(0,0,0);
    for(int i=0;i<3;++i)out[i]=(float(a[i])+float(b[i]))+float(c[i]);
    return out;
}
template<class Pool> inline void record(Session& p,Pool& pool,unsigned slot){
    if(!p.ordered)return;
    for(int i=0;i<pool.size();++i){
        const auto& b=pool[i];
        auto it=p.cuts.find(b.m_originalBody);
        if(it==p.cuts.end())continue;
        auto& cut=it->second;
        const auto& l=slot==0?b.m_linearVelocity:slot==1?b.m_externalForceImpulse:b.getDeltaLinearVelocity();
        const auto& a=slot==0?b.m_angularVelocity:slot==1?b.m_externalTorqueImpulse:b.getDeltaAngularVelocity();
        cut.mask|=1u<<slot;
        for(int k=0;k<3;++k){
            cut.sample[slot][k]=l[k];
            cut.sample[slot][3+k]=a[k];
        }
    }
}
template<class Pool> inline void start(Session& p,Pool& pool){
    if(!p.ordered)return;
    record(p,pool,0);record(p,pool,1);record(p,pool,p.single?5:2);
}''')])
runtime=w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h'
assert runtime.resolve().is_relative_to(w) and runtime.is_file()
shutil.copyfile(q/'btBackendPreparation.h',runtime)

edit('v1/src/world.cpp',[
 ('s.openPhase();','''s.openPhase();
            if(pair->ordered){
                if(!s.phasePrecision)s.phasePrecision=std::move(s.sparePrecision);
                if(!s.phasePrecision)s.phasePrecision.reset(new D6HTraceV2);
                auto& h=*s.phasePrecision;
                h=D6HTraceV2{};h.version=D6H_ABI_V2;h.size=sizeof h;
                h.policy=s.jPolicy;h.feedback_bytes=s.jPolicy==D6J_SOURCE32?4u:sizeof(btScalar);
            }else if(s.phasePrecision)s.sparePrecision=std::move(s.phasePrecision);'''),
 ('prepared.resize(plan.active.count);','''prepared.resize(plan.active.count);
        if(pair && pair->ordered && plan.active.count){
            const unsigned n=pair->interleaved || pair->contacts?sizeof(btScalar):s.phasePrecision->feedback_bytes;
            for(auto& e:s.ends)if(e.body && !e.body->isStaticOrKinematicObject()){
                auto& c=pair->cuts[e.body];
                c.bytes=btMax(c.bytes,n);
            }
        }'''),
 (('        const btScalar speedA=la.dot','        const btScalar dt=info.m_timeStep;'),'''        const bool source=s.phasePrecision && s.jPolicy==D6J_SOURCE32;
        auto dot=[&](const btVector3& j,const btVector3& base,const btVector3& ext)->btScalar{
            if(!source)return j.dot(base+ext);
            auto term=[&](int k){
                return d6j::value<float>(j[k])*(d6j::value<float>(base[k])+d6j::value<float>(ext[k]));
            };
            return (term(0)+term(1))+term(2);
        };
        auto plus=[&](btScalar x,btScalar y)->btScalar{return source?btScalar(float(x)+float(y)):x+y;};
        const auto speedA=plus(dot(la,ra.getLinearVelocity(),a.m_originalBody?a.m_externalForceImpulse:zero),
                               dot(aa,ra.getAngularVelocity(),a.m_originalBody?a.m_externalTorqueImpulse:zero));
        const auto speedB=plus(dot(lb,rb.getLinearVelocity(),b.m_originalBody?b.m_externalForceImpulse:zero),
                               dot(ab,rb.getAngularVelocity(),b.m_originalBody?b.m_externalTorqueImpulse:zero));
        const auto speed=plus(speedA,speedB);
'''),
 ('auto it=call.motion.find(s.ends[k].body);','''if(call.ordered){
                    auto pos=call.cuts.find(s.ends[k].body);
                    if(pos!=call.cuts.end()){
                        auto& o=s.phasePrecision->body[k];
                        o.bytes=pos->second.bytes;o.mask=pos->second.mask;
                        std::memcpy(o.sample,pos->second.sample,sizeof o.sample);
                    }
                }
                auto it=call.motion.find(s.ends[k].body);'''),
 ('float totals[D6PREP_MAX_ROWS]{};','''const bool wide=call.ordered && s.phasePrecision->feedback_bytes==8;
        if(call.ordered && !d6n::environment())throw std::runtime_error("changed phase rounding");
        btVector3 totalL(0,0,0),totalA(0,0,0),totalLB(0,0,0),totalAB(0,0,0);
        float totals[D6PREP_MAX_ROWS]{};'''),
 ('totals[i]=detail::narrow(finalTotal);','if(!wide)totals[i]=detail::narrow(finalTotal);'),
 ('            const auto impulse=finalTotal;', '''            if(call.ordered){
                auto accumulate=[&](btVector3& acc,const btVector3& jac){
                    for(int k=0;k<3;++k){
                        if(wide)acc[k]+=jac[k]*finalTotal;
                        else acc[k]=float(acc[k])+float(jac[k])*totals[i];
                    }
                };
                accumulate(totalL,r.m_linearA);accumulate(totalA,r.m_angularA);
                accumulate(totalLB,r.m_linearB);accumulate(totalAB,r.m_angularB);
                continue;
            }
            const auto impulse=finalTotal;'''),
 ('        auto threshold=[](btScalar x) {','''        if(call.ordered){
            const auto inv=wide?btScalar(1)/s.duration:btScalar(1.f/float(s.duration));
            if(!std::isfinite(inv))throw std::runtime_error("invalid phase dt");
            auto force=[&](btVector3 x){
                for(int k=0;k<3;++k)x[k]=wide?x[k]*inv:btScalar(float(x[k])*float(inv));
                return x;
            };
            m_feedback.m_appliedForceBodyA=force(totalL);m_feedback.m_appliedTorqueBodyA=force(totalA);
            m_feedback.m_appliedForceBodyB=force(totalLB);m_feedback.m_appliedTorqueBodyB=force(totalAB);
        }
        if(wide){
            // Accumulate COM impulses first. Shift the torque once at the anchor.
            m_linearImpulse=totalL;
            m_angularImpulse=totalA-vec(s.batch.body0_world_offset).cross(totalL);
            const auto f=m_common.m_breakForce, a=m_common.m_breakTorque;
            const auto disabled=std::numeric_limits<float>::max();
            t.broken=(f<disabled || a<disabled) &&
                (m_linearImpulse.length()>f*s.duration || m_angularImpulse.length()>a*s.duration);
        }else{
        auto threshold=[](btScalar x) {'''),
 ('m_angularImpulse=vec(angular);t.broken=broken;', 'm_angularImpulse=vec(angular);t.broken=broken;\n        }')])
edit(q/'btSequentialImpulseConstraintSolver.cpp',[
 ('auto active=btModeOne::bindRows(plan,run,pool,infoGlobal);','''auto active=btModeOne::bindRows(plan,run,pool,infoGlobal);
            if(plan->ordered){
                // A native neighbour owns its precision even when the D6 row is FP32.
                for(int i=0;i<pool.size();++i)if(!active[i]){
                    for(int id:{pool[i].m_solverBodyIdA,pool[i].m_solverBodyIdB}){
                        auto it=plan->cuts.find(bodiesPool[id].m_originalBody);
                        if(it!=plan->cuts.end())it->second.bytes=sizeof(btScalar);
                    }
                }
                btTwo::start(*plan,bodiesPool);
            }'''),
 ('scan(true,plan->positions);','scan(true,plan->positions);\n            btTwo::record(*plan,bodiesPool,3);'),
 (('snapshot.linear=b.m_linearVelocity+b.m_externalForceImpulse','                if(!btHook::siFinite(snapshot.linear)'),'''const unsigned n=plan->ordered?btTwo::width(*plan,b.m_originalBody):sizeof(btScalar);
                snapshot.linear=btTwo::sum(n,b.m_linearVelocity,b.m_externalForceImpulse,b.getDeltaLinearVelocity());
                snapshot.angular=btTwo::sum(n,b.m_angularVelocity,b.m_externalTorqueImpulse,b.getDeltaAngularVelocity());
'''),
 ('                if(plan->warm){','''                if(plan->ordered){
                    for(auto rows:{&m_tmpSolverNonContactConstraintPool,&m_tmpSolverContactConstraintPool,
                                   &m_tmpSolverContactFrictionConstraintPool,&m_tmpSolverContactRollingFrictionConstraintPool})
                        for(int i=0;i<rows->size();++i)if(btScalar((*rows)[i].m_appliedImpulse)!=0)
                            btHook::fail("nonzero restart total");
                    for(int i=0;i<bodiesPool.size();++i)
                        if(!bodiesPool[i].getDeltaLinearVelocity().isZero() || !bodiesPool[i].getDeltaAngularVelocity().isZero())
                            btHook::fail("nonzero restart response");
                    btTwo::record(*plan,bodiesPool,4);
                }
                if(plan->warm){'''),
 ('            scan(false,plan->velocities);','''            if(!plan->restart)btTwo::record(*plan,bodiesPool,4);
            btTwo::record(*plan,bodiesPool,5);
            scan(false,plan->velocities);
            btTwo::record(*plan,bodiesPool,6);'''),
 ('if (infoGlobal.m_splitImpulse)\n\t\t\t\tm_tmpSolverBodyPool[i].writebackVelocityAndTransform','''auto* p=btModeOne::group;
            if(p && p->ordered && !p->interleaved && !infoGlobal.m_splitImpulse && p->cuts.count(body)){
                const auto& b=m_tmpSolverBodyPool[i];
                const auto n=btTwo::width(*p,body);
                const auto l=btTwo::sum(n,b.m_linearVelocity,b.getDeltaLinearVelocity(),b.m_externalForceImpulse);
                const auto a=btTwo::sum(n,b.m_angularVelocity,b.getDeltaAngularVelocity(),b.m_externalTorqueImpulse);
                if(!btHook::siFinite(l) || !btHook::siFinite(a))btHook::fail("invalid phase writeback");
                body->setLinearVelocity(l);body->setAngularVelocity(a);body->setCompanionId(-1);
                continue;
            }
            if (infoGlobal.m_splitImpulse)
                m_tmpSolverBodyPool[i].writebackVelocityAndTransform''')])
edit(q.parent/'Dynamics/btPhysXTgsDynamicsWorld.cpp',[
 ('btModeOne::conclude(joints,slots);','btTwo::record(plan,pool,3);\n    btModeOne::conclude(joints,slots);'),
 ('btModeOne::replayNative(joints,staged,slots,scalar);','btModeOne::replayNative(joints,staged,slots,scalar);\n        btTwo::record(plan,staged,4);'),
 ('        plan.history.at(slots[i]).velocity=btScalar(joints[i].m_appliedImpulse);','''        plan.history.at(slots[i]).velocity=btScalar(joints[i].m_appliedImpulse);
    if(!plan.restart)btTwo::record(plan,pool,4);
    btTwo::record(plan,pool,5);'''),
 ('const int bulletIterations=bullet.iterationCount(siInfo);','const int bulletIterations=bullet.iterationCount(siInfo);\n    if(cross)btTwo::start(*cross,bullet.pool());'),
 ('if(cross)for(auto& f:cross->stage)f(false);','if(cross)btTwo::record(*cross,bullet.pool(),6);\n    if(cross)for(auto& f:cross->stage)f(false);')])
(w/'paired.patch').write_text(''.join(delta))
