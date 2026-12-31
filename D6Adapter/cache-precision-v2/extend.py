"""Generate a cache extension only inside an isolated build tree."""
from pathlib import Path
import sys,hashlib,shutil,difflib
w=Path(sys.argv[1]).resolve()
src=Path(__file__).resolve().parent
d=Path(sys.argv[2]).resolve()
g=w/'precision'
v=w/'mapping/base/overlay'
q=w/'overlay/src/BulletDynamics/ConstraintSolver'
(g/'include/d6w').mkdir()
shutil.copy(src/'host.h',g/'include/d6w')
for name in ['warm.hpp','warm_api.inc','warm_seed.inc']:shutil.copy(src/name,g)
# Preserve the pinned original FP64 numerical kernels. Do not fork the
# provider's identity checks, moving permissions, or FP32 implementation.
for tag,name,h in [('prepared','Prepared','63b090052f1ae7541df60f4ef196afbf5fcb80a2bbc12f10acc987cc5b153fd1'),
                   ('mixed','Mixed','8a1d38663277608e91545eb649c7cc923b838eb6ceebce078e0f2bd514cdc2fb')]:
    data=(d/('PhysX'+name+'ImpulseBasis.cpp')).read_bytes()
    if hashlib.sha256(data).hexdigest()!=h:raise ValueError('unrecognized basis source')
    a=data.decode()
    x=a[a.index('    double a[Capacity]'):a.index('    D6WarmStartCandidate result;')]
    x='\n'.join(line for line in x.splitlines() if 'PHYSX_PREP_' not in line)
    x=x.replace('D6ReuseStatus::SingularTransform','D6_REUSE_SINGULAR_TRANSFORM').replace(
        'D6ReuseStatus::IllConditionedTransform','D6_REUSE_ILL_CONDITIONED_TRANSFORM')
    assert '256' in x and 'D6ReuseStatus' not in x
    (g/(tag+'64.inc')).write_text(x+'\n')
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
 ('#include <d6c/host.h>','#include <d6w/host.h>'),
 ('    struct Cache {','''    struct Cache {
        // Allocate only for joints opted into high-precision cache tracking.
        std::unique_ptr<D6WTraceV2[]> ordered;''')])
edit('v1/src/advanced.cpp',[
 ('#include "state.hpp"','#include "state.hpp"\n#include "warm.hpp"'),
 ('        if(!c.sampled)return D6X_NO_SAMPLE;','''        if(!c.sampled)return D6X_NO_SAMPLE;
        if(c.ordered && !c.ordered[0].legacy_snapshot)return D6_UNSUPPORTED;'''),
 ('    c.reason=why;c.sampled=', '    if(c.ordered){c.ordered[0]={};c.ordered[1]={};}\n    c.reason=why;c.sampled='),
 ('    const bool enabled=c.options.flags&D6C_CACHE;', '''    if(c.ordered)d6w::reset(c.ordered[1],jPolicy,duration);
    const bool enabled=c.options.flags&D6C_CACHE;'''),
 ('    else d.admission=session.policy()->reuse.predict(&v.cache,&v.plan,&x,&d.candidate);','''    else if(c.ordered){
        D6CandidateV1 preview{};
        d.admission=d6w::predict(session.policy()->reuse,v.cache,v.plan,x,c.ordered[0],preview,c.ordered[1]);
        if(d.admission==D6_REUSE_READY)d.candidate=preview;
        else d6w::reset(c.ordered[1],jPolicy,duration);
    }else d.admission=session.policy()->reuse.predict(&v.cache,&v.plan,&x,&d.candidate);'''),
 (('    // Validate the whole set before exposing','\n}\nbool Joint::State::supplyCache'),(src/'warm_start.inc').read_text().rstrip()),
 ('        if(!c.published)return D6X_NO_SAMPLE;', '''        if(!c.published)return D6X_NO_SAMPLE;
        if(c.ordered && !c.ordered[0].legacy_candidate)return D6_UNSUPPORTED;'''),
 ('    if(c.projection.project(&v.plan,sizeof v.plan,&data,sizeof data,&c.snapshot,sizeof c.snapshot)!=D6_OK){','''    if(c.ordered){
        if(!n)d6w::reset(c.ordered[1],jPolicy,dt);
        if(!d6w::project(c.projection,v.plan,data,c.snapshot,c.ordered[1])){
            dropCache(D6_REUSE_INVALID_INPUT);return;
        }
        c.ordered[0]=c.ordered[1];
    }else if(c.projection.project(&v.plan,sizeof v.plan,&data,sizeof data,&c.snapshot,sizeof c.snapshot)!=D6_OK){'''),
 ('    out=v->cache;','''    if(state_->common && state_->common->ordered && !state_->common->ordered[0].legacy_snapshot)
        return D6_UNSUPPORTED;
    out=v->cache;''')])
# Standalone generic seed customization. No public Bullet ABI requirement.
edit(q/'btRowProgram.h',[
 ('struct btProgramSource {','''struct btPreparedSeedSource {
    virtual bool applyPreparedSeed(const btRowProgram&,const btSolverConstraint&,
                                    btSolverBody&,btSolverBody&,btScalar) const=0;
protected:
    ~btPreparedSeedSource()=default;
};
struct btProgramSource {''')])
runtime=w/'runtime/include/BulletDynamics/ConstraintSolver/btRowProgram.h'
assert runtime.resolve().is_relative_to(w) and runtime.is_file()
shutil.copyfile(q/'btRowProgram.h',runtime)
edit(q/'btSequentialImpulseConstraintSolver.cpp',[
 ('    scalar = p || scalar || r.m_linearResponseOffsetA', '''    if(p)if(auto* source=dynamic_cast<const btPreparedSeedSource*>(joint)){
        if(source->applyPreparedSeed(*p,r,a,b,delta)){
            for(const auto* body:{&a,&b})if(body->m_originalBody &&
                (!siFinite(body->m_linearVelocity+body->m_externalForceImpulse+body->m_deltaLinearVelocity) ||
                 !siFinite(body->m_angularVelocity+body->m_externalTorqueImpulse+body->m_deltaAngularVelocity)))
                fail("prepared seed overflow");
            return;
        }
    }
    scalar = p || scalar || r.m_linearResponseOffsetA''')])
edit('v1/src/world.cpp',[
 ('btBackendPreparation, btProgramSource {','btBackendPreparation, btProgramSource, btPreparedSeedSource {'),
 ('#include "strict.inc"','#include "strict.inc"\n#include "warm_seed.inc"')])
edit('v2/src/internal.hpp',[('D6Status jTable(', 'D6Status wTable(uint32_t,void*);\nD6Status jTable(')])
edit('v2/src/core.cpp',[
 ('#include <d6j/host.h>','#include <d6w/host.h>'),
 ('if(id==D6J_EXT_HOST)', 'if(id==D6W_EXT_HOST)return wTable(n,out);\n        if(id==D6J_EXT_HOST)')])
edit('v2/src/host.cpp',[
 ('#include "ordered.hpp"','#include "warm.hpp"'),
 ('    unsigned jPolicy=0;', '    unsigned jPolicy=0;\n    bool cachePrecision=false;'),
 ('if(jPolicy)return UINT32_C(0x90000000)', 'if(jPolicy)return (cachePrecision?UINT32_C(0xa0000000):UINT32_C(0x90000000))'),
 ('m.cacheFlags=s.common->options.flags;', 'm.cachePrecision=bool(s.common->ordered);m.cacheFlags=s.common->options.flags;'),
 ('D6Status configureHistory(H w,H j,const D6COptionsV2* cfg,uint32_t size)', 'D6Status cacheMode(H w,H j,const D6COptionsV2* cfg,uint32_t size,bool ordered)'),
 ('        return e.joint.cachePolicy(j,*cfg,e.projection);','''        auto& s=Access::state(e.joint);
        if(ordered && (!s.jPolicy || !d6n::environment()))return D6_UNSUPPORTED;
        std::unique_ptr<D6WTraceV2[]> store;
        if(ordered && (!s.common || !s.common->ordered))store.reset(new D6WTraceV2[2]{});
        if(auto rc=e.joint.cachePolicy(j,*cfg,e.projection))return rc;
        if(bool(s.common->ordered)!=ordered){
            if(s.common->sampled || s.common->published || s.advanced->cache.valid)
                s.dropCache(D6_REUSE_SOLVER_POLICY_CHANGED);
            s.common->ordered=std::move(store);
        }
        return D6_OK;'''),
 ('D6Status historyReport(H w,','#include "warm_api.inc"\nD6Status historyReport(H w,'),
 ('D6Status jTable(uint32_t n,void* out){','''D6Status wTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6WHostV2))return D6_BUFFER_SIZE;
    const D6WHostV2 v{D6W_ABI_V2,n,sizeof(btScalar),sizeof(D6WTraceV2),sizeof(D6WReplayV2),
                      configureWide,readWide,replayWide};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status jTable(uint32_t n,void* out){''')])
(w/'warm.patch').write_text(''.join(delta))
