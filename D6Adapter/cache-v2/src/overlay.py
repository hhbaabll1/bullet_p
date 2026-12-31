"""Attach the shared impulse history only to new build copies."""
from pathlib import Path
import sys,difflib,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'row.patch').is_file() and not (w/'cache.patch').exists()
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
k='struct btPrepared1D {'
edit(inc/'btBackendPreparation.h',lambda s:sub(s,k,part('port')+k+'\n    btCachePort cache;'))
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
def internal(s):
    s=insert(s,'    btSolverRowSample row;','    const btTypedConstraint* owner=nullptr;\n')
    return insert(s,'    int siPhase=','    int boundary=0;\n    bool cpu=false,scaled=false;\n')
edit(inc/'btSolverHooksInternal.h',internal)
def hooks(s):
    s=sub(s,'btBackendPreparationVersion(){return 0x00020000u;}', 'btBackendPreparationVersion(){return 0x00020001u;}')
    s='#include "btBackendPreparation.h"\n'+s
    s=insert(s,'    auto& r=rows.back().row;', '    rows.back().owner=owner;\n')
    s=sub(s,'void Batch::prepared(){emit(BT_HOOK_PREPARED);}', '''void Batch::prepared(){
    emit(BT_HOOK_PREPARED);
    const btTypedConstraint* last=nullptr;
    btBackendPreparation* ext=nullptr;
    unsigned slot=0;
    for(auto& r:rows){
        if(last!=r.owner){
            last=r.owner;slot=0;
            ext=dynamic_cast<btBackendPreparation*>(const_cast<btTypedConstraint*>(last));
        }
        auto* p=ext?ext->prepared1D(r.row.source):nullptr;
        if(!p || !p->cache.supply)continue;
        auto& c=p->cache;c.slot=slot++;
        btScalar value=0;
        if(!c.supply(c.state,r.row.source,value))continue;
        if(r.seeded || r.custom || !std::isfinite(value) || value<p->lower || value>p->upper)
            fail("duplicate or invalid cached seed");
        r.seeded=true;r.seed=value;
    }
}''')
    return s+'''
bool btCacheHooksActive(const btPhysXTgsDynamicsWorld* w) {
    return btHook::current && btHook::current->world==w;
}
unsigned btCacheVersion(){return 0x00020000u;}
'''
edit(inc/'btSolverHooks.cpp',hooks)
def si(s):
    # SI group admission must include enabled scaled owners with zero rows.
    k='            auto& p=e.state->program;'
    s=insert(s,k,'            e.state->cache.groupScaled=scaled;\n')
    k='\t\tbatch.add(owner, source++);'
    s=insert(s,k,'''        auto* ext=dynamic_cast<btBackendPreparation*>(owner);
        auto* q=ext?ext->prepared1D(source):nullptr;
        if(q && q->cache.supply) {
            auto& p=q->cache;
            const int n=r.m_overrideNumSolverIterations;
            const int cut=run.mixed?run.boundary:q->positionSweeps;
            p.mixed=run.mixed;p.cpu=run.cpu;p.single=!run.mixed && !cut;
            p.positions=btMin(n,cut);p.velocities=n-int(p.positions);
            p.groupScaled=run.scaled;
        }
''')
    k='\t\t\tbtHook::siBegin(*hookRun,'
    s=sub(s,k,'''        {
            hookRun->scaled=false;
            for(int i=0;i<numConstraints && !hookRun->scaled;++i) {
                auto* q=dynamic_cast<btProgramSource*>(constraints[i]);
                hookRun->scaled=q && constraints[i]->isEnabled() && q->groupScaled1D();
            }
'''+k)
    k='infoGlobal, getActiveConstraintRowSolverGeneric() == getScalarConstraintRowSolverGeneric());'
    return sub(s,k,k+'\n        }')
edit(inc/'btSequentialImpulseConstraintSolver.cpp',si)
def tgs(s):
    k='        if (cpu.enabled() && rows.size()>offsets.back())'
    s=insert(s,k,'''        if(auto* ext=dynamic_cast<btBackendPreparation*>(owner))
            for(int j=0;j<source.m_rows.size();++j)if(auto* q=ext->prepared1D(j)) {
                q->cache.positions=local.m_positions;
                q->cache.velocities=local.m_iterations-local.m_positions;
                q->cache.cpu=cpu.enabled();q->cache.native=m_nativeFloatArithmetic;
                auto* group=dynamic_cast<btProgramSource*>(owner);
                q->cache.groupScaled=group && group->groupScaled1D();
            }
''')
    k='    if (siRun) bullet.notifyPrepared(getSolverInfo());'
    s=insert(s,k,'''    if(siRun) {
        siRun->cpu=cpu.enabled();
        siRun->boundary=step.m_positions;
        siRun->scaled=false;
        for(int i=0;i<bulletConstraints.size() && !siRun->scaled;++i){
            auto* p=dynamic_cast<btProgramSource*>(bulletConstraints[i]);
            siRun->scaled=p && bulletConstraints[i]->isEnabled() && p->groupScaled1D();
        }
        for(int i=0;i<rows.size();++i)if(auto* q=rows[i].projection)
            q->cache.mixed=m_bulletJointRowCount || m_bulletContactRowCount;
    }
''')
    return s
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',tgs)
def state(s):
    s='#include <d6c/host.h>\n#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>\n'+s
    s=insert(s,'    int sweeps=-1;',part('state'))
    s=insert(s,'        duration=dt;', '''        if(common){
            common->visited=0;common->sampled=common->published=false;
            if(common->substep==UINT64_MAX)common->exhausted=true;
            else ++common->substep;
        }
''')
    return s
edit(o/'v1/src/state.hpp',state)
def joint(s):
    s='#include <d6c/host.h>\n'+s
    return insert(s,'    D6Status rowPolicy(bool);','''    D6Status cachePolicy(uint64_t,const D6COptionsV2&,D6PApiV2);
    D6Status readCache(D6CReportV2*,D6CSnapshotV2*) const;
    D6Status clearCacheHistory();
''')
edit(o/'v1/include/d6adapter/joint.hpp',joint)
edit(o/'v1/src/joint.cpp',lambda s:insert(sub(s,'btBackendPreparationVersion()!=0x00020000u','btBackendPreparationVersion()!=0x00020001u'),'        state_->rowStored=value;', '        state_->dropCache(D6_REUSE_SOLVER_POLICY_CHANGED);\n'))
def world(s):
    s='#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>\n'+s
    k='            v.positionSweeps=s.sweeps;'
    s=insert(s,k,'''            if(s.common && s.common->options.flags) {
                v.cache.state=&s;v.cache.supply=State::supplyCache;
            }
''')
    k='void Joint::State::invalidate() {'
    s=sub(s,k,k+'\n    dropCache(D6_REUSE_PARAMETERS_CHANGED);')
    k='    if (stepping_ || getConstraintLifecycle().busy()) return -1;'
    return sub(s,k,k+'''
    // Reuse an existing Step 5 observation window when the caller requested
    // one. Otherwise bind exactly one inert observer for this public call.
    if(!btCacheHooksActive(this))for(const auto& h:handles_)
        if(h->common && h->common->options.flags){
            struct Idle:btSolverHooks{
                btSolverRowKey identify(const btTypedConstraint&,int) override{return {};}
                bool batch(const btSolverEvent&,const btSolverBatch&) override{return true;}
            } idle;
            return btStepWithSolverHooks(*this,idle,dt,maxSteps,fixedDt);
        }''')
edit(o/'v1/src/world.cpp',world)
def advanced(s):
    s='#include <stdexcept>\n'+s
    k='    if (!v.valid || h.duration!=dt'
    s=insert(s,k,'    if(h.common)return false; // shared cache owns its seed, even with CacheSolver installed\n')
    k='void Joint::State::commitCache(bool ok,btScalar) {'
    return sub(s,k,part('cache')+'\nvoid Joint::State::commitCache(bool ok,btScalar dt) {\n    if(common){finishCache(ok,dt);return;}')
edit(o/'v1/src/advanced.cpp',advanced)
edit(o/'v2/src/internal.hpp',lambda s:insert(s,'D6Status rowTable(', 'D6Status historyTable(uint32_t,void*);\n'))
def core(s):
    return '#include <d6c/host.h>\n'+insert(s,'        if(id==D6R_EXT_HOST){','''        if(id==D6C_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return historyTable(n,out);
        }
''')
edit(o/'v2/src/core.cpp',core)
def host(s):
    s=sub(s,'btBackendPreparationVersion()!=D6K_ABI_V2','btBackendPreparationVersion()!=0x00020001u')
    ops,table=part('api').split('} // private')
    s=insert(s,'} // private',ops)
    return '#include <d6c/host.h>\n'+insert(s,'D6Status rowTable(',table)
edit(o/'v2/src/host.cpp',host)
def example(s):
    k='    D6KTraceV2 record{};'
    s=insert(s,k,'''    D6CHostV2 history{};
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    D6COptionsV2 mode{D6C_ABI_V2,sizeof mode,D6C_SNAPSHOT|D6C_CACHE,
                       D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_PREPARED};
    OK(history.configure(world,joint,&mode,sizeof mode));
''')
    return '#include <d6c/host.h>\n'+insert(s,'    const auto& trace=record.map;', '''    D6CReportV2 observed{};
    OK(history.report(world,joint,&observed,sizeof observed));
    REQUIRE(!observed.had_history && !observed.nonzero_seed_rows);
''')
edit(o/'prepared.cpp',example)
(w/'cache.patch').write_text(''.join(diff))
