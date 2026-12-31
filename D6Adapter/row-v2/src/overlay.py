"""Patch only generated copies. All structural anchors must match exactly once."""
from pathlib import Path
import sys,shutil,difflib
w=Path(sys.argv[1]).resolve()
o=w/'mapping/base/overlay'
src=Path(__file__).parent
host=w/'overlay/src/BulletDynamics'
inc=host/'ConstraintSolver'
diff=[]
def sub(s,a,b):
    if s.count(a)!=1:raise RuntimeError(a)
    return s.replace(a,b)
def edit(f,fn):
    s=f.read_text() if f.exists() else ''
    a=fn(s)
    n=str(f.relative_to(w))
    diff.extend(difflib.unified_diff(s.splitlines(True),a.splitlines(True),'a/'+n,'b/'+n))
    f.write_text(a)
assert (o/'backend.patch').is_file() and not (w/'row.patch').exists()
edit(inc/'btRowProgram.h',lambda s:(src/'btRowProgram.h').read_text())
edit(inc/'btBackendPreparation.h',lambda s:sub(s,'struct btPrepared1D {','#include "btRowProgram.h"\nstruct btPrepared1D {\n    btRowProgram program;'))
for name in ['btRowProgram.h','btBackendPreparation.h']:
    shutil.copyfile(inc/name,w/'runtime/include/BulletDynamics/ConstraintSolver'/name)
edit(inc/'btSolverHooks.cpp',lambda s:s+'\nunsigned btRowProgramVersion(){return 0x00020000u;}\n')
def sweeps(s):
    s=sub(s,'    std::vector<Row> selected;','''    std::vector<btRowProgram*> programs;
    std::vector<Row> selected;
    void indexPrograms(btAlignedObjectArray<btSolverConstraint>& pool,btTypedConstraint** joints,int count) {
        programs.clear();
        if(selected.empty())return;
        // Inspect enabled group members, even a scaled member with zero rows.
        bool scaled=false;
        for(int i=0;i<count && !scaled;++i) {
            if(!joints[i] || !joints[i]->isEnabled())continue;
            const auto* p=dynamic_cast<const btProgramSource*>(joints[i]);
            scaled=p && p->groupScaled1D();
        }
        programs.resize(pool.size(),nullptr);
        for(auto& e:selected) {
            auto& p=e.state->program;
            if(!p.run)continue;
            p.groupScaled=scaled;
            programs[e.solver-&pool[0]]=&p;
        }
    }''')
    s=sub(s,'    void bind(btAlignedObjectArray<btSolverConstraint>& pool) {','''    btRowProgram* const* index() const {return programs.empty()?nullptr:programs.data();}
    void bind(btAlignedObjectArray<btSolverConstraint>& pool,btTypedConstraint** joints,int count) {''')
    return sub(s,'    }\n    bool mayConverge','        indexPrograms(pool,joints,count);\n    }\n    bool mayConverge')
def si(s):
    s=sweeps(s)
    # Step 5 seeds must use the same direct scales as the update itself.
    s=sub(s,'btScalar offset, btScalar delta, bool scalar)', 'btScalar factor, btScalar delta, bool scalar)')
    s=sub(s,'linear * (1 + offset), angular, delta','linear * factor, angular, delta')
    k='\tscalar = scalar || r.m_linearResponseOffsetA'
    s=sub(s,k,'''    auto* joint=static_cast<btTypedConstraint*>(r.m_originalContactPoint);
    auto* extension=dynamic_cast<btBackendPreparation*>(joint);
    auto* prepared=extension?extension->prepared1D(r.m_frictionIndex):nullptr;
    const auto* p=prepared && prepared->ready && prepared->program.run?&prepared->program:nullptr;
    scalar = p || scalar || r.m_linearResponseOffsetA''')
    for i,x in enumerate('AB'):
        k='r.m_linearResponseOffset'+x+', delta, scalar'
        s=sub(s,k,'p?p->scale[%d]:1+'%i+k)
    s=sub(s,'sweeps.bind(m_tmpSolverNonContactConstraintPool);','sweeps.bind(m_tmpSolverNonContactConstraintPool,constraints,numConstraints);')
    s=sub(s,'sweeps.begin(iteration,false,true);','sweeps.begin(iteration,false,true);\n\t\t\tbtRowDetail::Scope current(this,sweeps.index());')
    s=sub(s,'\tBT_PROFILE("solveSingleIteration");','\tBT_PROFILE("solveSingleIteration");\n\tauto programs=btRowDetail::Scope::find(this);')
    k='if (hookRun && hookRun->si.rows[poolIndex].custom)'
    return sub(s,k,'''if (programs && programs[poolIndex])
            {
                if (hookRun && hookRun->si.rows[poolIndex].custom)
                    btHook::fail("conflicting PGS row owners");
                auto& p=*programs[poolIndex];
                residual=p.run(p,*this,m_tmpSolverBodyPool[constraint.m_solverBodyIdA],
                    m_tmpSolverBodyPool[constraint.m_solverBodyIdB],constraint);
            }
            else '''+k)
edit(inc/'btSequentialImpulseConstraintSolver.cpp',si)
def world(s):
    s=sub(sweeps(s),'m_preparedSweeps.bind(m_tmpSolverNonContactConstraintPool);','m_preparedSweeps.bind(m_tmpSolverNonContactConstraintPool,constraints.size()?&constraints[0]:nullptr,constraints.size());')
    k='m_preparedSweeps.begin(iteration,true,m_tgsStep.isPositionIteration(iteration));'
    return sub(s,k,k+'\n        btRowDetail::Scope current(static_cast<btSequentialImpulseConstraintSolver*>(this),m_preparedSweeps.index());')
edit(host/'Dynamics/btPhysXTgsDynamicsWorld.cpp',world)
# Keep the old V1 World layout. The context policy lives in the V2 registry
# and its effective value is copied into private state, surviving rebind.
def state(s):
    s=sub(s,'    int sweeps=-1;','    int sweeps=-1;\n    bool rowStored=false,rowSample=false;')
    s=sub(s,'    void checkpoint(btScalar dt) {','    void checkpoint(btScalar dt) {\n        rowSample=false;')
    return sub(s,'        if (advanced) commitCache(ok,dt);','''        if (advanced) commitCache(ok,dt);
        rowSample=ok && sweeps>=0 && diag.hasLastBatch && !retired && preparedRoute==Backend::PGS;''')
edit(o/'v1/src/state.hpp',state)
edit(o/'v1/include/d6adapter/joint.hpp',lambda s:sub(s,'    D6Status createPrepared(','''    D6Status rowPolicy(bool);
    D6Status rowSample(bool&) const;
    D6Status createPrepared('''))
def joint(s):
    s=sub(s,'if(!session.policy() || btBackendPreparationVersion()', 'if(btRowProgramVersion()!=0x00020000u || !session.policy() || btBackendPreparationVersion()')
    k='D6Status Joint::createPrepared('
    return sub(s,k,'''D6Status Joint::rowPolicy(bool value) {
    if(!alive() || state_->sweeps<0 || !state_->advanced)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    if(state_->rowStored!=value) {
        state_->rowStored=value;
        state_->rowSample=false;
        auto& a=*state_->advanced;
        a.cache.valid=0;a.reusable=false;a.info=CacheInfo();
    }
    return D6_OK;
}
D6Status Joint::rowSample(bool& stored) const {
    if(!alive() || state_->sweeps<0)return D6_UNSUPPORTED;
    if(!state_->rowSample)return D6X_NO_SAMPLE;
    stored=state_->rowStored;
    return D6_OK;
}
'''+k)
edit(o/'v1/src/joint.cpp',lambda s:'#include <d6r/host.h>\n'+joint(s))
def ref(s):
    s='#include <d6r/detail.hpp>\n'+s
    s=sub(s,'btPhysXD6Constraint, btBackendPreparation {','btPhysXD6Constraint, btBackendPreparation, btProgramSource {')
    s=sub(s,'    std::vector<btPrepared1D> prepared;', (src/'program.inc').read_text()+'\n    std::vector<btPrepared1D> prepared;')
    s=sub(s,'void Joint::State::invalidate() {','void Joint::State::invalidate() {\n    rowSample=false;')
    # PGS now uses direct scale values. Keep the original guard for legacy rows.
    s=s[:s.index('            // SI stores scale - 1.')]+s[s.index('        } else if (plan.classification[i]'):]
    return sub(s,'        out.dt=out.h=dt;', '''        out.program.run=updateRow;
        out.program.owner=&s;
        out.program.scale[0]=scale.linear0;
        out.program.scale[1]=scale.linear1;
        out.dt=out.h=dt;''')
edit(o/'v1/src/world.cpp',ref)
def advanced(s):
    s=sub(s,'bool safeSmall(const D6PolicyPlanV1& p,unsigned i)', 'bool safeSmall(const D6PolicyPlanV1& p,unsigned i,bool direct)')
    s=sub(s,'    // SI encodes a multiplier','    if(direct)return true;\n    // SI encodes a multiplier')
    k='D6_REUSE_ALLOW_SCALED|D6_REUSE_ALLOW_PREPARED|D6_REUSE_ALLOW_BASIS_CHANGE;'
    s=sub(s,k,k+'\n        if(sweeps>=0 && rowStored && route==Backend::PGS)v.context.flags|=D6_REUSE_STORED_DELTA;')
    return sub(s,'!safeSmall(next,i)','!safeSmall(next,i,sweeps>=0 && willReference)')
edit(o/'v1/src/advanced.cpp',advanced)
def cache(s):
    s='#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>\n'+s
    s=sub(s,'btScalar offset,btScalar impulse,bool scalar)', 'btScalar factor,btScalar impulse,bool scalar)')
    s=sub(s,'linear*(1+offset)*impulse','linear*factor*impulse')
    k='            const bool scalar=scalarKernel ||'
    s=sub(s,k,'''            auto* ext=dynamic_cast<btBackendPreparation*>(e.owner);
            auto* p=ext?ext->prepared1D(e.index):nullptr;
            const auto* program=p && p->ready && p->program.run?&p->program:nullptr;
            const bool scalar=program || scalarKernel ||''')
    for i,x in enumerate('AB'):
        k='row.m_linearResponseOffset'+x+',seed,scalar'
        s=sub(s,k,'program?program->scale[%d]:1+'%i+k)
    return s
edit(o/'v1/src/si.cpp',cache)
edit(o/'v2/src/internal.hpp',lambda s:sub(s,'D6Status backendTable(', 'D6Status rowTable(uint32_t,void*);\nD6Status backendTable('))
def core(s):
    k='        if(id==D6K_EXT_HOST){'
    return '#include <d6r/host.h>\n'+sub(s,k,'''        if(id==D6R_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return rowTable(n,out);
        }
'''+k)
edit(o/'v2/src/core.cpp',core)
def api(s):
    s='#include <d6r/host.h>\n'+s
    s=sub(s,'struct Context {','struct Context {\n    bool stored=false;')
    s=sub(s,'        entry.remember(*desc);','        if(sweeps>=0)if(auto rc=entry.joint.rowPolicy(c.stored))return rc;\n        entry.remember(*desc);')
    ops,table=(src/'api.inc').read_text().split('} // private')
    s=sub(s,'} // private',ops+'} // private')
    return sub(s,'D6Status backendTable(',table+'D6Status backendTable(')
edit(o/'v2/src/host.cpp',api)
def example(s):
    k='    OK(k.create('
    k0='    const auto& trace=record.map;'
    s=sub(s,k0,'''    if(d.backend==D6X_PGS){
        D6RTraceV2 last{};
        OK(rows.read(world,joint,&last,sizeof last));
        REQUIRE(last.count && last.stored && last.rows[0].calls);
    }
'''+k0)
    return '#include <d6r/host.h>\n'+sub(s,k,'''    D6RHostV2 rows{};
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof rows,&rows));
    OK(rows.set_stored(world,1));
'''+k)
edit(o/'prepared.cpp',example)
(w/'row.patch').write_text(''.join(diff))
