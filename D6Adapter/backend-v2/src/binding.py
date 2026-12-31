"""Extend only the private Step 7 overlay. Every edit must match exactly once."""
from pathlib import Path
import difflib,sys
o=Path(sys.argv[1]).resolve()
src=Path(__file__).parent
if o.name!='overlay' or not (o/'mapping.patch').is_file() or (o/'backend.patch').exists():
    raise RuntimeError('expected a new preprocessing overlay')
diff=[]
def sub(s,old,new):
    if s.count(old)!=1: raise RuntimeError('unexpected input: '+old)
    return s.replace(old,new)
def patch(name,fn):
    f=o/name
    before=f.read_text()
    after=fn(before)
    diff.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(after)
def header(s):
    s=sub(s,'const Parameters&,Backend,bool referenced);','const Parameters&,Backend,bool referenced,int sweeps=-1);')
    return sub(s,'    D6Status createReferenced(','''    D6Status createPrepared(const Session&,World&,uint64_t,Endpoint,Endpoint,
                            const Parameters&,Backend,int sweeps);
    D6Status createReferenced(''')
patch('v1/include/d6adapter/joint.hpp',header)
def joint(s):
    s='#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>\n'+s
    s=sub(s,'D6Status Joint::createReferenced(','''D6Status Joint::createPrepared(const Session& session,World& w,uint64_t id,Endpoint a,Endpoint b,
                               const Parameters& p,Backend route,int sweeps) {
    if(!session.policy() || btBackendPreparationVersion()!=0x00020000u)return D6_UNSUPPORTED;
    if(sweeps<0 || (route==Backend::PGS && sweeps && sweeps>=w.getSolverInfo().m_numIterations))return D6_INVALID;
    return createImpl(session,w,id,a,b,p,route,true,sweeps);
}
D6Status Joint::createReferenced(''')
    s=sub(s,'const Parameters& p,Backend route,bool referenced) {','const Parameters& p,Backend route,bool referenced,int sweeps) {')
    return sub(s,'    s->willReference=referenced;','    s->willReference=referenced;\n    s->sweeps=sweeps;')
patch('v1/src/joint.cpp',joint)
patch('v1/src/state.hpp',lambda s:sub(s,'    bool willReference=false;', '    int sweeps=-1;\n    bool willReference=false;'))
def advanced(s):
    s=sub(s,'route==Backend::TGS && mixedKinds(next,i)','route==Backend::TGS && (sweeps<0 || !willReference) && mixedKinds(next,i)')

    return s
patch('v1/src/advanced.cpp',advanced)
include='#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>\n'
def ref(s):
    s=include+sub(s,'struct Joint::State::Reference final : btPhysXD6Constraint {',
                  'struct Joint::State::Reference final : btPhysXD6Constraint, btBackendPreparation {')
    key='    bool finalizeExtensionRow('
    s=sub(s,key,(src/'reference.inc').read_text()+'\n'+(src/'pgs.inc').read_text()+'\n'+key)
    key='        if (!btPhysXOrdinaryRigidJoint::finalizeExtensionRow(row,i,info,a,b)) return false;'
    s=sub(s,key,'''        if(s.sweeps>=0 && s.latched) {
            if(auto* p=prepared1D(i))return prepareSI(row,i,info,a,b,*p);
            s.diag.lastStatus=D6_HOST_REJECTED;
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_jacDiagABInv=0;
            return true;
        }
'''+key)
    return sub(s,'        s.latched=true;', '''        if(auto status=beginPreparation())return status;
        s.latched=true;''')
patch('v1/src/world.cpp',ref)
patch('v2/src/internal.hpp',lambda s:sub(s,'bool hasWorlds();','bool hasWorlds();\nD6Status backendTable(uint32_t,void*);'))
key='        if(id==D6P_EXT_HOST){'
patch('v2/src/core.cpp',lambda s:'#include <d6k/host.h>\n'+sub(s,key,'''        if(id==D6K_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return backendTable(n,out);
        }
'''+key))
def host(s):
    s=include+'#include <d6k/host.h>\n'+s
    s=sub(s,'    D6PApiV2 projection{};', '    int sweeps=-1;\n    D6PApiV2 projection{};')
    s=sub(s,'H* out,bool source) {','H* out,bool source,int sweeps=-1) {')
    key='        if(auto rc=entry.joint.createReferenced(s,c.world,desc->id,ends[0],ends[1],p,route(desc->backend))) return rc;'
    s=sub(s,key,'''        entry.sweeps=sweeps;
        if(sweeps>=0){
            if(!entry.projection.project || btBackendPreparationVersion()!=D6K_ABI_V2)return D6_UNSUPPORTED;
            if(auto rc=entry.joint.createPrepared(s,c.world,desc->id,ends[0],ends[1],p,route(desc->backend),sweeps))return rc;
        }else '''+key.strip())
    s=sub(s,'struct Traced {',(src/'trace.inc').read_text()+'\nstruct Traced {')
    s=sub(s,'    D6PTraceV2* trace=nullptr;', '    D6KTraceV2* extra=nullptr;\n    D6PTraceV2* trace=nullptr;')
    s=sub(s,'if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_AFTER', 'if(!(extra && e.kind==BT_HOOK_BEFORE) && e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_AFTER')
    s=sub(s,'                if(e.kind==BT_HOOK_AFTER) {','''                if(e.kind==BT_HOOK_BEFORE) {
                    auto& v=extra[it->second].rows[row.source];
                    v.rhs[e.phase]=row.rhs;v.diagonal[e.phase]=row.diagonal;
                    v.multiplier[e.phase]=row.velocityMultiplier;
                    for(int side=0;side<2;++side)for(int z=0;z<3;++z){
                        v.jacobian[e.phase][side*6+z]=row.linear[side][z];
                        v.jacobian[e.phase][side*6+3+z]=row.angular[side][z];
                    }
                }else if(e.kind==BT_HOOK_AFTER) {''')
    s=sub(s,'&t.result,sizeof(t.result)))return rc;','''&t.result,sizeof(t.result)))return rc;
            if(extra)if(auto rc=publishDetails(extra[i],*s.entry,t))return rc;''')
    s=sub(s,'D6Status mappedStep(H w,','D6Status observedStep(bool detailed,H w,')
    s=sub(s,'D6PTraceV2* out,uint32_t bytes,uint32_t capacity) {','void* out,uint32_t bytes,uint32_t capacity) {')
    s=sub(s,'if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;', 'if(bytes!=(detailed?sizeof(D6KTraceV2):sizeof(D6PTraceV2)))return D6_BUFFER_SIZE;')
    s=sub(s,'need>SIZE_MAX/sizeof(*out)','need>SIZE_MAX/bytes')
    s=sub(s,'            if(!e.projection.project)return D6_UNSUPPORTED;', '            if(!e.projection.project || (detailed && e.sweeps<0))return D6_UNSUPPORTED;')
    s=sub(s,'        std::vector<D6PTraceV2> buffer(size_t(need),D6PTraceV2{});','''        std::vector<D6KTraceV2> details(detailed?size_t(need):0);
        std::vector<D6PTraceV2> buffer(detailed?size_t(count):size_t(need));''')
    s=sub(s,'            watch.trace=buffer.data()+size_t(i)*count;', '''            if(detailed){
                watch.extra=details.data()+size_t(i)*count;
                std::fill(buffer.begin(),buffer.end(),D6PTraceV2{});
            }
            watch.trace=buffer.data()+(detailed?0:size_t(i)*count);''')
    s=sub(s,'        std::memcpy(out,buffer.data(),sizeof(*out)*size_t(need));','''        if(detailed)std::memcpy(out,details.data(),bytes*size_t(need));
        else std::memcpy(out,buffer.data(),bytes*size_t(need));''')
    s=sub(s,'} // private','''D6Status mappedStep(H w,const D6XStepV2* p,uint32_t n,const H* h,uint32_t m,D6PTraceV2* t,uint32_t b,uint32_t c) {
    return observedStep(false,w,p,n,h,m,t,b,c);
}
D6Status backendStep(H w,const D6XStepV2* p,uint32_t n,const H* h,uint32_t m,D6KTraceV2* t,uint32_t b,uint32_t c) {
    return observedStep(true,w,p,n,h,m,t,b,c);
}
} // private''')
    return sub(s,'D6Status mapTable(uint32_t bytes,void* out) {','''D6Status backendTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6KHostV2))return D6_BUFFER_SIZE;
    const D6KHostV2 table={D6K_ABI_V2,bytes,sizeof(D6KTraceV2),sizeof(btScalar),createPrepared,backendStep};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
D6Status mapTable(uint32_t bytes,void* out) {''')
patch('v2/src/host.cpp',host)
(o/'backend.patch').write_text(''.join(diff))
s=(o/'motor.cpp').read_text()
s=sub(s,'    OK(hooks.create_source(session,world,&d,sizeof d,&joint));','''    D6KHostV2 k{};
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(k.create(session,world,&d,sizeof d,0,&joint));''')
s=sub(s,'''    D6PHostV2 mapping{};
    OK(api.extension(session,D6P_EXT_HOST,D6P_ABI_V2,sizeof mapping,&mapping));
    D6PTraceV2 trace{};
    OK(mapping.step(world,&step,sizeof step,&joint,1,&trace,sizeof trace,1));''','''    D6KTraceV2 record{};
    OK(k.step(world,&step,sizeof step,&joint,1,&record,sizeof record,1));
    REQUIRE(record.rows[0].ready && record.rows[0].dt==step.dt);
    const auto& trace=record.map;''')
(o/'prepared.cpp').write_text('#include <d6k/host.h>\n'+s)
# Replay the exact fixed 12 x 32-frame protocol. Drop ERP=1 control runs.
s=(Path(sys.argv[2])/'tests/final_host.cpp').read_text()
s=sub(s,'ok(module.acquire(s));','ok(module.acquireAdvanced(s));')
s=sub(s,'ok(joint.create(s,w,1,&a,&b,externalSettings(s,c.mode),route));',
        'ok(joint.createPrepared(s,w,1,&a,&b,externalSettings(s,c.mode),route,0));')
s=sub(s,'    if (unity) si.m_erp=1; // Dedicated limit control only. Never set by the adapter.','    verify(!unity,"ERP control disabled");')
s=sub(s,'''    for (const auto& c:finalcase::cases) if (c.mode==LimitX)
        for (bool ext:{true,false}) run(s,c,ext?"ext_erp1":"builtin_erp1",ext,d6::Backend::PGS,true);''','')
(o/'trajectory.cpp').write_text(s)
