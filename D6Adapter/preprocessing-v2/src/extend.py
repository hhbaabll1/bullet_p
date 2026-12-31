"""Extend only the private Step 6 build overlay. Record every substitution."""
from pathlib import Path
import difflib,sys
o=Path(sys.argv[1]).resolve()
src=Path(__file__).parent
if o.name!='overlay' or not (o/'binding.patch').is_file() or (o/'mapping.patch').exists():
    raise RuntimeError('expected new construction overlay')
diff=[]
def sub(s,old,new):
    if s.count(old)!=1: raise RuntimeError('unexpected binding: '+old)
    return s.replace(old,new)
def patch(name,fn):
    f=o/name
    before=f.read_text()
    after=fn(before)
    diff.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(after)
patch('v1/src/provider.hpp',lambda s:'#include <d6p/map.h>\n'+sub(s,'struct ProviderAccess {','''struct ProviderAccess {
    static D6PApiV2 projection(const Session&) noexcept;'''))
key='const char* statusMessage('
patch('v1/src/loader.cpp',lambda s:sub(s,key,'''D6PApiV2 ProviderAccess::projection(const Session& s) noexcept try {
    if(!s.policy())return {};
    auto fn=reinterpret_cast<D6PQueryFn>(dlsym(s.provider_->handle,D6P_ENTRY));
    D6PApiV2 a{};
    if(!fn || fn(D6P_ABI_V2,sizeof a,&a)!=D6_OK || a.version!=D6P_ABI_V2 ||
       a.size!=sizeof a || a.plan_bytes!=sizeof(D6PolicyPlanV1) ||
       a.input_bytes!=sizeof(D6PInputV2) || a.result_bytes!=sizeof(D6PResultV2))return {};
    return a;
} catch(...) {return {};}
'''+key))
patch('v2/src/internal.hpp',lambda s:sub(s,'bool hasWorlds();','bool hasWorlds();\nD6Status mapTable(uint32_t,void*);'))
key='        if(id==D6X_EXT_HOST)return hostTable(n,out);'
patch('v2/src/core.cpp',lambda s:'#include <d6p/host.h>\n#include "provider.hpp"\n'+sub(s,key,'''        if(id==D6P_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return mapTable(n,out);
        }
'''+key))
def host(s):
    s='''#include <d6p/host.h>
#include "provider.hpp"
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <vector>
'''+s
    s=sub(s,'    Lease lease;', '    D6PApiV2 projection{};\n    Lease lease;')
    s=sub(s,'        entry.lease.session=session;', '''        entry.lease.session=session;
        entry.projection=d6::ProviderAccess::projection(s);''')
    start='D6Status step(H w,const D6XStepV2* p,uint32_t n) {'
    s=sub(s,start,'template<class F> D6Status drive(H w,const D6XStepV2* p,uint32_t n,F fn) {')
    s=sub(s,'''    return visit(w,[&](Context& c)->D6Status {
        for(uint32_t i=0;i<request.substeps;++i) {''','''    return visit(w,[&](Context& c)->D6Status { return fn(c,request,dt); });
}
'''+start+'''
    return drive(w,p,n,[](Context& c,const D6XStepV2& request,btScalar dt)->D6Status {
        for(uint32_t i=0;i<request.substeps;++i) {''')
    s=sub(s,'} // private',(src/'host.inc').read_text()+'\n} // private')
    key='D6Status hostTable(uint32_t bytes,void* out) {'
    return sub(s,key,'''D6Status mapTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6PHostV2))return D6_BUFFER_SIZE;
    const D6PHostV2 table={D6P_ABI_V2,bytes,sizeof(D6PTraceV2),sizeof(btScalar),mappedStep};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
'''+key)
patch('v2/src/host.cpp',host)
(o/'mapping.patch').write_text(''.join(diff))
# Give consumers a complete example using the same motor and object setup.
s=Path(sys.argv[2]).read_text()
s='#include <d6p/host.h>\n'+sub(s,'    OK(host.step(world,&step,sizeof step));','''    D6PHostV2 mapping{};
    OK(api.extension(session,D6P_EXT_HOST,D6P_ABI_V2,sizeof mapping,&mapping));
    D6PTraceV2 trace{};
    OK(mapping.step(world,&step,sizeof step,&joint,1,&trace,sizeof trace,1));
    unsigned phase=trace.input.phases&D6P_VELOCITY?2:trace.input.phases&D6P_POSITION?1:0;
    REQUIRE(trace.sampled && trace.result.source_count==1 && trace.result.active_count==1);
    std::printf("backend slot 0 -> active %d, lambda_source[0]=%.9g\\n",
                trace.result.backend_to_active[0],trace.result.source[phase][0]);''')
(o/'motor.cpp').write_text(s)
