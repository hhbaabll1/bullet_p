"""Reuse the exact Step 7 four-route scenes. Its old-entry tests run too."""
from pathlib import Path
import sys
p=Path(__file__).parent
s=Path(sys.argv[1]).read_text()
def sub(a,b):
    global s
    if s.count(a)!=1:raise ValueError(a)
    s=s.replace(a,b)
s='#include <d6k/host.h>\n'+s
sub('CHECK(!tgs() && out.cross_kind_mask);','CHECK(out.cross_kind_mask);')
sub('struct Scene {',(p/'paths.inc').read_text()+'\nstruct Scene {')
key='        const auto status=host.create(session,w,&q,sizeof q,&j);'
s=s[:s.index(key)]+'''        OK(backend.create(session,w,&q,sizeof q,0,&j));
'''+s[s.index('        CHECK(sim.getConstraint(0)->getPhysXTgsSettings()'):]
sub('''        D6PTraceV2 trace{};
        if(observe)OK(mapping.step(w,&step,sizeof step,&j,1,&trace,sizeof trace,1));''','''        D6KTraceV2 data{};
        const auto& trace=data.map;
        if(observe)OK(backend.step(w,&step,sizeof step,&j,1,&data,sizeof data,1));''')
sub('verify(trace,info);++passed;','verify(trace,info);prepared(data);++passed;')
sub('    CHECK(mapping.trace_bytes==','''    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof backend,&backend));
    OK(api.extension(session,D6X_EXT_POLICY,D6X_ABI_V2,sizeof policy,&policy));
    CHECK(mapping.trace_bytes==''')
sub('CHECK(passed==192&&rejected==16&&reorders&&transformed&&cross);','CHECK(passed==208&&!rejected&&reorders&&transformed&&cross==26);')
sub('routes ok accepted=%u','PATHS checked=%u accepted=%u')
sub('",passed,rejected,reorders,transformed,cross);','",checked,passed,rejected,reorders,transformed,cross);')
Path(sys.argv[2]).write_text(s)
