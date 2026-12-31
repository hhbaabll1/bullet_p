"""Extend the exact worker protocol without duplicating its scenes or thresholds."""
from pathlib import Path
import sys
src,dst=map(Path,sys.argv[1:])
s=src.read_text()
def sub(k,x):
    global s
    if s.count(k)!=1:raise ValueError(k)
    s=s.replace(k,x)
sub('#include <d6k/host.h>', '#include <d6r/host.h>\nD6RHostV2 policy{};')
sub('    return v;\n}', '''    for(int e:{26,55}){
        auto& c=add("direct_scale_"+std::to_string(e));
        auto& d=c.joint.desc;
        d.axis[0].motion=D6_LOCKED; d.allow_small_scaled_response=1;
        d.mass_scale.linear1=std::ldexp(1.f,-e);
        c.force[1].x=1;
    }
    for(auto& c:v)c.config.flags|=D6O_STORED;
    return v;
}''')
sub('    OK(sim.bind(w));','    OK(sim.bind(w));\n    OK(policy.set_stored(w,1));')
sub('    OK(host.destroy(w,j));','''    D6RTraceV2 update{};
    OK(policy.read(w,j,&update,sizeof update));
    CHECK(update.count==c.rows && update.stored);
    for(unsigned i=0;i<c.rows;++i){
        auto& x=update.rows[i];
        CHECK(x.kernel==D6R_STORED || x.kernel==D6R_SCALED);
        CHECK(x.calls==position+velocity && x.total==t.rows[i].velocity_impulse);
    }
    OK(host.destroy(w,j));''')
sub('    const auto matrix=cases(o);','''    OK(local.api.extension(local.session,D6R_EXT_HOST,D6R_ABI_V2,sizeof policy,&policy));
    const auto matrix=cases(o);''')
sub('ORACLE host=','STORED host=')
dst.write_text(s)
