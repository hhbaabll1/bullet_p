// Independent, exactly representable cache fixtures. The rectangular layouts
// exercise the converter directly; they do not claim a shader emits those rows.
#include <d6w/host.h>
#include <d6x/host.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using Plan=D6PolicyPlanV1;
using Case=D6WReplayV2;
using Trace=D6WTraceV2;
D6XApiV2 api{};
D6WHostV2 warm{};
D6XHandle session{};
unsigned accepted=0,rejected=0,mode=0;
const char* fixture="startup";
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" "+#x);}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " status="+std::to_string(rc_));}while(0)

// All source and active rows have a unique semantic (kind,axis). A compact
// last row models the already-authorized omission of a hard equality.
void column(Plan& p,unsigned i,float weight){
    p.origin[i]=int(i);p.index[i]=i;
    for(auto& a:p.weights[i])a=0;
    p.weights[i][i]=weight;
    auto& v=p.active.rows[i];
    v=p.source.rows[i];
    for(auto* a:{&v.linear0,&v.linear1,&v.angular0,&v.angular1}){
        a->x*=weight;a->y*=weight;a->z*=weight;
    }
    v.geometric_error*=weight;v.velocity_target*=weight;
    p.response[i]=p.unscaled[i]=weight*weight;
    p.classification[i]=weight==0?D6_RESPONSE_EXACT_ZERO:D6_RESPONSE_REGULAR;
}
Plan make(unsigned n,unsigned m){
    Plan p{};
    p.version=D6PREP_ABI_V1;p.size=sizeof p;p.mode=D6_PRE_ORTHOGONAL;p.limits_are_forces=1;
    auto& metric=p.metric;
    metric.inverse_mass[1]=1;metric.local[1]={1,1,1};
    metric.inertia[1][0]=metric.root[1][0]={1,0,0};
    metric.inertia[1][1]=metric.root[1][1]={0,1,0};
    metric.inertia[1][2]=metric.root[1][2]={0,0,1};
    auto& src=p.source;
    src.version=D6PREP_ABI_V1;src.size=sizeof src;src.count=n;src.mass_scale={1,1,1,1};
    for(unsigned i=0;i<n;++i){
        auto& v=src.rows[i];
        v.kind=i/6;v.axis=int(i%6);v.solve_hint=2048; // PxConstraintSolveHint::eEQUALITY
        v.linear0=v.linear1={float(i+1),.25f,.5f};v.angular0=v.angular1={.25f,.125f*i,1};
        v.max_impulse=std::numeric_limits<float>::max();v.min_impulse=-v.max_impulse;
        v.flags=D6_OUTPUT_FORCE;
        if(i>=m)p.omitted|=1u<<i;
    }
    p.active=src;p.active.count=m;
    for(unsigned i=0;i<m;++i)column(p,i,1);
    return p;
}
// T^t (p,q) = (p + q / 2, q). Works in both the square and the 3x2 case.
void oblique(Plan& p){
    auto& dst=p.active.rows[1];
    const auto& src=p.source.rows[0];
    auto add=[](auto& d,const auto& s){d.x+=.5f*s.x;d.y+=.5f*s.y;d.z+=.5f*s.z;};
    add(dst.linear0,src.linear0);add(dst.linear1,src.linear1);
    add(dst.angular0,src.angular0);add(dst.angular1,src.angular1);
    p.weights[1][0]=.5f;
}
Case pair(const Plan& old,const Plan& current){
    Case x{};x.version=D6W_ABI_V2;x.size=sizeof x;x.policy=mode;
    x.before=old;x.after=current;x.dt=.125;
    auto& c=x.old_context;
    c.version=D6PREP_ABI_V1;c.size=sizeof c;c.dt=float(x.dt);
    c.owner=123;c.epoch=2;c.revision=5;c.substep=13;
    c.position_iterations=4;c.velocity_iterations=1;
    c.flags=D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_PREPARED|D6_REUSE_ALLOW_BASIS_CHANGE|D6_REUSE_WARM_START;
    x.next_context=c;++x.next_context.substep;
    auto& r=x.total;
    r.version=D6P_ABI_V2;r.size=sizeof r;r.count=old.active.count;
    r.phases=D6P_POSITION|D6P_VELOCITY;
    for(unsigned i=0;i<r.count;++i)r.backend_to_active[i]=i;
    return x;
}
Trace replay(const Case& x,D6ReuseResult expected=D6_REUSE_READY){
    Trace t{},frozen{};
    std::memset(&t,0xa5,sizeof t);std::memcpy(&frozen,&t,sizeof t);
    D6ReuseResult why=-1;
    OK(warm.replay(session,&x,sizeof x,&t,sizeof t,&why));
    if(why!=expected)throw std::runtime_error("why="+std::to_string(why)+" expected="+std::to_string(expected));
    if(expected!=D6_REUSE_READY){
        CHECK(std::memcmp(&t,&frozen,sizeof t)==0);
        ++rejected;return {};
    }
    ++accepted;
    return t;
}
void exercise(){
    const double lo=1,hi=std::nextafter(lo,2.);
    CHECK(hi!=lo && float(hi)==float(lo));
    const double h=mode==D6J_SOURCE32?lo:hi;
    const auto full=make(3,3),rect=make(3,2);
    fixture="adjacent and backend permutation";
    auto x=pair(full,full);
    std::swap(x.total.backend_to_active[0],x.total.backend_to_active[1]);
    x.total.total[1][0]=hi;x.total.total[1][1]=lo;
    x.total.total[2][0]=-lo;x.total.total[2][1]=-hi;
    auto z=replay(x);
    CHECK(z.active[1][0]==lo && z.active[1][1]==h && z.active[2][0]==-h);
    CHECK(z.source[1][1]==h && z.source[2][0]==-h);
    CHECK(z.candidate[0][0]==lo && z.candidate[0][1]==h);
    CHECK(z.candidate[1][0]==-h && z.candidate[1][1]==-lo);

    fixture="single velocity";
    x=pair(full,full);
    x.old_context.flags|=D6_REUSE_SINGLE_STAGE;x.next_context.flags=x.old_context.flags;
    x.total.phases=D6P_SINGLE;x.total.total[0][1]=-hi;
    z=replay(x);
    CHECK(z.source[0][1]==-h && !z.candidate[0][1] && z.candidate[1][1]==-h);
    fixture="source semantic permutation";
    auto perm=rect;
    std::swap(perm.source.rows[0],perm.source.rows[1]);
    column(perm,0,1);column(perm,1,1);
    x=pair(rect,perm);x.total.total[1][0]=hi;x.total.total[2][1]=-2*hi;
    z=replay(x);
    CHECK(z.candidate[0][1]==h && z.candidate[1][0]==-2*h);

    fixture="square inverse and rectangular QR";
    for(unsigned n:{2u,3u}){
        auto target=make(n,2);oblique(target);
        x=pair(make(n,n),target);
        x.total.total[1][0]=2*hi;x.total.total[1][1]=2*hi;x.total.total[2][1]=-2*hi;
        z=replay(x);
        CHECK(z.candidate[0][0]==h && z.candidate[0][1]==2*h);
        CHECK(z.candidate[1][0]==h && z.candidate[1][1]==-2*h);
    }
    fixture="same layout, filtered before T transpose";
    auto mixed=rect;
    mixed.source.rows[1].flags=0;column(mixed,1,1);oblique(mixed);
    x=pair(mixed,mixed);
    x.total.total[1][0]=hi;x.total.total[1][1]=2*hi;x.total.total[2][1]=-2*hi;
    z=replay(x);
    CHECK(z.source[1][0]==2*h && z.source[1][1]==2*h && z.source[2][0]==-h);
    CHECK(z.filtered[1][0]==h && !z.filtered[1][1] && !z.filtered[2][0]);
    CHECK(z.candidate[0][0]==h && z.candidate[0][1]==2*h && z.candidate[1][1]==-2*h);
    fixture="expand rectangular to square";
    x.after=full;x.after.source.rows[1].flags=0;column(x.after,1,1);
    z=replay(x);
    CHECK(z.candidate[0][0]==2*h && z.candidate[0][1]==2*h && !z.candidate[0][2]);
    CHECK(z.candidate[1][0]==-h && z.candidate[1][1]==-2*h);
    fixture="column space exclusion";
    x=pair(full,rect);
    x.total.total[1][2]=.5;
    replay(x,D6_REUSE_TRANSFORM_MISMATCH);
    x.total.total[1][2]=0;x.total.total[2][2]=-.5;
    replay(x,D6_REUSE_TRANSFORM_MISMATCH);

    fixture="condition threshold and singularity";
    for(unsigned m:{2u,3u}){
        x=pair(full,make(3,m));
        x.total.total[1][1]=hi;x.total.total[2][1]=-.75;
        column(x.after,1,1.f/256);
        z=replay(x);CHECK(z.candidate[0][1]==256*h && z.candidate[1][1]==-192);
        column(x.after,1,std::nextafter(1.f/256,0.f));
        replay(x,D6_REUSE_ILL_CONDITIONED_TRANSFORM);
        column(x.after,1,0);
        replay(x,D6_REUSE_SINGULAR_TRANSFORM);
    }
    fixture="clamp each phase and enforce policy";
    for(unsigned m:{2u,3u}){
        x=pair(make(3,m),rect);
        for(auto* p:{&x.before,&x.after}){
            p->source.rows[0].flags|=D6_DRIVE_LIMIT;
            p->source.rows[0].min_impulse=-4096;p->source.rows[0].max_impulse=4096;
            column(*p,0,1);
        }
        x.after.source.rows[0].min_impulse=-2;x.after.source.rows[0].max_impulse=4;column(x.after,0,1);
        x.total.total[1][0]=hi;x.total.total[2][0]=-hi;
        z=replay(x);CHECK(z.candidate[0][0]==.5 && z.candidate[1][0]==-.25);
    }
    fixture="nonconsecutive and policy rejection";
    x=pair(full,rect);++x.next_context.substep;
    replay(x,D6_REUSE_NONCONSECUTIVE_STEP);
    --x.next_context.substep;x.next_context.flags^=D6_REUSE_ALLOW_BASIS_CHANGE;
    replay(x,D6_REUSE_SOLVER_POLICY_CHANGED);
    fixture="position limit side";
    x=pair(full,full);
    for(auto* p:{&x.before,&x.after}){
        p->source.rows[0].kind=D6_ROW_UPPER;
        p->source.rows[0].geometric_error=p==&x.before?1.f:-1.f;column(*p,0,1);
    }
    replay(x,D6_REUSE_LIMIT_STATE_CHANGED);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    D6XHandle module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    for(unsigned p:{D6J_SOURCE32,D6J_MIXED64,D6J_HOST64}){
        if(p!=D6J_SOURCE32 && warm.scalar_bytes==4)continue;
        mode=p;accepted=rejected=0;
        exercise();
        CHECK(accepted==11 && rejected==9);
        std::printf("FP7 BASIS PASS host=%u policy=%u accepted=%u rejected=%u\n",
                    warm.scalar_bytes,p,accepted,rejected);
    }
    OK(api.release(session));OK(api.close(module));
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP7 BASIS FAIL policy=%u fixture=%s accepted=%u rejected=%u %s\n",
                 mode,fixture,accepted,rejected,e.what());
    return 1;
}
