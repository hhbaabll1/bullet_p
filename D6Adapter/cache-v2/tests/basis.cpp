// Public policy contract. Synthetic shape tests follow the domain of
// PGSPreparedBasisChangeTest in the original bridge. No solver or shader
// is claimed to produce these synthetic layouts. The expected phase totals
// below are analytic, independent of the converter's QR and matrix inverse.
#include <d6x/api.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using Plan=D6PolicyPlanV1;
using Context=D6ReuseContextV1;
using Cache=D6CacheV1;
using Candidate=D6CandidateV1;
using Vec=std::array<float,D6PREP_MAX_ROWS>;
constexpr unsigned mixed=D6_REUSE_ALLOW_MIXED;
constexpr unsigned prepared=mixed|D6_REUSE_ALLOW_PREPARED;
constexpr unsigned change=prepared|D6_REUSE_ALLOW_BASIS_CHANGE;
constexpr unsigned moving=D6_REUSE_ALLOW_MOVING;
constexpr unsigned both=moving|D6_REUSE_ALLOW_MOVING_MIXED;
const char* label="load";
D6XApiV2 api{};
D6XPolicyV2 policy{};
D6XHandle session=0;
std::FILE* report=nullptr;
int shapes=0,accepted=0,rejected=0,flagTests=0,qr=0,inverted=0;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) CHECK((x)==D6_OK)

Context context(unsigned flags){
    Context c{};
    c.version=D6PREP_ABI_V1;c.size=sizeof c;
    c.owner=(UINT64_C(1)<<37)+17;c.epoch=19;c.revision=31;c.substep=55;
    c.dt=.125f;c.position_iterations=3;c.velocity_iterations=2;c.flags=flags;
    return c;
}
void reasonCheck(D6ReuseResult value,D6ReuseResult expected){
    if(value!=expected)throw std::runtime_error("reuse status "+std::to_string(value)+
        " expected "+std::to_string(expected));
}
Cache capture(const Plan& p,Context c,const Vec& pos,const Vec& vel,
              D6ReuseResult expect=D6_REUSE_READY){
    Cache out,before;
    std::memset(&out,0x5a,sizeof out);std::memcpy(&before,&out,sizeof out);
    D6ReuseResult why=-1;
    OK(policy.capture(session,&p,sizeof p,&c,sizeof c,
        c.flags&D6_REUSE_SINGLE_STAGE?nullptr:pos.data(),vel.data(),p.active.count,&out,sizeof out,&why));
    reasonCheck(why,expect);
    if(why!=D6_REUSE_READY){
        CHECK(!std::memcmp(&before,&out,sizeof out));
        ++rejected;
        std::fprintf(report,"%s,capture,%u,%u,%u,%d,0,0,0,0,0,0,0\n",
            label,p.source.count,p.active.count,c.flags,why);
        return {};
    }
    CHECK(out.valid && out.context.substep==c.substep && out.prepared==(p.active.count<p.source.count));
    for(unsigned j=0;j<p.source.count;++j){
        double x=0,v=0;
        for(unsigned i=0;i<p.active.count;++i){
            if(!(c.flags&D6_REUSE_SINGLE_STAGE))x+=double(p.weights[i][j])*pos[i];
            v+=double(p.weights[i][j])*vel[i];
        }
        CHECK(out.source_position[j]==x && out.source_velocity[j]==v);
    }
    return out;
}
Candidate predict(const Cache& h,const Plan& p,Context c,D6ReuseResult expect=D6_REUSE_READY){
    ++c.substep;
    Candidate out,before;
    std::memset(&out,0xa5,sizeof out);std::memcpy(&before,&out,sizeof out);
    D6ReuseResult why=-1;
    OK(policy.predict(session,&h,sizeof h,&p,sizeof p,&c,sizeof c,&out,sizeof out,&why));
    reasonCheck(why,expect);
    if(why!=D6_REUSE_READY){
        CHECK(!std::memcmp(&before,&out,sizeof out));++rejected;out={};
    }else{
        CHECK(out.count==p.active.count && out.substep==c.substep);
        ++accepted;
        for(unsigned i=out.count;i<D6PREP_MAX_ROWS;++i)CHECK(!out.position[i] && !out.velocity[i]);
    }
    std::fprintf(report,"%s,predict,%u,%u,%u,%d,%u,%u,%u,%u,%.9g,%u,%u\n",label,p.source.count,
        p.active.count,c.flags,why,out.basis_inverted,out.prepared_rows_reused,
        out.prepared_basis_changed,out.moving_basis_predicted,
        out.basis_inverted?out.basis_condition:out.prepared_basis_condition,
        out.position_clamped,out.velocity_clamped);
    return out;
}
D6MetricV1 metric(){
    D6MetricV1 m{};
    m.inverse_mass[1]=1;m.local[1]={1,1,1};
    m.inertia[1][0]=m.root[1][0]={1,0,0};
    m.inertia[1][1]=m.root[1][1]={0,1,0};
    m.inertia[1][2]=m.root[1][2]={0,0,1};
    return m;
}
// Compose a single weighted source column, including both Jacobians and RHS.
void column(Plan& p,unsigned i,unsigned j,float w){
    p.origin[i]=int(j);p.index[i]=j;
    for(auto& x:p.weights[i])x=0;
    p.weights[i][j]=w;
    auto& v=p.active.rows[i];
    v=p.source.rows[j];
    for(auto* a:{&v.linear0,&v.linear1,&v.angular0,&v.angular1}){
        a->x*=w;a->y*=w;a->z*=w;
    }
    v.geometric_error*=w;v.velocity_target*=w;
}
Plan synthetic(unsigned n,unsigned m){
    Plan p{};
    p.version=D6PREP_ABI_V1;p.size=sizeof p;p.mode=D6_PRE_ORTHOGONAL;
    p.limits_are_forces=1;p.metric=metric();
    p.source.version=D6PREP_ABI_V1;p.source.size=sizeof p.source;p.source.count=n;
    p.source.mass_scale={1,1,1,1};
    for(unsigned i=0;i<n;++i){
        auto& v=p.source.rows[i];
        v.kind=i/6;v.axis=int(i%6);
        v.linear0={float(i+1),-.25f,.5f};v.angular0={.25f,.125f*i,1};
        v.linear1={.125f*i,2,-.25f};v.angular1={.5f,-.125f*i,.25f};
        v.geometric_error=.125f*(i+1);v.velocity_target=.25f*i;
        v.min_impulse=-4096;v.max_impulse=4096;v.flags=D6_OUTPUT_FORCE;
    }
    p.active=p.source;p.active.count=m;
    for(unsigned i=0;i<m;++i)column(p,i,i,1);
    return p;
}
void dimensions(){
    const auto c=context(change);
    for(unsigned n=0;n<=D6PREP_MAX_ROWS;++n)for(unsigned m=0;m<=n;++m)for(int reverse:{0,1}){
        label=reverse?"shape_reverse":"shape_forward";
        auto full=synthetic(n,n),target=synthetic(n,m);
        Vec pos{},vel{},wantP{},wantV{};
        for(unsigned i=0;i<m;++i){
            const unsigned j=reverse?n-1-i:i;
            const float w=(i%2?-1.f:1.f)*(i%3==0?.5f:i%3==1?1.f:2.f);
            column(target,i,j,w);
            wantP[i]=.125f*(i+1)*(i%2?-1.f:1.f);wantV[i]=-.0625f*(i+1);
            pos[j]=wantP[i]*w;vel[j]=wantV[i]*w;
        }
        const auto old=capture(full,c,pos,vel);
        const auto seed=predict(old,target,c);
        CHECK(!seed.position_clamped && !seed.velocity_clamped && !seed.prepared_rows_reused);
        if(m<n){CHECK(seed.prepared_basis_changed && seed.prepared_basis_condition<=256);++qr;}
        else {CHECK(seed.basis_inverted && seed.basis_condition<=256);++inverted;}
        for(unsigned i=0;i<m;++i)CHECK(seed.position[i]==wantP[i] && seed.velocity[i]==wantV[i]);
        if(m<n){
            auto compact=capture(target,c,wantP,wantV);
            label="unchanged_prepared";
            const auto direct=predict(compact,target,c);
            CHECK(direct.prepared_rows_reused && !direct.prepared_basis_changed);
            for(unsigned i=0;i<m;++i)CHECK(direct.position[i]==wantP[i] && direct.velocity[i]==wantV[i]);
            label="expand";
            auto expanded=predict(compact,full,c);
            CHECK(expanded.prepared_basis_changed && !expanded.prepared_rows_reused);
            for(unsigned i=0;i<n;++i)CHECK(expanded.position[i]==pos[i] && expanded.velocity[i]==vel[i]);
        }
        ++shapes;
    }
    CHECK(shapes==462 && qr==420 && inverted==42);
}

void boundaries(){
    const Vec x{1,.5f},v{-2,.75f};
    auto c=context(change);
    const auto a=synthetic(3,3);
    const auto h=capture(a,c,x,v);
    auto b=synthetic(3,2);
    label="oblique_qr";
    // T^t(p,q) = (p + .5 q,q,0). Both phase histories lie in its image.
    auto oblique=b;
    auto& dst=oblique.active.rows[1];const auto& src=oblique.source.rows[0];
    auto add=[](auto& d,const auto& s){d.x+=.5f*s.x;d.y+=.5f*s.y;d.z+=.5f*s.z;};
    add(dst.linear0,src.linear0);add(dst.linear1,src.linear1);
    add(dst.angular0,src.angular0);add(dst.angular1,src.angular1);
    dst.geometric_error+=.5f*src.geometric_error;dst.velocity_target+=.5f*src.velocity_target;
    oblique.weights[1][0]=.5f;
    const auto z=predict(capture(a,c,Vec{2,2},Vec{0,-2}),oblique,c);
    CHECK(z.prepared_basis_changed && z.position[0]==1 && z.position[1]==2 &&
          z.velocity[0]==1 && z.velocity[1]==-2);
    label="condition_256";column(b,1,1,1.f/256);
    auto y=predict(h,b,c);CHECK(y.prepared_basis_condition==256 && y.velocity[1]==192);
    label="condition_below";column(b,1,1,std::nextafter(1.f/256,1.f));
    CHECK(predict(h,b,c).prepared_basis_condition<256);
    label="condition_above";column(b,1,1,std::nextafter(1.f/256,0.f));
    predict(h,b,c,D6_REUSE_ILL_CONDITIONED_TRANSFORM);
    label="rank_loss";column(b,1,1,0);predict(h,b,c,D6_REUSE_SINGULAR_TRANSFORM);
    b=synthetic(3,2);
    label="empty_image";predict(h,synthetic(3,0),c,D6_REUSE_TRANSFORM_MISMATCH);
    label="outside_position";Vec outside{1,1,.25f};
    predict(capture(a,c,outside,v),b,c,D6_REUSE_TRANSFORM_MISMATCH);
    label="outside_velocity";predict(capture(a,c,x,outside),b,c,D6_REUSE_TRANSFORM_MISMATCH);
    label="layout_gate";
    auto no=context(prepared);
    predict(capture(b,no,x,v),a,no,D6_REUSE_PREPARED_LAYOUT_CHANGED);
    auto denied=context(mixed);
    predict(capture(a,denied,x,v),b,denied,D6_REUSE_UNSUPPORTED_TRANSFORM);
    label="source_order";
    auto swap=b;
    std::swap(swap.source.rows[0],swap.source.rows[1]);
    column(swap,0,0,1);column(swap,1,1,1);
    auto result=predict(capture(b,c,x,v),swap,c);
    CHECK(result.prepared_basis_changed && result.position[1]==x[0] && result.velocity[0]==v[1]);
    label="same_and_changed_clamp";
    auto full=a;
    full.source.rows[0].flags|=D6_DRIVE_LIMIT;column(full,0,0,1);
    b.source.rows[0].flags|=D6_DRIVE_LIMIT;column(b,0,0,1);
    auto limited=b;
    limited.source.rows[0].min_impulse=-2;limited.source.rows[0].max_impulse=4;
    column(limited,0,0,1);
    for(const auto* old:{&full,&b}){
        auto clamped=predict(capture(*old,c,x,v),limited,c);
        CHECK(clamped.position_clamped==1 && clamped.velocity_clamped==1);
        CHECK(clamped.position[0]==.5f && clamped.velocity[0]==-.25f);
        CHECK(clamped.prepared_rows_reused==unsigned(old==&b));
    }
    capture(limited,c,x,v,D6_REUSE_INVALID_INPUT);
    label="moving_prepared_gate";
    auto movingNo=context(prepared|both);
    predict(capture(b,movingNo,x,v),b,movingNo,D6_REUSE_UNSUPPORTED_TRANSFORM);
    auto movingYes=context(change|both);
    auto moved=b;
    moved.source.rows[0].linear1.x+=1;column(moved,0,0,1);
    y=predict(capture(b,movingYes,x,v),moved,movingYes);
    CHECK(y.prepared_basis_changed && y.moving_basis_predicted && y.position[0]==x[0]);
}

Plan build(const D6InputV1& d,unsigned mode,bool compact=false){
    D6BatchV1 batch{};
    OK(api.prepare(session,&d,sizeof d,&batch,sizeof batch,D6PREP_MAX_ROWS));
    if(compact){
        CHECK(batch.count==3);
        // Controlled exact dependency on X, then X+Y. The production
        // compactor must still certify and remove the middle equality.
        batch.rows[1].linear0=batch.rows[1].linear1={2,0,0};
        batch.rows[2].linear0=batch.rows[2].linear1={1,1,0};
    }
    auto mass=metric();
    Plan p{};
    OK(policy.transform(session,&batch,sizeof batch,&mass,sizeof mass,mode,compact,1,&p,sizeof p));
    return p;
}
void movement(){
    D6InputV1 d{};OK(api.defaults(session,&d,sizeof d));
    d.desc.axis[0].motion=d.desc.axis[1].motion=D6_LOCKED;
    d.desc.frame[1].p={1,1,0};
    auto rotated=d;rotated.body[1].q={1,0,0,0};
    const Vec x{1,2},v{2,-4};
    for(unsigned mode=0;mode<=D6_PRE_IMPROVED_SLERP;++mode){
        auto a=build(d,mode),b=build(rotated,mode);
        CHECK(a.active.count==2 && b.active.count==2);
        bool hard=mode>=D6_PRE_ORTHOGONAL;
        label="fixed_basis";
        const auto off=context(hard?mixed:0);
        predict(capture(a,off,x,v),b,off,D6_REUSE_BASIS_CHANGED);
        if(hard){
            label="mixed_gate";
            capture(a,context(0),x,v,D6_REUSE_UNSUPPORTED_PREPROCESSING);
            auto gate=context(moving|mixed);
            predict(capture(a,gate,x,v),b,gate,D6_REUSE_UNSUPPORTED_TRANSFORM);
            CHECK(a.weights[1][0]==.5f && b.weights[1][0]==-.5f);
        }
        label=hard?"moving_mixed":"moving";
        auto on=context(hard?both|mixed:moving);
        auto cache=capture(a,on,x,v);
        auto y=predict(cache,b,on);
        CHECK(y.moving_basis_predicted && y.basis_inverted==hard);
        CHECK(y.position[0]==(hard?3:1) && y.position[1]==2);
        CHECK(y.velocity[0]==(hard?-2:2) && y.velocity[1]==-4);
        auto mass=b;mass.metric.local[1].x=2;
        predict(cache,mass,on,D6_REUSE_MASS_CHANGED);
        mass=b;mass.metric.inertia[1][0].x=2;
        CHECK(predict(cache,mass,on).moving_basis_predicted);
    }
    label="production_compactor";
    d.desc.frame[1].p={};d.desc.axis[2].motion=D6_LOCKED;
    auto compact=build(d,D6_PRE_ORTHOGONAL,true);
    CHECK(compact.source.count==3 && compact.active.count==2 && compact.omitted==2);
    auto c=context(change);
    CHECK(predict(capture(compact,c,x,v),compact,c).prepared_rows_reused);
}

void invalidation(){
    const Vec x{1,2},v{2,-4};
    auto p=synthetic(3,3);p.mode=D6_PRE_LEGACY;
    const auto c=context(0);
    auto h=capture(p,c,x,v);
    label="all_policy_bits";
    for(unsigned bit=0;bit<=16;++bit){
        auto altered=c;altered.flags=1u<<bit;
        predict(h,p,altered,D6_REUSE_SOLVER_POLICY_CHANGED);++flagTests;
    }
    auto single=context(D6_REUSE_SINGLE_STAGE);
    auto ss=predict(capture(p,single,x,v),p,single);
    CHECK(ss.position[0]==0 && ss.velocity[0]==2);
    label="provenance";
    predict({},p,c,D6_REUSE_NO_HISTORY);
    auto ctx=c;ctx.owner+=UINT64_C(1)<<32;predict(h,p,ctx,D6_REUSE_IDENTITY_CHANGED);
    ctx=c;++ctx.epoch;predict(h,p,ctx,D6_REUSE_IDENTITY_CHANGED);
    ctx=c;++ctx.revision;predict(h,p,ctx,D6_REUSE_PARAMETERS_CHANGED);
    ctx=c;++ctx.substep;predict(h,p,ctx,D6_REUSE_NONCONSECUTIVE_STEP);
    ctx=c;ctx.dt*=2;predict(h,p,ctx,D6_REUSE_TIME_STEP_CHANGED);
    ctx=c;++ctx.position_iterations;predict(h,p,ctx,D6_REUSE_SOLVER_POLICY_CHANGED);
    ctx=c;++ctx.velocity_iterations;predict(h,p,ctx,D6_REUSE_SOLVER_POLICY_CHANGED);
    auto changed=p;changed.limits_are_forces=0;
    predict(h,changed,c,D6_REUSE_SOLVER_POLICY_CHANGED);
    changed=p;changed.mode=D6_PRE_SORT;predict(h,changed,c,D6_REUSE_SOLVER_POLICY_CHANGED);
    changed=p;changed.metric.inverse_mass[1]=2;predict(h,changed,c,D6_REUSE_MASS_CHANGED);
    changed=p;changed.source.mass_scale.linear0=0;changed.active.mass_scale=changed.source.mass_scale;
    predict(h,changed,c,D6_REUSE_MASS_CHANGED);
    changed=p;changed.source.rows[0].kind=D6_ROW_DISTANCE;column(changed,0,0,1);
    predict(h,changed,c,D6_REUSE_TOPOLOGY_CHANGED);
    changed=p;changed.source.rows[0].velocity_target+=1;column(changed,0,0,1);
    predict(h,changed,c,D6_REUSE_ROW_SEMANTICS_CHANGED);
    changed=p;changed.source.rows[0].kind=D6_ROW_UPPER;column(changed,0,0,1);
    auto edge=capture(changed,c,x,v);
    changed.source.rows[0].geometric_error=0;column(changed,0,0,1);
    predict(edge,changed,c,D6_REUSE_LIMIT_STATE_CHANGED);

    label="tamper";
    auto corrupt=h;corrupt.source_position[0]+=1;predict(corrupt,p,c,D6_REUSE_INVALID_INPUT);
    corrupt=h;corrupt.velocity[0]+=1;predict(corrupt,p,c,D6_REUSE_INVALID_INPUT);
    changed=p;changed.origin[0]=changed.origin[1];predict(h,changed,c,D6_REUSE_INVALID_INPUT);
    changed=p;changed.weights[0][0]=std::numeric_limits<float>::infinity();
    predict(h,changed,c,D6_REUSE_INVALID_INPUT);
    auto full=synthetic(3,3);auto mixedContext=context(change);
    auto old=capture(full,mixedContext,x,v);
    auto bad=synthetic(3,2);bad.active.rows[0].angular1.y+=.5f;
    predict(old,bad,mixedContext,D6_REUSE_TRANSFORM_MISMATCH);
    bad=synthetic(3,2);bad.active.rows[0].geometric_error+=.5f;
    predict(old,bad,mixedContext,D6_REUSE_TRANSFORM_MISMATCH);

    label="request_validation";
    Candidate out,before;
    std::memset(&out,0x5a,sizeof out);std::memcpy(&before,&out,sizeof out);
    D6ReuseResult why=-1;
    ctx=c;ctx.flags=1u<<17;
    CHECK(policy.predict(session,&h,sizeof h,&p,sizeof p,&ctx,sizeof ctx,
        &out,sizeof out,&why)==D6_INVALID);
    CHECK(policy.predict(session,&h,sizeof h,&p,sizeof p,&c,sizeof c,
        &out,sizeof out-1,&why)==D6_BUFFER_SIZE);
    CHECK(why==-1 && !std::memcmp(&out,&before,sizeof out));
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);report=std::fopen(argv[2],"w");CHECK(report);
    std::fprintf(report,"fixture,action,source,active,flags,reason,inverted,direct,changed,moving,condition,position_mask,velocity_mask\n");
    D6XHandle module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_POLICY,D6X_ABI_V2,sizeof policy,&policy));
    dimensions();boundaries();movement();invalidation();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(report) && std::fclose(report)==0);
    std::printf("BASIS PASS shapes=%d qr=%d square=%d flags=%d accepted=%d rejected=%d\n",
        shapes,qr,inverted,flagTests,accepted,rejected);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"basis fixture=%s shape=%d accepted=%d rejected=%d: %s\n",
        label,shapes,accepted,rejected,e.what());return 1;
}
