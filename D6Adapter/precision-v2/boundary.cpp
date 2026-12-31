#include <d6n/host.h>
#include <d6x/host.hpp>
#include <d6a/host.hpp>
#include <btBulletDynamicsCommon.h>
#include "numeric.hpp"
#include <iostream>
#include <limits>
#include <cstring>
#include <cmath>
#define TEST(X) do{ if(!(X)){std::cerr<<"failed "<<__LINE__<<" "<<#X<<'\n';return 1;} }while(0)
int main(int argc,char** argv) {
    TEST(argc==3);
    D6XApiV2 api{};
    D6XHandle m=0,s=0;
    TEST(d6x_host_query(D6X_ABI_V2,sizeof api,&api)==0);
    TEST(!api.open(argv[1],std::strlen(argv[1]),&m));
    TEST(!api.acquire(m,D6X_ADVANCED,&s));
    D6NHostV2 num{};
    num.size=7;
    TEST(api.extension(s,D6N_EXT_HOST,0,sizeof num,&num)==D6_ABI_MISMATCH && num.size==7);
    TEST(api.extension(s,D6N_EXT_HOST,D6X_ABI_V2,sizeof num-1,&num)==D6_BUFFER_SIZE && num.size==7);
    TEST(!api.extension(s,D6N_EXT_HOST,D6X_ABI_V2,sizeof num,&num));
    TEST(num.version==D6N_ABI_V2 && num.size==sizeof(num) && num.scalar_bytes==sizeof(btScalar));
    TEST(num.batch_bytes==sizeof(D6NBatchV2) && num.joint_bytes==sizeof(D6NJointV2) && num.state_bytes==sizeof(D6NStateV2));
    const double delta=std::ldexp(1.,-32), value=1+delta;
    const double tiny=std::ldexp(1.,-149), under=std::ldexp(1.,-150);
    const double maxf=std::numeric_limits<float>::max();
    for(unsigned route=1;route<=4;++route){
        D6NContractV2 c{};
        D6NRequestV2 q{D6N_ABI_V2,sizeof q,route,D6N_CURRENT,0};
        TEST(num.contract(&q,sizeof q,&c,sizeof c)==D6_OK && c.route==route);
        TEST(c.backend==(route%2?D6X_PGS:D6X_TGS));
        TEST(c.scalar_bytes==sizeof(btScalar) && c.checkpoint_body_bytes==sizeof(btScalar));
        TEST(c.checkpoint_source_bytes==4 && c.feedback_carrier_bytes==8 && c.integration_bytes==sizeof(btScalar));
        q.profile=D6N_REQUIRE_FP32;
        TEST(num.contract(&q,sizeof q,&c,sizeof c)==(sizeof(btScalar)==4?D6_OK:D6_UNSUPPORTED));
        q.profile=D6N_REQUIRE_FP64;
        TEST(num.contract(&q,sizeof q,&c,sizeof c)==D6_UNSUPPORTED);
        q.profile=0;q.reserved=1;
        TEST(num.contract(&q,sizeof q,&c,sizeof c)==D6_INVALID);
        for(unsigned domain=0;domain<D6N_DOMAIN_COUNT;++domain){
            D6NValueV2 p{};
            TEST(!num.project(domain,value,0,&p,sizeof p));
            TEST(p.bytes==c.domain_bytes[domain] && p.bytes==(domain<=D6N_PHASE_BREAK?4:sizeof(btScalar)));
            TEST(p.represented==(p.bytes==4?1.:value) && p.rounded==(p.bytes==4));
            if(domain==D6N_DT)TEST(p.source_dt==1 && p.source_dt_rounded);
            TEST(num.project(domain,value,D6N_EXACT,&p,sizeof p)==((p.bytes==4||domain==D6N_DT)?int(D6X_RANGE):int(D6_OK)));
        }
    }
    D6NValueV2 p{};
    TEST(num.project(D6N_DOMAIN_COUNT,1,0,&p,sizeof p)==D6_INVALID);
    TEST(!num.project(D6N_RAW_ROW,-0.,1,&p,sizeof p) && std::signbit(p.represented));
    TEST(!num.project(D6N_METRIC,tiny,1,&p,sizeof p) && p.represented==tiny);
    TEST(!num.project(D6N_PARAMETER,maxf,1,&p,sizeof p) && p.represented==maxf);
    TEST(!num.project(D6N_PARAMETER,1.+std::ldexp(1.,-24),0,&p,sizeof p) && p.represented==1.);
    TEST(!num.project(D6N_PARAMETER,1.+3*std::ldexp(1.,-24),0,&p,sizeof p) && p.represented==1.+std::ldexp(1.,-22));
    TEST(num.project(D6N_DT,tiny,0,&p,sizeof p)==D6X_RANGE);
    TEST(num.project(D6N_BREAK_THRESHOLD,-1,0,&p,sizeof p)==D6X_RANGE);
    TEST(d6n::source(under)==0 && std::signbit(d6n::source(-under)) && std::isnan(d6n::source(2*maxf)));
    TEST(d6n::breakLimit(2*maxf)==maxf);
    TEST(num.project(D6N_PHASE_BREAK,2*maxf,1,&p,sizeof p)==D6X_RANGE);
    if(sizeof(btScalar)==8){
        TEST(!num.project(D6N_BREAK_THRESHOLD,2*maxf,1,&p,sizeof p) && p.represented==2*maxf);
        TEST(!num.project(D6N_PHASE_BREAK,2*maxf,0,&p,sizeof p) && p.rounded && p.represented==maxf);
        TEST(!num.project(D6N_PHASE_BREAK,under,0,&p,sizeof p) && p.rounded && p.represented==0);
    }
    for(double bad:{under,-under,std::nextafter(maxf,2*maxf),-2*maxf,std::numeric_limits<double>::infinity(),std::nan("")}){
        const double a[2]={0.,bad};float b[2]={33,44};
        TEST(api.convert(a,2,b,2)==D6X_RANGE && b[0]==33 && b[1]==44);
        p.size=7;
        TEST(num.project(D6N_FRAME,bad,0,&p,sizeof p)==D6X_RANGE && p.size==7);
    }
    TEST(!std::fesetround(FE_DOWNWARD));
    TEST(num.project(D6N_FRAME,value,0,&p,sizeof p)==D6_UNSUPPORTED && std::fegetround()==FE_DOWNWARD);
    TEST(!std::fesetround(FE_TONEAREST));
    D6InputV1 raw{};
    TEST(!api.defaults(s,&raw,sizeof raw));
    D6XJointV2 in{};
    in.version=D6X_ABI_V2;in.size=sizeof in;in.desc=raw.desc;
    in.id=UINT64_C(9007199254740993);in.bodies[1]=in.id+20;
    in.desc.frame[0].q.w=-1;in.desc.angular_target.x=-0.f;
    in.desc.axis[2].drive.acceleration=1;in.desc.extended_limits=1;
    in.desc.pyramid_limit.bounce_threshold=.625f;
    in.desc.mass_scale.angular1=.75f;in.actor_in_com[1].p.z=-3.5f;
    D6NJointV2 j{};
    TEST(!num.decode(&in,sizeof in,&j,sizeof j));
    TEST(j.desc.frame[0].q.w==-1 && std::signbit(j.desc.angular_target.x) && j.id==in.id && j.bodies[1]==in.bodies[1]);
    D6XJointV2 result{};
    TEST(!num.encode(&j,sizeof j,D6N_EXACT,&result,sizeof result));
    TEST(!std::memcmp(&result,&in,sizeof in));
    j.desc.distance_limit.restitution=under;
    TEST(num.encode(&j,sizeof j,0,&result,sizeof result)==D6X_RANGE && !std::memcmp(&result,&in,sizeof in));
    j.desc.distance_limit.restitution=0;j.version=0;
    TEST(num.encode(&j,sizeof j,0,&result,sizeof result)==D6_ABI_MISMATCH);
    D6BatchV1 batch{};
    batch.version=D6PREP_ABI_V1;batch.size=sizeof batch;batch.count=D6PREP_MAX_ROWS;
    for(unsigned i=0;i<batch.count;++i){
        auto& r=batch.rows[i];
        r.kind=i%13;r.axis=int(i)-1;r.flags=(1u<<31)|i;r.solve_hint=i+5;
        r.linear0.x=float(i+.5);r.angular1.z=-float(i+1);r.min_impulse=-float(maxf);
        r.velocity_target=std::nextafter(2.f,3.f);r.mod1=-.75f;
    }
    D6NBatchV2 wide{};
    TEST(!num.widen(&batch,sizeof batch,&wide,sizeof wide));
    TEST(wide.version==D6N_ABI_V2 && wide.size==sizeof wide && wide.count==batch.count);
    for(unsigned i=0;i<batch.count;++i){
        const auto& a=batch.rows[i];const auto& b=wide.rows[i];
        TEST(a.kind==b.kind && a.axis==b.axis && a.solve_hint==b.solve_hint && a.flags==b.flags);
        TEST(a.linear0.x==b.linear0.x && a.angular1.z==b.angular1.z && a.min_impulse==b.min_impulse);
        TEST(a.velocity_target==b.velocity_target && b.mod1==((a.flags&(D6_SPRING|D6_RESTITUTION))?a.mod1:0));
    }
    batch.count=0;batch.rows[0].mod1=std::nanf("");
    TEST(!num.widen(&batch,sizeof batch,&wide,sizeof wide) && !wide.count && !wide.rows[0].mod1);
    batch.count=1;
    TEST(!num.widen(&batch,sizeof batch,&wide,sizeof wide) && wide.count==1 && wide.rows[0].mod1==0);
    batch.rows[0].flags|=D6_RESTITUTION;
    TEST(num.widen(&batch,sizeof batch,&wide,sizeof wide)==D6X_RANGE && wide.count==1);
    batch.count=D6PREP_MAX_ROWS+1;
    TEST(num.widen(&batch,sizeof batch,&wide,sizeof wide)==D6_CAPACITY && wide.count==1);
    {
        btDefaultCollisionConfiguration config;
        btCollisionDispatcher dispatcher(&config);
        btDbvtBroadphase broad;
        btPhysXArticulationConstraintSolver solver;
        d6x::TreeWorld tree(&dispatcher,&broad,solver,&config);
        TEST(!tree.bind(s));
        TEST(tree.step(btScalar(tiny))==D6_INVALID);
        TEST(tree.step(btScalar(0))==D6_INVALID);
        if(sizeof(btScalar)==8)TEST(tree.step(btScalar(maxf)*btScalar(2))==D6_INVALID);
    }
    TEST(!api.release(s) && !api.close(m));
    std::cout<<"CONTRACT PASS width="<<sizeof(btScalar)<<" routes=4 domains="<<D6N_DOMAIN_COUNT<<" rows="<<D6PREP_MAX_ROWS<<'\n';
    return 0;
}
