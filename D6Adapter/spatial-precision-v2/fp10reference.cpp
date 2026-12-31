// Independent finite-budget, no-rotation X spring system. Host results are
// compared only after advancing the model. The only solver input to the
// model is the current sweep permutation (no state, coefficients or seeds).
#include <d6z/host.h>
#include <d6v/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using R=long double;
using H=D6XHandle;
static_assert(sizeof(btScalar)==8 && std::numeric_limits<R>::digits>53,
              "requires Host_double and an independent extended precision reference");
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6VHostV2 motion{};
D6WHostV2 warm{};
D6ZHostV2 spatial{};
H session=0;
FILE* csv=nullptr;
constexpr R h=1.L/128;
constexpr int frames=40;
constexpr float speed=.05f;
float load(int i){return .005f*(1+i%3);}

struct Model {
    // Displacements from initial X. The integer separation at t=0 cancels
    // exactly against A's local anchor, including the fixed-root islands.
    std::vector<R> x,v,invMass,gap,lambdaP,lambdaV,vP;
    bool chain,scaled;
    int n;
    Model(int count,bool linked,bool scale):x(count+1),v(count+1),invMass(count+1),
        gap(count+1),lambdaP(count+1),lambdaV(count+1),vP(count+1),
        chain(linked),scaled(scale),n(count){
        for(int i=1;i<=n;++i){v[i]=speed;invMass[i]=1.L/(1+i%3);}
    }
    int parent(int i)const{return chain?i-1:0;}
    void advance(const std::vector<int>& order,bool restart){
        for(int i=1;i<=n;++i){
            gap[i]=x[i]-x[parent(i)];
            v[i]+=h*R(load(i))*invMass[i];
        }
        const auto freeVelocity=v;
        auto seed=[&](const std::vector<R>& previous){
            for(int i:order){
                const int j=parent(i);
                v[j]+=previous[i]*invMass[j]*(scaled?.5L:1.L);
                v[i]-=previous[i]*invMass[i]*(scaled?2.L:1.L);
            }
        };
        if(restart)seed(lambdaP);
        else std::fill(lambdaP.begin(),lambdaP.end(),0.L);
        // Implicit spring evaluated with the current endpoint velocities.
        // The response denominator is derived directly from the two masses.
        auto sweep=[&](std::vector<R>& lambda){
            for(int i:order){
                const int j=parent(i);
                const R mA=invMass[j]*(scaled?.5L:1.L);
                const R mB=invMass[i]*(scaled?2.L:1.L);
                const R a=h*(5.L*h+1.5L);
                const R dl=(h*5.L*gap[i]-a*(v[j]-v[i])-lambda[i])/(1.L+a*(mA+mB));
                const R next=std::max(-h,std::min(h,lambda[i]+dl));
                v[j]+=mA*(next-lambda[i]);
                v[i]-=mB*(next-lambda[i]);
                lambda[i]=next;
            }
        };
        for(int k=0;k<4;++k)sweep(lambdaP);
        vP=v;
        if(restart){v=freeVelocity;seed(lambdaV);}
        else lambdaV=lambdaP;
        sweep(lambdaV);
        for(int i=1;i<=n;++i)x[i]+=h*vP[i];
    }
};

struct Peak {
    R value=0;
    void add(R expected,R measured){
        CHECK(std::isfinite(expected) && std::isfinite(measured));
        value=std::max(value,std::abs(expected-measured));
    }
};
struct Sample {
    double gap,positionImpulse,velocityImpulse,motionVelocity;
};
void trial(unsigned policy,int n,bool chain,bool scaled,bool restart,int shift){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btBoxShape shape(btVector3(.1f,.1f,.1f));
    std::vector<std::unique_ptr<btRigidBody>> bodies;
    d6x::World world(&dispatcher,&broad,&cfg);
    H w=0;
    OK(world.bind(w));world.setGravity(btVector3(0,0,0));
    auto& si=world.getSolverInfo();
    si.m_numIterations=5;si.m_splitImpulse=false;si.m_solverMode=SOLVER_SIMD;
    si.m_leastSquaresResidualThreshold=-1;
    std::vector<H> ids(n+1),joints(n+1);
    Model oracle(n,chain,scaled);
    for(int i=0;i<=n;++i){
        const btScalar m=i?1+i%3:0;
        bodies.emplace_back(new btRigidBody(m,nullptr,&shape,btVector3(m,2*m,4*m)));
        auto& body=*bodies.back();
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        auto t=btTransform::getIdentity();t.setOrigin(btVector3(shift+i,0,0));
        body.setCenterOfMassTransform(t);body.setInterpolationWorldTransform(t);
        if(i)body.setLinearVelocity(btVector3(speed,0,0));
        world.addRigidBody(&body,0,0);OK(world.track(body,ids[i]));
    }
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    for(int i=1;i<=n;++i){
        D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=1000+i;q.backend=D6X_PGS;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
        q.bodies[0]=ids[oracle.parent(i)];q.bodies[1]=ids[i];
        q.desc=input.desc;q.desc.preprocessing=D6_PRE_LEGACY;
        q.desc.frame[0].p={float(i-oracle.parent(i)),0,0};
        q.desc.frame[1].p={0,0,0};
        q.desc.limits_are_forces=1;q.desc.axis[0].drive={5,1.5f,1,0,0};
        if(scaled)q.desc.mass_scale={.5f,1.25f,2,.75f};
        OK(rows.create(session,w,&q,sizeof q,0,policy,&joints[i]));
        if(restart){
            D6COptionsV2 c{D6C_ABI_V2,sizeof c,7u,D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_SCALED};
            OK(warm.configure(w,joints[i],&c,sizeof c));
        }
    }
    const unsigned flags=(restart?unsigned(D6T_RESTART|D6T_WARM):0u)|(scaled?unsigned(D6T_ALLOW_SCALED):0u);
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,4,1,flags,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,double(h)};
    std::vector<Sample> samples(n+1);
    std::vector<int> order(n);
    Peak position,beforeGap,afterGap,positionV,velocity,impulseP,impulseV;
    R maxSignal=0;
    for(int frame=1;frame<=frames;++frame){
        for(int i=1;i<=n;++i)bodies[i]->applyCentralForce(btVector3(load(i),0,0));
        OK(spatial.step(w,&opt,sizeof opt,&tick,sizeof tick,D6Z_RELATIVE64));
        std::fill(order.begin(),order.end(),0);
        for(int i=1;i<=n;++i){
            D6VTraceV2 tr{};D6ZInfoV2 z{};
            OK(motion.read(w,joints[i],&tr,sizeof tr));
            OK(spatial.read(w,joints[i],&z,sizeof z));
            const auto& t=tr.paired.phase;
            CHECK(tr.paired.policy==policy && t.count==1 && t.completed==unsigned(frame));
            CHECK(t.position_iterations==4 && t.velocity_iterations==1);
            CHECK(t.position_seed_rows==unsigned(restart && frame>1) && t.velocity_seed_rows==t.position_seed_rows && tr.body[1].valid && tr.body[1].bytes==8);
            if(restart && frame>1){
                CHECK(t.rows[0].position_initial==samples[i].positionImpulse);
                CHECK(t.rows[0].velocity_initial==samples[i].velocityImpulse);
            }else CHECK(t.rows[0].position_initial==0 && t.rows[0].velocity_initial==(restart?0:t.rows[0].position_total));
            CHECK(t.rows[0].lower==-h && t.rows[0].upper==h);
            CHECK(z.mode==D6Z_RELATIVE64 && z.position_bytes==8 && z.completed==t.completed);
            CHECK(z.source_count==1 && z.active_count==1 && z.gap[1]==0 && z.gap[2]==0);
            CHECK(z.error[0]==double(-float(z.gap[0])));
            CHECK(z.order < unsigned(n) && !order[z.order]);
            order[z.order]=i;
            samples[i]={z.gap[0],t.rows[0].position_total,t.rows[0].velocity_total,t.position_linear[1][0]};
            CHECK(t.final_linear[1][0]==bodies[i]->getLinearVelocity().x());
        }
        oracle.advance(order,restart);
        CHECK(bodies[0]->getCenterOfMassPosition().x()==shift);
        for(int i=1;i<=n;++i){
            const auto& b=*bodies[i];const auto& s=samples[i];
            const int j=oracle.parent(i);
            CHECK(b.getAngularVelocity().isZero() && b.getLinearVelocity().y()==0 && b.getLinearVelocity().z()==0);
            const R actual=R(b.getCenterOfMassPosition().x())-(shift+i);
            const R other=R(bodies[j]->getCenterOfMassPosition().x())-(shift+j);
            position.add(oracle.x[i],actual);
            beforeGap.add(oracle.gap[i],s.gap);
            afterGap.add(oracle.x[i]-oracle.x[j],actual-other);
            positionV.add(oracle.vP[i],s.motionVelocity);
            velocity.add(oracle.v[i],b.getLinearVelocity().x());
            impulseP.add(oracle.lambdaP[i],s.positionImpulse);
            impulseV.add(oracle.lambdaV[i],s.velocityImpulse);
            maxSignal=std::max(maxSignal,std::abs(oracle.lambdaP[i]));
        }
    }
    CHECK(maxSignal>1.e-4L);
    for(int i=n;i>0;--i)OK(host.destroy(w,joints[i]));
    for(int i=n;i>=0;--i){OK(world.untrack(ids[i]));world.removeRigidBody(bodies[i].get());}
    OK(world.unbind());
    // The raw drive error is FP32 in both modes. MIXED64 additionally rounds
    // spring coefficients, so compare each policy to its own tighter budget.
    const bool wide=policy==D6J_HOST64;
    const R xLimit=wide?5.e-10L:1.e-8L,vLimit=wide?3.e-9L:8.e-8L,lLimit=wide?3.e-10L:2.e-9L;
    const bool accepted=position.value<=xLimit && beforeGap.value<=xLimit && afterGap.value<=xLimit &&
        positionV.value<=vLimit && velocity.value<=vLimit && impulseP.value<=lLimit && impulseV.value<=lLimit;
    std::fprintf(csv,"%u,%s,%d,%d,%d,%d,%d,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%.17Lg,%d\n",
        policy,chain?"chain":"islands",n,int(scaled),int(restart),shift,frames,position.value,beforeGap.value,
        afterGap.value,positionV.value,velocity.value,impulseP.value,impulseV.value,xLimit,vLimit,lLimit,int(accepted));
    CHECK(accepted);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    std::fprintf(csv,"policy,topology,joints,scaled,restart,shift,frames,max_position,max_gap_pre,max_gap_post,max_vp,max_v,max_impulse_p,max_impulse_v,x_limit,v_limit,impulse_limit,accepted\n");
    int count=0;
    for(unsigned p:{unsigned(D6J_HOST64),unsigned(D6J_MIXED64)})
        for(int n:{1,8,32,64,128,256})for(bool chain:{false,true})for(bool scaled:{false,true})
            for(bool restart:{false,true})for(int shift:{0,2048}){
                trial(p,n,chain,scaled,restart,shift);++count;
            }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("FP10 REFERENCE PASS cases=%d frames=%d significand=%d\n",count,count*frames,std::numeric_limits<R>::digits);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"reference %s\n",e.what());return 1;}
