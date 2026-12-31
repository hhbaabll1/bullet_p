#include <d6x/host.hpp>
#include <d6k/host.h>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto code=(x);if(code)throw std::runtime_error(std::string(#x)+" "+std::to_string(code));}while(0)
using H=D6XHandle;
unsigned total=0;
int main(int argc,char** argv) try {
    CHECK(argc==3);
    FILE* fp=std::fopen(argv[2],"w");CHECK(fp);
    std::fprintf(fp,"route,native,cpu,reverse,sign,split,kinematic,initial,response,target,velocity\n");
    D6XApiV2 api{};D6XHostV2 host{};D6KHostV2 k{};H m=0,s=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));OK(api.acquire(m,D6X_ADVANCED,&s));
    OK(api.extension(s,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(s,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    D6InputV1 input{};OK(api.defaults(s,&input,sizeof input));
    for(unsigned route:{D6X_PGS,D6X_TGS})for(int native:{0,1})for(int cpu:{0,1})
    for(int reverse:{0,1})for(int sign:{-1,1})for(unsigned split:{0u,2u}){
        btDefaultCollisionConfiguration cfg;btCollisionDispatcher dispatcher(&cfg);
        btDbvtBroadphase broad;btSphereShape shape(.125);btDefaultMotionState motion;
        btRigidBody a(0,&motion,&shape),b(2,nullptr,&shape,btVector3(2,3,4));
        a.setCollisionFlags((a.getCollisionFlags()&~btCollisionObject::CF_STATIC_OBJECT)|btCollisionObject::CF_KINEMATIC_OBJECT);
        a.setActivationState(DISABLE_DEACTIVATION);b.setActivationState(DISABLE_DEACTIVATION);b.setFlags(0);
        d6x::World sim(&dispatcher,&broad,&cfg);H w=0,j=0;
        OK(sim.bind(w));sim.setGravity(btVector3(0,0,0));sim.setTgsIterations(3,1);
        sim.getSolverInfo().m_numIterations=4;sim.setTgsNativeFloatArithmetic(native!=0);
        if(cpu){btPhysXCpuSceneSettings settings;settings.m_enabled=true;CHECK(sim.getContactRouting().setCpuSceneSettings(settings).isOk());}
        sim.addRigidBody(&a,1,0);sim.addRigidBody(&b,1,0);
        D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=701;q.backend=route;
        OK(sim.track(a,q.bodies[reverse]));OK(sim.track(b,q.bodies[1-reverse]));
        q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.desc=input.desc;q.desc.axis[0].motion=D6_LOCKED;
        q.desc.mass_scale={.5f,1,1.5f,1};
        OK(k.create(s,w,&q,sizeof q,split,&j));
        D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
        motion.m_graphicsWorldTrans.setOrigin(btVector3(sign*step.dt,0,0));
        D6KTraceV2 t{};
        OK(k.step(w,&step,sizeof step,&j,1,&t,sizeof t,1));
        auto& r=t.rows[0];
        std::fprintf(fp,"%u,%d,%d,%d,%d,%u,%.12g,%.12g,%.12g,%.12g,%.12g\n",route,native,cpu,reverse,sign,split,
            r.kinematic_speed,r.initial_speed,r.response,r.target_velocity,double(b.getLinearVelocity().x()));
        CHECK(r.ready && r.response==(reverse?.25:.75));
        const double speed=reverse?-sign:sign;
        CHECK(a.getLinearVelocity().x()==sign && r.kinematic_speed==speed);
        if(route==D6X_TGS)CHECK(r.initial_speed==0 && r.target_velocity==-speed);
        else CHECK(r.initial_speed==speed && r.target_velocity==0);
        // A position-only SI sweep also corrects the anchor displacement
        // already present in the sampled pose. An unbiased sweep removes it.
        const auto& active=t.map.plan.active.rows[0];
        const double error=active.geometric_error;
        CHECK(std::abs(error-(reverse?-1.:1.)*sign*step.dt)<1e-6);
        const double expected=sign+((route==D6X_PGS && !r.velocity_count)?
            (reverse?-1.:1.)*error/step.dt:0.);
        CHECK(std::abs(b.getLinearVelocity().x()-expected)<1.e-5);
        OK(host.destroy(w,j));OK(sim.untrack(q.bodies[0]));OK(sim.untrack(q.bodies[1]));
        sim.removeRigidBody(&a);sim.removeRigidBody(&b);OK(sim.unbind());++total;
    }
    CHECK(total==64 && !std::ferror(fp) && !std::fclose(fp));
    OK(api.release(s));OK(api.close(m));OK(api.can_unload());
    std::printf("KINEMATIC PASS cases=%u\n",total);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"kinematic %u: %s\n",total,e.what());return 1;}
