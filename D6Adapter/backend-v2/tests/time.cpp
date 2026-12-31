// Same object, alternating routes, never rebuild the world between samples.
#include <d6k/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>
#include <stdexcept>
#include <string>
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto code=(x);if(code)throw std::runtime_error(std::string(#x)+" "+std::to_string(code));}while(0)
using H=D6XHandle;
unsigned total=0;
int main(int argc,char** argv) try {
    CHECK(argc==3);
    FILE* fp=std::fopen(argv[2],"w");CHECK(fp);
    std::fprintf(fp,"native,cpu,route,force,dt,h,target,lower,upper,total,velocity\n");
    D6XApiV2 api{};D6XHostV2 host{};D6KHostV2 k{};
    H m=0,s=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));OK(api.acquire(m,D6X_ADVANCED,&s));
    OK(api.extension(s,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(s,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    D6InputV1 input{};OK(api.defaults(s,&input,sizeof input));
    for(int native:{0,1})for(int cpu:{0,1}){
        btDefaultCollisionConfiguration cfg;btCollisionDispatcher dispatcher(&cfg);
        btDbvtBroadphase broad;btSphereShape shape(.125);
        btRigidBody b(1,nullptr,&shape,btVector3(1,1,1));
        b.setActivationState(DISABLE_DEACTIVATION);b.setFlags(0);
        d6x::World world(&dispatcher,&broad,&cfg);
        H w=0,body=0,joint=0;
        OK(world.bind(w));
        world.setGravity(btVector3(0,0,0));
        world.setTgsIterations(3,2);world.setTgsNativeFloatArithmetic(native);
        if(cpu){btPhysXCpuSceneSettings c;c.m_enabled=true;CHECK(world.getContactRouting().setCpuSceneSettings(c).isOk());}
        world.getSolverInfo().m_numIterations=5;
        world.getSolverInfo().m_solverMode=0;
        world.addRigidBody(&b,1,0);OK(world.track(b,body));
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=7;q.backend=D6X_PGS;q.bodies[1]=body;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
        q.desc=input.desc;
        q.desc.axis[0].motion=D6_LOCKED;q.desc.mass_scale.linear1=0x1p-24f;
        CHECK(k.create(s,w,&q,sizeof q,0,&joint)==D6_UNSUPPORTED && !joint);
        q.desc.allow_small_scaled_response=1;q.backend=D6X_TGS;
        CHECK(k.create(s,w,&q,sizeof q,0,&joint)==D6_UNSUPPORTED && !joint);
        q.desc=input.desc;q.backend=D6X_PGS;
        q.desc.axis[0].drive={0,128,.3f,0,1};
        q.desc.axis[0].target_velocity=100;
        OK(k.create(s,w,&q,sizeof q,0,&joint));
        double expected=0;
        unsigned completed=0;
        for(float dt:{.003f,.007f})for(unsigned force:{1u,0u})for(int sign:{1,-1})
        for(unsigned route:{D6X_TGS,D6X_PGS}){
            q.desc.limits_are_forces=force;
            q.desc.axis[0].target_velocity=sign*100;
            q.backend=route;
            OK(host.update(w,joint,&q,sizeof q));
            D6XStepV2 step{D6X_ABI_V2,sizeof step,3,0,dt};
            std::vector<D6KTraceV2> result(step.substeps);
            OK(k.step(w,&step,sizeof step,&joint,1,result.data(),sizeof(D6KTraceV2),step.substeps));
            for(auto& t:result){
                const auto& r=t.rows[0];
                CHECK(t.map.completed==++completed && t.map.backend==route && t.map.input.count==1);
                const double cap=route==D6X_PGS || native ? double(.3f*(force?dt:1.f)):double(btScalar(.3f)*(force?btScalar(dt):1));
                CHECK(r.ready && r.dt==dt && r.lower==-cap && r.upper==cap);
                CHECK(std::abs(t.map.final_total[0]+sign*cap)<=1e-7*(1+cap));
                if(route==D6X_TGS)CHECK(r.h<dt && std::abs(r.h*r.position_count-dt)<1e-8);
                else CHECK(r.h==dt && r.target_velocity==t.map.plan.active.rows[0].velocity_target);
                expected+=sign*cap;
                std::fprintf(fp,"%d,%d,%u,%u,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",native,cpu,route,force,r.dt,r.h,r.target_velocity,r.lower,r.upper,t.map.final_total[0],expected);
                ++total;
            }
            CHECK(std::abs(b.getLinearVelocity().x()-expected)<2e-5);
        }
        OK(host.destroy(w,joint));OK(world.untrack(body));world.removeRigidBody(&b);OK(world.unbind());
    }
    CHECK(total==192 && !std::ferror(fp) && !std::fclose(fp));
    OK(api.release(s));OK(api.close(m));OK(api.can_unload());
    std::printf("TIME PASS samples=%u switches=64 rejected=8\n",total);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"time sample=%u: %s\n",total,e.what());return 1;}
