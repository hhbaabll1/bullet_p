// Sub-ULP world-space translation separated from linear row selection and moments.
#include <d6z/host.h>
#include <d6h/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6HHostV2 paired{};
D6VHostV2 motion{};
D6ZHostV2 spatial{};
H session=0;
FILE* out=nullptr;

void trial(unsigned policy,int shift,int kind,int sign){
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    btRigidBody b(btScalar(1.0),nullptr,&sphere,btVector3(1,2,4));
    d6x::World world(&dispatcher,&broad,&config);
    H w=0,id=0,j=0;
    OK(world.bind(w));world.setGravity(btVector3(0,0,0));

    auto& si=world.getSolverInfo();
    si.m_numIterations=5;si.m_splitImpulse=false;si.m_solverMode=0;
    si.m_leastSquaresResidualThreshold=-1;

    const double gap=.125+sign/16384.;
    btTransform from=btTransform::getIdentity();from.setOrigin(btVector3(shift+gap,0,0));
    b.setCenterOfMassTransform(from);b.setInterpolationWorldTransform(from);
    b.setFlags(0); b.setActivationState(DISABLE_DEACTIVATION);
    b.setLinearVelocity(btVector3(0,0,0));
    world.addRigidBody(&b,1,0);OK(world.track(b,id));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;q.desc.preprocessing=D6_PRE_LEGACY;
    q.desc.frame[0].p={float(shift),.5f,-.25f};
    q.desc.frame[1].p={0,.5f,-.25f};
    auto& ax=q.desc.axis[0];
    if(kind==0){ax.drive={5,1.5f,1,0,1};ax.target_position=.125f;}
    if(kind==1)ax.motion=D6_LOCKED;
    if(kind>1){
        ax.motion=D6_LIMITED;ax.lower=-.125f;ax.upper=.125f;
        if(kind==2){ax.limit.stiffness=5;ax.limit.damping=1.5f;q.desc.linear_intervals_enabled=1;}
        if(kind==3){q.desc.linear_intervals_enabled=0;q.desc.distance_enabled=1;q.desc.distance=.125f;
            q.desc.distance_limit.stiffness=5;q.desc.distance_limit.damping=1.5f;}
    }
    OK(rows.create(session,w,&q,sizeof q,0,policy,&j));


    const D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,4,1,0,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
    OK(spatial.step(w,&opt,sizeof opt,&tick,sizeof tick,D6Z_RELATIVE64));
    D6ZInfoV2 info{};OK(spatial.read(w,j,&info,sizeof info));
    D6VTraceV2 tr{};OK(motion.read(w,j,&tr,sizeof tr));
    const auto& t=tr.paired.phase;
    CHECK(info.completed==1 && info.gap[0]==gap && info.gap[1]==0 && info.gap[2]==0);
    const bool active=kind<2 || sign>0;
    CHECK(t.count==unsigned(active) && info.source_count==t.count && info.active_count==t.count);
    if(active){
        CHECK(info.error[0]==(kind==1?-gap:.125-gap));
        const double ip=t.rows[0].position_total,iv=t.rows[0].velocity_total;
        CHECK(std::abs(ip)>1.e-9);
        CHECK(std::abs(t.position_linear[1][0]+ip)<1.e-12);
        CHECK(std::abs(t.position_angular[1][1]-.125*ip)<1.e-12);
        CHECK(std::abs(t.position_angular[1][2]-.125*ip)<1.e-12);
        CHECK(std::abs(t.linear_impulse[0]-iv)<1.e-12);
        for(double moment:t.angular_impulse)CHECK(std::abs(moment)<1.e-12);
    }else{
        CHECK(info.order==UINT32_MAX && b.getLinearVelocity().isZero() && b.getAngularVelocity().isZero());
    }
    std::fprintf(out,"%u,%d,%d,%d,%.17g,%u,%.17g,%.17g\n",policy,shift,kind,sign,gap,t.count,info.error[0],t.rows[0].position_total);
    OK(host.destroy(w,j));OK(world.untrack(id));world.removeRigidBody(&b);OK(world.unbind());
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof paired,&paired));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));

    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    std::fprintf(out,"policy,shift,kind,sign,gap,rows,error,position_impulse\n");
    for(unsigned policy:{D6J_MIXED64,D6J_HOST64})
        for(int shift:{0,16384,-16384})for(int k=0;k<4;++k)for(int sign:{1,-1})trial(policy,shift,k,sign);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP10 GEOMETRY PASS host=%zu\n",sizeof(btScalar));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"geometry %s\n",e.what());return 1;}
