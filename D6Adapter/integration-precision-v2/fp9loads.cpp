// Cross-host comparison of measured gravity, gyroscopic terms and pose.
#include <d6v/host.h>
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
H session=0;
FILE* out=nullptr;

void trial(unsigned policy,int mode,int sample){
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    btRigidBody b(btScalar(2.0),nullptr,&sphere,btVector3(1,2,4));
    d6x::World world(&dispatcher,&broad,&config);
    H w=0,id=0,j=0;
    OK(world.bind(w));world.setGravity(btVector3(0,-8,0));

    auto& si=world.getSolverInfo();
    si.m_numIterations=5;si.m_splitImpulse=false;si.m_solverMode=0;
    si.m_leastSquaresResidualThreshold=-1;
    btTransform from(btMatrix3x3(0,1,0,0,0,1,1,0,0),btVector3(0,.25,-2));
    b.setCenterOfMassTransform(from);b.setInterpolationWorldTransform(from);
    int modes[]={0,BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT,BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD,
                 BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY};
    b.setFlags(modes[mode]); b.setActivationState(DISABLE_DEACTIVATION);
    b.setLinearVelocity(btVector3(.125,-.25,.75));
    b.setAngularVelocity(btVector3(2.25,-1.625,1.+sample*.25));
    world.addRigidBody(&b,1,0);OK(world.track(b,id));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;q.desc.axis[0].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
    OK(rows.create(session,w,&q,sizeof q,0,policy,&j));

    const btVector3 force(.25,-.625,.375),torque(.25,.375,-.125);
    b.applyCentralForce(force);b.applyTorque(torque);
    const auto inv=b.getInvInertiaTensorWorld();
    const double dt=1./(65+sample);
    const btScalar h=btScalar(dt);
    const auto dv=(force+btVector3(0,-16,0))*btScalar(.5)*h;
    auto dw=torque*inv*h;
    if(mode==1)dw-=b.computeGyroscopicForceExplicit(si.m_maxGyroscopicForce)*inv*h;
    if(mode==2)dw+=b.computeGyroscopicImpulseImplicit_World(h);
    if(mode==3)dw+=b.computeGyroscopicImpulseImplicit_Body(h);
    const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    const D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,3,2,D6T_RESTART,0};
    OK(motion.step(w,&opt,sizeof opt,&tick,sizeof tick));
    D6VTraceV2 tr{};OK(motion.read(w,j,&tr,sizeof tr));
    const auto& m=tr.paired.body[1];
    CHECK(m.mask==127 && tr.body[1].valid);
    std::fprintf(out,"%u,%d,%d",policy,mode,sample);
    for(int k=0;k<6;k++){
        const double x=m.sample[D6H_LOAD][k];
        if(sizeof(btScalar)==4 || policy!=D6J_SOURCE32)CHECK(x==(k<3?dv[k]:dw[k-3]));
        std::fprintf(out,",%.17g",x);
    }
    for(double x:tr.body[1].after)std::fprintf(out,",%.17g",x);
    std::fputc('\n',out);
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

    for(unsigned p=1;p<=(sizeof(btScalar)==4?1:3);++p)
        for(int g=0;g<4;g++)for(int s=0;s<16;s++)trial(p,g,s);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP9 LOAD PASS host=%zu\n",sizeof(btScalar));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"loads %s\n",e.what());return 1;}
