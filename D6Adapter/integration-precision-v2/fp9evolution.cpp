// Independent analytic semi-implicit trajectory on two free axes while D6 locks x.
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

void trial(unsigned policy,int sign){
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

    const double y0=sign*2048., z0=sign*512.;
    btTransform from=btTransform::getIdentity();from.setOrigin(btVector3(.03125,y0,z0));
    b.setCenterOfMassTransform(from);b.setInterpolationWorldTransform(from);
    b.setFlags(0); b.setActivationState(DISABLE_DEACTIVATION);
    b.setLinearVelocity(btVector3(.125,-.25,1./1024));
    world.addRigidBody(&b,1,0);OK(world.track(b,id));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;q.desc.axis[0].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
    OK(rows.create(session,w,&q,sizeof q,0,policy,&j));


    const D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,3,2,D6T_RESTART,0};
    const double dt=1./97;
    const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    long double worstY=0,worstZ=0,worstV=0;
    float yr=float(y0),zr=float(z0),vy=-.25f;
    for(int n=1;n<=512;++n){
        b.applyCentralForce(btVector3(0,1.125,0));
        OK(motion.step(w,&opt,sizeof opt,&tick,sizeof tick));
        D6VTraceV2 tr{};OK(motion.read(w,j,&tr,sizeof tr));
        CHECK(tr.paired.phase.count==1 && tr.body[1].valid && tr.paired.phase.completed==unsigned(n));
        auto& a=tr.body[1];
        const long double h=1.L/97,acc=-8.L+1.125L/2;
        const long double v=-.25L+n*h*acc;
        const long double y=y0-.25L*n*h+(n*(n+1)/2)*h*h*acc;
        const long double z=z0+n*h/1024;
        vy+=float(acc)*float(dt);yr+=vy*float(dt);zr+=float(dt)/1024.f;
        if(policy==D6J_SOURCE32)CHECK(a.after[1]==yr && a.after[2]==zr && b.getLinearVelocity()[1]==vy);
        worstY=std::max(worstY,std::abs(y-a.after[1]));
        worstZ=std::max(worstZ,std::abs(z-a.after[2]));
        worstV=std::max(worstV,std::abs(v-b.getLinearVelocity()[1]));
    }
    if(policy!=D6J_SOURCE32)CHECK(worstY<2.e-10L && worstZ<2.e-10L && worstV<1.e-11L);
    std::fprintf(out,"%zu,%u,%d,512,%.17Lg,%.17Lg,%.17Lg\n",sizeof(btScalar),policy,sign,worstY,worstZ,worstV);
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

    std::fprintf(out,"width,policy,sign,frames,max_y,max_z,max_v\n");
    for(unsigned p=1;p<=(sizeof(btScalar)==4?1:3);++p)
        for(int sign:{-1,1})trial(p,sign);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP9 ANALYTIC PASS host=%zu\n",sizeof(btScalar));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"loads %s\n",e.what());return 1;}
