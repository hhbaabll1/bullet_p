#include <d6e/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#define OK(x) do{auto status=(x);if(status)throw std::runtime_error(std::to_string(__LINE__)+" code="+std::to_string(status));}while(0)
#define TEST(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" "+#x);}while(0)
int main(int argc,char** argv)try{
    TEST(argc==2 && sizeof(btScalar)==8);
    D6XApiV2 api{};D6EHostV2 e{};D6XHostV2 host{};D6KHostV2 prep{};
    D6XHandle m=0,s=0,w=0,body=0,j=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));OK(api.acquire(m,D6X_ADVANCED,&s));
    OK(api.extension(s,D6E_EXT_HOST,D6X_ABI_V2,sizeof e,&e));
    OK(api.extension(s,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(s,D6K_EXT_HOST,D6X_ABI_V2,sizeof prep,&prep));
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase bp;
    btSphereShape shape(.1);
    const btVector3 axis=btVector3(1,2,3).normalized();
    const btTransform pose(btQuaternion(axis,.713),btVector3(0,0,0));
    const double tail=std::ldexp(1.,-31);
    btRigidBody b(1+tail,nullptr,&shape,btVector3(2+tail,3-tail,5+tail));
    b.setCenterOfMassTransform(pose);b.setActivationState(DISABLE_DEACTIVATION);
    d6x::World world(&dispatcher,&bp,&config);
    OK(world.bind(w));world.setGravity(btVector3(0,0,0));world.setTgsIterations(4,1);
    world.addRigidBody(&b,1,0);OK(world.track(b,body));
    D6InputV1 def{};OK(api.defaults(s,&def,sizeof def));
    D6XJointV2 d{};d.version=D6X_ABI_V2;d.size=sizeof d;d.id=921;d.bodies[1]=body;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
    d.desc=def.desc;d.desc.axis[0].motion=D6_LOCKED;
    d.desc.frame[0].p={0,.25f,.375f};d.desc.frame[1].p={0,.25f,.375f};
    d.desc.mass_scale={1,1,1.25f,.75f};d.backend=D6X_PGS;
    OK(e.create(s,w,&d,sizeof d,0,D6E_NATIVE,&j));
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./95+tail};
    D6KTraceV2 trace{};
    for(unsigned pass=0;pass<2;++pass){
        if(pass){
            b.setMassProps(2.125+tail,btVector3(7+tail,1.5-tail,3.25+tail));
            b.setCenterOfMassTransform(btTransform(btQuaternion(axis,-.487),btVector3(0,0,0)));
            b.updateInertiaTensor();
        }
        const auto basis=b.getCenterOfMassTransform().getBasis();
        const auto inv=b.getInvInertiaDiagLocal();
        const auto im=b.getInvMass();
        OK(prep.step(w,&step,sizeof step,&j,1,&trace,sizeof trace,1));
        TEST(trace.map.plan.active.count==1);
        const auto& raw=trace.map.plan.active.rows[0];
        const auto& r=trace.rows[0];
        const long double a[3]={raw.angular1.x,raw.angular1.y,raw.angular1.z};
        long double angular=0;
        for(int k=0;k<3;++k){
            long double z=0;
            for(int i=0;i<3;++i)z+=a[i]*basis[i][k];
            angular+=z*z*inv[k];
        }
        TEST(angular>0);
        const long double unit=1.25L*im+.75L*angular;
        std::cout<<std::setprecision(18)<<"ROTATED pass="<<pass<<" applied="<<r.response
                 <<" oracle="<<unit<<" plan="<<trace.map.plan.response[0]<<'\n';
        TEST(std::abs(unit-r.response)<3e-15L && std::abs(1/unit-r.inverse_diagonal)<3e-15L);
        TEST(r.response!=trace.map.plan.response[0]);
    }
    OK(host.reroute(w,j,D6X_TGS));
    for(int mode:{0,1,0}){
        world.setTgsNativeFloatArithmetic(mode!=0);
        OK(prep.step(w,&step,sizeof step,&j,1,&trace,sizeof trace,1));
        TEST(trace.map.backend==D6X_TGS && trace.map.native_float==unsigned(mode));
        TEST(trace.rows[0].ready && trace.rows[0].response>0);
    }
    OK(host.destroy(w,j));OK(world.untrack(body));OK(world.unbind());world.removeRigidBody(&b);
    OK(api.release(s));OK(api.close(m));
    std::cout<<"ROTATED AND TGS PASS\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
