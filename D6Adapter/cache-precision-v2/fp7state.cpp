#include <d6w/host.h>
#include <d6l/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
namespace {
#define TEST(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " status="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6JHostV2 ext{};
D6LHostV2 life{};
D6XHostV2 host{};
D6KHostV2 prep{};
using H=D6XHandle;
H module=0,session=0;
void run(unsigned mode,const std::string& prefix,bool ordinary){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.125f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(2,nullptr,&shape,one),b(1,nullptr,&shape,one);
    d6x::World w(&dispatcher,&broad,&cfg);
    H world=0,joint=0;
    OK(w.bind(world));w.setGravity(zero);w.setTgsNativeFloatArithmetic(false);
    D6InputV1 defaults{};
    OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof d;d.id=701;d.backend=D6X_PGS;
    d.desc=defaults.desc;d.desc.axis[0].motion=D6_LOCKED;
    if(ordinary){
        d.desc.allow_small_scaled_response=1;
        d.desc.mass_scale.linear0=d.desc.mass_scale.linear1=std::ldexp(1.f,-26);
    }
    int k=0;
    for(auto* body:{&a,&b}){
        body->setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(body,1,0);
        OK(w.track(*body,d.bodies[k]));
        d.frame_space[k]=D6X_FRAME_COM;d.actor_in_com[k]=d6::identityPose();
        ++k;
    }
    TEST(ext.create(session,world,&d,sizeof d,0,333,&joint)==D6_INVALID && !joint);
    OK(ext.create(session,world,&d,sizeof d,0,mode,&joint));
    auto checkMode=[&](unsigned backend){
        D6JInfoV2 info{};
        OK(ext.info(world,joint,&info,sizeof info));
        TEST(info.policy==mode && info.row_bytes==(mode==D6J_SOURCE32?4:8) && info.backend==backend);
        TEST(info.host_bytes==8 && info.coefficient_bytes==(mode==D6J_HOST64?8:4));
    };
    checkMode(D6X_PGS);
    D6JSampleV2 sample{};
    TEST(ext.read(world,joint,0,&sample,sizeof sample)==D6X_NO_SAMPLE);
    TEST(ext.capture(world,joint,D6J_MAX_TRACE+1)==D6_CAPACITY);
    OK(ext.capture(world,joint,1));
    D6WHostV2 warm{};
    D6CHostV2 cache{};
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    D6COptionsV2 c{D6C_ABI_V2,sizeof c,7,D6_REUSE_ALLOW_SCALED};
    OK(warm.configure(world,joint,&c,sizeof c));
    const auto file=prefix+"."+std::to_string(mode)+(ordinary?".si":".row");
    a.setLinearVelocity(btVector3(-1,0,0));b.setLinearVelocity(btVector3(2,0,0));
    OK(life.save(world,file.c_str()));
    a.setLinearVelocity(btVector3(5,0,0));
    OK(cache.configure(world,joint,&c,sizeof c));
    TEST(life.restore(world,file.c_str())==D6_INVALID);
    TEST(a.getLinearVelocity().x()==5);
    OK(warm.configure(world,joint,&c,sizeof c));
    if(mode!=D6J_SOURCE32 && !ordinary){
        const auto other=prefix+".1.row";
        TEST(life.restore(world,other.c_str())==D6_INVALID);
        TEST(a.getLinearVelocity().x()==5);checkMode(D6X_PGS);
    }
    OK(life.restore(world,file.c_str()));
    TEST(a.getLinearVelocity().x()==-1);checkMode(D6X_PGS);
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
    if(ordinary){
        OK(host.step(world,&step,sizeof step));
        TEST(std::abs(a.getLinearVelocity().x()-b.getLinearVelocity().x())<1e-7);
        std::cout<<"SCALED TINY PASS\n";
    }else{
        D6KTraceV2 trace{};
        auto sample=[&](){
            OK(prep.step(world,&step,sizeof step,&joint,1,&trace,sizeof trace,1));
            TEST(trace.map.plan.active.count==1 && trace.rows[0].ready);
        };
        sample();
        D6JSampleV2 record{};
        OK(ext.read(world,joint,0,&record,sizeof record));
        TEST(record.total>record.recorded && record.recorded==1 && record.policy==mode);
        TEST(ext.read(world,joint,1,&record,sizeof record)==D6_CAPACITY);
        const auto& r=trace.rows[0];
        TEST(r.response==1.5);
        const double expected=mode==D6J_HOST64?1./1.5:double(1.f/1.5f);
        TEST(r.inverse_diagonal==expected);
        std::cout<<std::setprecision(17)<<"PAIR mode="<<mode<<" response="<<r.response<<" inverse="<<r.inverse_diagonal
            <<" position="<<r.position_rhs<<" velocity="<<r.velocity_rhs<<'\n';
        D6WTraceV2 t{};
        OK(warm.read(world,joint,&t,sizeof t));
        TEST(t.capture==D6_REUSE_READY && !t.position_seed_rows && !t.velocity_seed_rows);
        OK(life.restore(world,file.c_str()));
        TEST(warm.read(world,joint,&t,sizeof t)==D6X_NO_SAMPLE);
        sample();
        OK(warm.read(world,joint,&t,sizeof t));
        TEST(!t.position_seed_rows && !t.velocity_seed_rows);
        OK(host.reroute(world,joint,D6X_TGS));
        TEST(warm.read(world,joint,&t,sizeof t)==D6X_NO_SAMPLE);checkMode(D6X_TGS);sample();
        TEST(trace.map.backend==D6X_TGS);
        OK(warm.read(world,joint,&t,sizeof t));
        TEST(!t.position_seed_rows && !t.velocity_seed_rows);
        TEST(ext.read(world,joint,0,&record,sizeof record)==D6X_NO_SAMPLE);
        OK(host.reroute(world,joint,D6X_PGS));checkMode(D6X_PGS);
        const btScalar newMass=3.+std::ldexp(1.,-32);
        a.setMassProps(newMass,one);a.updateInertiaTensor();
        sample();
        TEST(std::abs(r.response-(1+1/newMass))<1e-15);
        if(mode==D6J_HOST64)TEST(r.inverse_diagonal==1/r.response);
        OK(warm.read(world,joint,&t,sizeof t));
        TEST(!t.position_seed_rows && !t.velocity_seed_rows);
        OK(cache.configure(world,joint,&c,sizeof c));
        TEST(warm.read(world,joint,&t,sizeof t)==D6_UNSUPPORTED);
        OK(warm.configure(world,joint,&c,sizeof c));
        TEST(warm.read(world,joint,&t,sizeof t)==D6X_NO_SAMPLE);
        OK(ext.capture(world,joint,0));
        TEST(ext.read(world,joint,0,&record,sizeof record)==D6X_NO_SAMPLE);
        std::cout<<"REROUTE PASS mode="<<mode<<" updated="<<r.response<<'\n';
    }
    OK(host.destroy(world,joint));
    D6JInfoV2 info{};info.size=77;
    TEST(ext.info(world,joint,&info,sizeof info)==D6X_STALE && info.size==77);
    OK(w.untrack(d.bodies[0]));OK(w.untrack(d.bodies[1]));OK(w.unbind());
    w.removeRigidBody(&a);w.removeRigidBody(&b);
}
}
int main(int argc,char** argv)try{
    TEST(argc==3 && sizeof(btScalar)==8);
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6J_EXT_HOST,D6X_ABI_V2,sizeof ext,&ext));
    OK(api.extension(session,D6K_EXT_HOST,D6X_ABI_V2,sizeof prep,&prep));
    OK(api.extension(session,D6L_EXT_HOST,D6X_ABI_V2,sizeof life,&life));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    run(D6J_SOURCE32,argv[2],false);run(D6J_MIXED64,argv[2],false);run(D6J_HOST64,argv[2],false);run(D6J_HOST64,argv[2],true);
    OK(api.release(session));OK(api.close(module));
    std::cout<<"FP7 STATE PASS\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
