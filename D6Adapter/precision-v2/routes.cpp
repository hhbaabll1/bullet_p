#include <fstream>
static const char* other=nullptr;
// Precision contract through the unmodified application interfaces.
#include <d6n/host.h>
#include <d6l/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

static D6XApiV2 api;
static void expect(bool ok,int line,int status=0) {
    if(!ok)throw std::runtime_error("line "+std::to_string(line)+" status "+std::to_string(status));
}
static void checked(D6Status status,int line) { expect(status==D6_OK,line,status); }
#define OK(f) checked((f),__LINE__)
#define REQUIRE(x) expect((x),__LINE__)
static void simulate(D6XHandle session,uint32_t route,const std::string& file) {
    D6XHostV2 host{};
    D6NHostV2 num{};
    D6LHostV2 life{};
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6N_EXT_HOST,D6X_ABI_V2,sizeof num,&num));
    OK(api.extension(session,D6L_EXT_HOST,D6L_ABI_V2,sizeof life,&life));
    D6XRequestV2 request{D6X_ABI_V2,sizeof request,route,sizeof(btScalar),D6X_HOST|D6X_FEEDBACK,{0,0}};
    D6XCapabilitiesV2 caps{};
    OK(api.capabilities(session,&request,sizeof request,&caps,sizeof caps));
    const double low=std::ldexp(1.,-32);
    const btScalar physical=btScalar(1.+low);
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    const auto id=btTransform::getIdentity();
    btRigidBody a(physical,nullptr,&shape,btVector3(physical,1,1)),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one);
    btTransform pose=id;
    pose.setOrigin(btVector3(0,physical,0));
    for(auto* actor:{&a,&b,&c})actor->setCenterOfMassTransform(pose);
    btPoint2PointConstraint point(a,b,zero,zero);
    btPhysXFixedConstraint fixed(a,c,id,id);
    const bool useB=route!=D6X_ROUTE_2,useC=route!=D6X_ROUTE_1;
    d6x::World w(&dispatcher,&broad,&cfg);
    D6XHandle world=0,body=0,joint=0;
    OK(w.bind(world));
    w.setGravity(zero);
    w.setTgsIterations(2,1);
    if(caps.available&D6X_SI_WARM){
        OK(w.enablePgsCache());
        w.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING;
    }
    w.addRigidBody(&a,1,0);
    OK(w.track(a,body));
    if(useB){w.addRigidBody(&b,1,0);OK(d6::addBulletPGS(w,point,true));}
    if(useC){w.addRigidBody(&c,1,0);OK(d6::addPhysXTGS(w,fixed,true));}
    D6InputV1 defaults{};
    OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 motor{};
    motor.version=D6X_ABI_V2;motor.size=sizeof motor;motor.id=601;
    motor.bodies[1]=body; motor.backend=caps.backend;
    motor.actor_in_com[0]=motor.actor_in_com[1]=d6::identityPose();
    motor.frame_space[0]=D6X_FRAME_WORLD;motor.frame_space[1]=D6X_FRAME_COM;
    motor.desc=defaults.desc;
    motor.desc.frame[0].p.y=1;
    motor.desc.axis[0].drive={0,128,8,0,1};
    motor.desc.axis[0].target_velocity=8;
    motor.desc.limits_are_forces=1;
    D6NJointV2 wide{};
    OK(num.decode(&motor,sizeof motor,&wide,sizeof wide));
    wide.desc.axis[0].target_velocity+=low;
    D6XJointV2 input{};
    input.id=991;
    REQUIRE(num.encode(&wide,sizeof wide,D6N_EXACT,&input,sizeof input)==D6X_RANGE && input.id==991);
    OK(num.encode(&wide,sizeof wide,0,&input,sizeof input));
    REQUIRE(input.desc.axis[0].target_velocity==8 && input.id==motor.id && input.bodies[1]==body);
    OK(host.create(session,world,&input,sizeof input,&joint));
    OK(life.capacity(world,joint,4));
    OK(host.thresholds(world,joint,1024.+low,2048.+low));
    REQUIRE(host.thresholds(world,joint,-1,100)==D6X_RANGE);
    auto inspect=[&](){
        D6NStateV2 s{};
        OK(num.inspect(world,joint,&s,sizeof s));
        REQUIRE(s.version==D6X_ABI_V2 && s.size==sizeof s && s.scalar_bytes==sizeof(btScalar));
        REQUIRE(s.backend==caps.backend && s.info.id==motor.id);
        REQUIRE(s.info.break_force==double(btScalar(1024.+low)) && s.info.break_torque==double(btScalar(2048.+low)));
        REQUIRE(s.inverse_mass[1]==a.getInvMass() && s.inverse_mass[0]==0.);
        const auto& t=a.getCenterOfMassTransform();
        for(int k=0;k<3;++k){
            REQUIRE(s.inverse_inertia[1][k]==a.getInvInertiaDiagLocal()[k]);
            REQUIRE(s.position[1][k]==t.getOrigin()[k]);
            REQUIRE(s.linear_velocity[1][k]==a.getLinearVelocity()[k]);
            REQUIRE(s.angular_velocity[1][k]==a.getAngularVelocity()[k]);
        }
        for(int k=0;k<4;++k)REQUIRE(s.rotation[1][k]==t.getRotation()[k]);
        return s;
    };
    const auto initial=inspect();
    REQUIRE(initial.position[1][1]==physical);
    if(sizeof(btScalar)==8)REQUIRE(initial.position[1][1]!=1 && initial.inverse_mass[1]!=1);
    for(double bad:{0.,-1.,std::ldexp(1.,-130),std::numeric_limits<double>::max()}) {
        const D6XStepV2 invalid{D6X_ABI_V2,sizeof invalid,2,0,bad};
        REQUIRE(host.step(world,&invalid,sizeof invalid)==D6X_RANGE);
        const auto state=inspect();
        REQUIRE(state.info.completed==initial.info.completed && state.info.prepare_calls==initial.info.prepare_calls);
    }
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128+std::ldexp(1.,-40)};
    for(int i=0;i<2;++i) {
        a.applyCentralForce(btVector3(1,0,0));
        if(useB)b.applyCentralForce(btVector3(-2,0,0));
        if(useC)c.applyCentralForce(btVector3(-5,0,0));
        OK(host.step(world,&step,sizeof step));
        D6XJointInfoV2 truth{};
        OK(host.info(world,joint,&truth,sizeof truth));
        const auto state=inspect();
        REQUIRE(state.info.feedback_valid && state.info.completed==truth.completed);
        REQUIRE(state.info.force[1][0]==truth.force[1][0] && std::abs(truth.force[1][0])>0);
        D6BatchV1 raw{};
        OK(host.rows(world,joint,D6X_LAST_BATCH,&raw,sizeof raw,D6PREP_MAX_ROWS));
        REQUIRE(raw.count==1 && raw.rows[0].kind==D6_ROW_DRIVE);
        D6NBatchV2 promoted{};
        OK(num.widen(&raw,sizeof raw,&promoted,sizeof promoted));
        REQUIRE(promoted.count==raw.count && promoted.rows[0].velocity_target==raw.rows[0].velocity_target);
        REQUIRE(promoted.rows[0].flags==raw.rows[0].flags && promoted.rows[0].angular1.x==raw.rows[0].angular1.x);
        D6PolicyPlanV1 plan{};
        OK(host.plan(world,joint,&plan,sizeof plan));
        REQUIRE(plan.source.count==1 && plan.source.rows[0].velocity_target==raw.rows[0].velocity_target);
        REQUIRE(plan.metric.inverse_mass[1]==float(a.getInvMass()));
        D6CacheV1 cache{};
        const auto status=host.impulses(world,joint,D6X_READ_SNAPSHOT,&cache,sizeof cache);
        if(route==D6X_ROUTE_1 || state.info.captured)REQUIRE(status==D6_OK);
        if(status==D6_OK)REQUIRE(cache.valid && cache.plan.source.count==raw.count && std::isfinite(cache.velocity[0]));
        else REQUIRE(status==D6X_NO_SAMPLE);
        std::cout<<"route="<<route<<" width="<<sizeof(btScalar)<<" frame="<<i+1
                 <<" feedback="<<truth.force[1][0]<<" snapshot_rc="<<status<<'\n';
    }
    const auto saved=inspect();
    D6LSampleV2 history[4]{};
    uint32_t count=0;
    OK(life.history(world,joint,history,sizeof history[0],4,&count));
    REQUIRE(count==2 && history[1].dt==double(btScalar(step.dt)));
    REQUIRE(history[1].force[1][0]==saved.info.force[1][0]);
    if(other){
        std::string foreign=std::string(other)+"."+std::to_string(route);
        std::ifstream f(foreign,std::ios::binary|std::ios::ate);
        REQUIRE(f.good() && f.tellg()>72);
        const auto denied=life.restore(world,foreign.c_str());
        REQUIRE(denied!=D6_OK && denied!=D6_INTERNAL);
        const auto after=inspect();
        REQUIRE(after.info.completed==saved.info.completed);
        REQUIRE(after.linear_velocity[1][0]==saved.linear_velocity[1][0] && after.position[1][1]==saved.position[1][1]);
        std::cout<<"foreign width rejected route="<<route<<" code="<<denied<<'\n';
    }
    OK(life.save(world,file.c_str()));
    a.setLinearVelocity(btVector3(100,0,0));
    OK(host.thresholds(world,joint,777,888));
    OK(life.restore(world,file.c_str()));
    const auto restored=inspect();
    REQUIRE(restored.linear_velocity[1][0]==saved.linear_velocity[1][0]);
    REQUIRE(restored.position[1][1]==saved.position[1][1]);
    D6LSampleV2 reread[4]{};
    OK(life.history(world,joint,reread,sizeof reread[0],4,&count));
    REQUIRE(count==2 && reread[1].dt==history[1].dt && reread[1].force[1][0]==history[1].force[1][0]);
    D6CacheV1 discarded{};
    REQUIRE(host.impulses(world,joint,D6X_READ_SNAPSHOT,&discarded,sizeof discarded)==D6X_NO_SAMPLE);
    OK(host.destroy(world,joint));
    D6NStateV2 stale{};
    stale.size=99;
    REQUIRE(num.inspect(world,joint,&stale,sizeof stale)==D6X_STALE && stale.size==99);
    OK(w.untrack(body));OK(w.unbind());
    if(useB){w.removeConstraint(&point);w.removeRigidBody(&b);}
    if(useC){w.removeConstraint(&fixed);w.removeRigidBody(&c);}
    w.removeRigidBody(&a);
}
int main(int argc,char** argv) {
    if(argc!=3 && argc!=4)return 2;
    if(argc==4)other=argv[3];
    D6XHandle m=0,s=0;
    unsigned route=1;
    int rc=0;
    try{
        OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(argv[1],std::strlen(argv[1]),&m));
        OK(api.acquire(m,D6X_ADVANCED,&s));
        for(;route<=4;++route)simulate(s,route,std::string(argv[2])+"."+std::to_string(route));
    }catch(const std::exception& e){
        std::cerr<<"route "<<route<<": "<<e.what()<<'\n';rc=1;
    }
    if(s && api.release(s)!=D6_OK)return 3;
    if(m && api.close(m)!=D6_OK)return 4;
    return rc;
}
