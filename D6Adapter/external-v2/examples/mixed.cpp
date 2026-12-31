// A real application owns the world, collision objects and non-D6 constraints.
// Select route 1, 2, 3A or 3B. All three bodies have unit mass.
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cstring>
#include <iostream>
#include <stdexcept>
static D6XApiV2 api;
static void check(D6Status rc) {
    if(rc==D6_OK)return;
    char error[128]="V2 not available";
    if(api.message)api.message(rc,error,sizeof error);
    throw std::runtime_error(error);
}
static void simulate(D6XHandle session,uint32_t route) {
    D6XHostV2 host{};
    check(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    if(host.scalar_bytes!=sizeof(btScalar) || host.joint_bytes!=sizeof(D6XJointV2))throw std::runtime_error("layout");
    D6XRequestV2 request{D6X_ABI_V2,sizeof request,route,sizeof(btScalar),D6X_HOST|D6X_FEEDBACK,{0,0}};
    D6XCapabilitiesV2 caps{};
    check(api.capabilities(session,&request,sizeof request,&caps,sizeof caps));
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    const auto id=btTransform::getIdentity();
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,b,zero,zero);
    btPhysXFixedConstraint fixed(a,c,id,id);
    const bool useB=route!=D6X_ROUTE_2,useC=route!=D6X_ROUTE_1;
    d6x::World w(&dispatcher,&broad,&cfg);
    D6XHandle world=0,body=0,joint=0;
    check(w.bind(world));
    w.setGravity(zero);
    w.setTgsIterations(2,1);
    if(caps.available&D6X_SI_WARM){
        check(w.enablePgsCache());
        w.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING;
    }
    w.addRigidBody(&a,1,0);
    check(w.track(a,body));
    if(useB){w.addRigidBody(&b,1,0);check(d6::addBulletPGS(w,point,true));}
    if(useC){w.addRigidBody(&c,1,0);check(d6::addPhysXTGS(w,fixed,true));}
    D6InputV1 defaults{};
    check(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 motor{};
    motor.version=D6X_ABI_V2;motor.size=sizeof motor;motor.id=601;
    motor.bodies[1]=body; motor.backend=caps.backend;
    motor.actor_in_com[0]=motor.actor_in_com[1]=d6::identityPose();
    motor.frame_space[0]=D6X_FRAME_WORLD;motor.frame_space[1]=D6X_FRAME_COM;
    motor.desc=defaults.desc;
    motor.desc.axis[0].drive={0,128,8,0,1};
    motor.desc.axis[0].target_velocity=8;
    motor.desc.limits_are_forces=1;
    check(host.create(session,world,&motor,sizeof motor,&joint));
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
    for(int i=0;i<2;++i) {
        a.applyCentralForce(btVector3(1,0,0));
        if(useB)b.applyCentralForce(btVector3(-2,0,0));
        if(useC)c.applyCentralForce(btVector3(-5,0,0));
        check(host.step(world,&step,sizeof step));
        D6XJointInfoV2 state{};
        check(host.info(world,joint,&state,sizeof state));
        if(!state.feedback_valid || state.backend!=caps.backend)throw std::runtime_error("missing feedback");
        std::cout<<"frame="<<i+1<<" motor_N="<<state.force[1][0]<<" seeded="<<state.seeded
                 <<" velocity_A="<<a.getLinearVelocity().x()<<" velocity_B="<<b.getLinearVelocity().x()
                 <<" velocity_C="<<c.getLinearVelocity().x()<<'\n';
    }
    check(host.destroy(world,joint));
    check(w.untrack(body));check(w.unbind());
    if(useB){w.removeConstraint(&point);w.removeRigidBody(&b);}
    if(useC){w.removeConstraint(&fixed);w.removeRigidBody(&c);}
    w.removeRigidBody(&a);
}
int main(int argc,char** argv) {
    if(argc!=3){std::cerr<<"usage: mixed /absolute/path/libD6Prep.so.1 {1|2|3A|3B}\n";return 2;}
    unsigned route=0,i=0;
    for(const char* s:{"1","2","3A","3B"}){++i;if(!std::strcmp(s,argv[2]))route=i;}
    if(!route)return 2;
    D6XHandle m=0,s=0;
    int rc=0;
    try{
        check(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
        check(api.open(argv[1],std::strlen(argv[1]),&m));
        check(api.acquire(m,D6X_ADVANCED,&s));
        simulate(s,route);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';rc=1;}
    if(s && api.release(s)!=D6_OK)return 3;
    if(m && api.close(m)!=D6_OK)return 4;
    return rc;
}
