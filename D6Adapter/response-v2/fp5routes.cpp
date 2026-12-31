// Opt-in backend preparation in a live world. Each run advances two steps once.
#include <d6e/host.h>
#include <d6n/host.h>
#include <d6k/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
D6XApiV2 api{};
using H=D6XHandle;
#define CHECK(a) do{if(!(a))throw std::runtime_error(std::to_string(__LINE__)+" " #a);}while(0)
#define OK(a) do{auto rc_=(a);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #a " code "+std::to_string(rc_));}while(0)
void near(double got,long double want) {
    const long double tol=sizeof(btScalar)==8 ? 4e-13L : 4e-6L;
    if(!std::isfinite(got) || !(std::fabs(got-want)<=tol*(1+std::fabs(want)))){
        std::cerr<<std::setprecision(19)<<"actual="<<got<<" reference="<<want<<'\n';
        throw std::runtime_error("coefficient mismatch");
    }
}
void simulate(H session,unsigned route) {
    D6XHostV2 host{};
    D6NHostV2 num{};
    D6KHostV2 prep{};
    D6EHostV2 e{};
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6N_EXT_HOST,D6X_ABI_V2,sizeof num,&num));
    OK(api.extension(session,D6K_EXT_HOST,D6X_ABI_V2,sizeof prep,&prep));
    OK(api.extension(session,D6E_EXT_HOST,D6X_ABI_V2,sizeof e,&e));
    const bool tgs=route==D6X_ROUTE_2 || route==D6X_ROUTE_3B;
    const bool useB=route!=D6X_ROUTE_2,useC=route!=D6X_ROUTE_1;
    const btScalar mass=btScalar(1+std::ldexp(1.,-30));
    const btScalar iz=btScalar(1+std::ldexp(1.,-32));
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.125f);
    const btVector3 one(1,1,1),zero(0,0,0);
    const auto id=btTransform::getIdentity();
    btRigidBody a(mass,nullptr,&shape,btVector3(2,3,iz)),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,b,zero,zero);
    btPhysXFixedConstraint fixed(a,c,id,id);
    d6x::World w(&dispatcher,&broad,&cfg);
    H world=0,body=0,joint=0;
    OK(w.bind(world));
    w.setGravity(zero);
    w.setTgsIterations(3,2);
    w.setTgsNativeFloatArithmetic(false);
    w.getSolverInfo().m_numIterations=5;
    w.getSolverInfo().m_solverMode=0;
    w.getSolverInfo().m_splitImpulse=false;
    auto add=[&](btRigidBody& rb){
        rb.setFlags(0);
        rb.setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(&rb,1,0);
    };
    add(a);OK(w.track(a,body));
    if(useB){add(b);OK(d6::addBulletPGS(w,point,true));}
    if(useC){add(c);OK(d6::addPhysXTGS(w,fixed,true));}
    D6InputV1 defaults{};
    OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 input{};
    input.version=D6X_ABI_V2;input.size=sizeof input;input.id=601;
    input.bodies[1]=body;
    input.backend=tgs?D6X_TGS:D6X_PGS;
    input.actor_in_com[0]=input.actor_in_com[1]=d6::identityPose();
    input.frame_space[0]=D6X_FRAME_WORLD;input.frame_space[1]=D6X_FRAME_COM;
    input.desc=defaults.desc;
    input.desc.frame[0].p.y=input.desc.frame[1].p.y=.25f;
    input.desc.axis[0].drive={0,128,1024,0,1};
    input.desc.axis[0].target_velocity=5;
    input.desc.mass_scale={1,1,1.5f,.5f};
    input.desc.limits_are_forces=1;
    if(sizeof(btScalar)==4){
        CHECK(e.create(session,world,&input,sizeof input,0,D6E_NATIVE,&joint)==D6_UNSUPPORTED);
        CHECK(joint==0);
        OK(e.create(session,world,&input,sizeof input,0,D6E_COMPAT,&joint));
    }else{
        OK(e.create(session,world,&input,sizeof input,0,D6E_NATIVE,&joint));
    }
    auto read=[&](){
        D6NStateV2 s{};
        OK(num.inspect(world,joint,&s,sizeof s));
        CHECK(s.scalar_bytes==sizeof(btScalar) && s.backend==input.backend && s.info.id==input.id);
        CHECK(s.inverse_mass[1]==a.getInvMass() && s.inverse_inertia[1][2]==a.getInvInertiaDiagLocal().z());
        CHECK(s.linear_velocity[1][0]==a.getLinearVelocity().x() && s.angular_velocity[1][2]==a.getAngularVelocity().z());
        return s;
    };
    const auto initial=read();
    if(sizeof(btScalar)==8)CHECK(initial.inverse_mass[1]!=1 && initial.inverse_inertia[1][2]!=1);
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128+std::ldexp(1.,-40)};
    a.setLinearVelocity(btVector3(.375,0,0));
    for(unsigned frame=1;frame<=2;++frame){
        a.applyCentralForce(btVector3(3,0,0));
        a.applyTorque(btVector3(0,0,1));
        D6KTraceV2 t{};
        OK(prep.step(world,&step,sizeof step,&joint,1,&t,sizeof t,1));
        auto state=read();
        D6XJointInfoV2 info{};
        OK(host.info(world,joint,&info,sizeof info));
        CHECK(info.completed==frame && info.feedback_valid && info.force[1][0]==state.info.force[1][0]);
        CHECK(std::isfinite(info.force[1][0]) && std::abs(info.force[1][0])>0);
        CHECK(t.map.backend==input.backend && t.map.completed==frame && t.map.plan.active.count==1);
        // TGS always publishes its batch with interleaved=true, even in a
        // pure TGS island. Verify real Bullet participation separately.
        CHECK(bool(t.map.interleaved)==useC);
        if(useC){
            CHECK(w.getTgsPreparedRowCount()>0);
            CHECK((w.getBulletPreparedJointRowCount()>0)==useB);
            CHECK((w.getInterleavedIterationCount()>0)==useB);
        }
        CHECK(!t.map.native_float);
        const auto& active=t.map.plan.active.rows[0];
        const auto& r=t.rows[0];
        CHECK(active.kind==D6_ROW_DRIVE && (active.flags&D6_SPRING) && !(active.flags&D6_ACCELERATION));
        CHECK(r.ready && r.slot==0 && r.position_count>0 && r.h>0 && r.response>0);
        CHECK(std::isfinite(r.initial_speed) && std::isfinite(r.position_rhs) && std::isfinite(t.map.final_total[0]));
        CHECK(r.dt==double(btScalar(step.dt)));
        CHECK(state.linear_velocity[1][0]!=0);
        if(frame==1){
            CHECK(r.initial_speed!=0 && t.map.final_total[0]!=0);
            // Direct 1-D virtual-work check. World-to-body motor along X,
            // arm along Y, principal inertia about Z, scales applied once.
            const long double unit=1.5L/mass + .5L*.25L*.25L/iz;
            near(r.response,unit);
            if(sizeof(btScalar)==8)CHECK(r.response!=double(float(r.response)));
            if(useB)CHECK(b.getLinearVelocity().length2()>0);
            if(useC)CHECK(c.getLinearVelocity().length2()>0);
        }
        // Independent force-spring coefficient oracle in extended precision.
        const long double h=r.h, alpha=h*(h*active.mod0+active.mod1);
        const long double x=1.L/(1.L+alpha*r.response);
        if(tgs){
            CHECK(r.h<r.dt && r.cfm==0);
            near(r.inverse_diagonal,1.L/r.response);
            near(r.velocity_multiplier,-alpha*x);
            near(r.target_velocity,h*active.mod1*active.velocity_target*x);
        }else{
            CHECK(r.h==r.dt);
            near(r.inverse_diagonal,alpha*x);
            near(r.velocity_multiplier,-alpha*x);
            near(r.position_rhs,(h*active.mod1*active.velocity_target-alpha*r.initial_speed)*x);
        }
        std::cout<<std::setprecision(17)<<"FP5 route="<<route<<" width="<<sizeof(btScalar)<<" frame="<<frame
                 <<" response="<<r.response<<" inverse="<<r.inverse_diagonal<<" rhs="<<r.position_rhs
                 <<" speed="<<r.initial_speed<<" feedback="<<info.force[1][0]<<" vx="<<state.linear_velocity[1][0]<<'\n';
    }
    OK(host.destroy(world,joint));OK(w.untrack(body));OK(w.unbind());
    if(useB){w.removeConstraint(&point);w.removeRigidBody(&b);}
    if(useC){w.removeConstraint(&fixed);w.removeRigidBody(&c);}
    w.removeRigidBody(&a);
}
}
int main(int argc,char** argv) {
    if(argc!=2 && argc!=3)return 2;
    H module=0,session=0;
    unsigned route=1;
    int result=0;
    try{
        OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(argv[1],std::strlen(argv[1]),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        for(;route<=4;++route)simulate(session,route);
    }catch(const std::exception& ex){
        std::cerr<<"route "<<route<<" failed: "<<ex.what()<<'\n';
        result=1;
    }
    if(session && api.release(session)!=D6_OK)return 3;
    if(module && api.close(module)!=D6_OK)return 4;
    if(!result)std::cout<<"FP5 ROUTES PASS width="<<sizeof(btScalar)<<" routes=4 frames=8\n";
    return result;
}
