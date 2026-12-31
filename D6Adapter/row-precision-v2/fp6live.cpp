// Live D6J dispatch. Two steps per case, first with a full trace then a bounded prefix.
#include <d6j/host.h>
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
unsigned worlds=0,reads=0,truncated=0;
void simulate(H session,unsigned route,unsigned policy,unsigned mode) {
    D6XHostV2 host{};
    D6NHostV2 num{};
    D6KHostV2 prep{};
    D6JHostV2 j{}; D6RHostV2 rows{};
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6N_EXT_HOST,D6X_ABI_V2,sizeof num,&num));
    OK(api.extension(session,D6K_EXT_HOST,D6X_ABI_V2,sizeof prep,&prep));
    OK(api.extension(session,D6J_EXT_HOST,D6X_ABI_V2,sizeof j,&j));
    OK(api.extension(session,D6R_EXT_HOST,D6X_ABI_V2,sizeof rows,&rows));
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
    if(mode==D6R_SCALED)input.desc.mass_scale={1,1,1.5f,.5f};
    else input.desc.mass_scale={1,1,1,1};
    input.desc.limits_are_forces=1;
    // A scaled group overrides the stored policy.
    if(!tgs)OK(rows.set_stored(world,mode==D6R_NATIVE?0:1));
    OK(j.create(session,world,&input,sizeof input,0,policy,&joint));
    D6JInfoV2 details{};
    OK(j.info(world,joint,&details,sizeof details));
    CHECK(details.policy==policy && details.backend==input.backend && details.capacity==0);
    CHECK(details.host_bytes==sizeof(btScalar) && details.row_bytes==(policy==D6J_SOURCE32?4u:8u));
    CHECK(details.coefficient_bytes==(policy==D6J_HOST64?8u:4u));
    auto absent=[&](unsigned index,D6Status code){
        D6JSampleV2 marker{};marker.version=91;
        CHECK(j.read(world,joint,index,&marker,sizeof marker)==code && marker.version==91);
    };
    absent(0,D6X_NO_SAMPLE);
    CHECK(j.capture(world,joint,D6J_MAX_TRACE+1)==D6_CAPACITY);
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
        const unsigned capacity=frame==1?32:1;
        OK(j.capture(world,joint,capacity));absent(0,D6X_NO_SAMPLE);
        OK(j.info(world,joint,&details,sizeof details));CHECK(details.capacity==capacity);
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
            if(useB)CHECK(b.getLinearVelocity().length2()>0);
            if(useC)CHECK(c.getLinearVelocity().length2()>0);
        }
        D6RTraceV2 rt{};
        const auto rc=rows.read(world,joint,&rt,sizeof rt);
        if(tgs){
            CHECK(rc==D6X_NO_SAMPLE);
            absent(0,D6X_NO_SAMPLE);
        }else{
            CHECK(rc==D6_OK && rt.count==1);
            const auto& k=rt.rows[0];
            CHECK(k.kernel==mode && k.variant==D6R_SCALAR && k.calls>1);
            CHECK(k.calls==k.position_calls+k.velocity_calls);
            CHECK(k.total==t.map.final_total[0]);
            const unsigned limit=frame==1?k.calls:1;
            CHECK(limit<=capacity);
            if(frame==2)++truncated;
            double previous=0;
            for(unsigned i=0;i<limit;++i){
                D6JSampleV2 sample{};
                OK(j.read(world,joint,i,&sample,sizeof sample));
                CHECK(sample.index==i && sample.call==i && sample.row==0);
                CHECK(sample.total==k.calls && sample.recorded==limit && sample.policy==policy);
                CHECK(sample.input.policy==policy && sample.input.mode==mode);
                CHECK(sample.input.previous==previous);
                D6JResultV2 replay{};
                OK(j.evaluate(&sample.input,sizeof sample.input,&replay,sizeof replay));
                CHECK(replay.arithmetic_bytes==details.row_bytes);
                CHECK(std::memcmp(&replay,&sample.result,sizeof replay)==0);
                previous=sample.result.stored;
                if(i+1==k.calls){
                    CHECK(k.previous==sample.input.previous && k.total==sample.result.stored);
                    CHECK(k.residual==sample.result.residual);
                }
                ++reads;
            }
            absent(limit,D6_CAPACITY);
        }
        std::cout<<std::setprecision(17)<<"FP6 route="<<route<<" policy="<<policy<<" kernel="<<(tgs?0:mode)
                 <<" frame="<<frame<<" feedback="<<info.force[1][0]<<" vx="<<state.linear_velocity[1][0]
                 <<" exchanged="<<w.getInterleavedIterationCount()<<" row_calls="<<(tgs?0:rt.rows[0].calls)<<'\n';
    }
    OK(j.capture(world,joint,0));absent(0,D6X_NO_SAMPLE);
    OK(host.destroy(world,joint));absent(0,D6X_STALE);
    OK(w.untrack(body));OK(w.unbind());
    ++worlds;
    if(useB){w.removeConstraint(&point);w.removeRigidBody(&b);}
    if(useC){w.removeConstraint(&fixed);w.removeRigidBody(&c);}
    w.removeRigidBody(&a);
}
}
int main(int argc,char** argv) {
    if(argc!=2)return 2;
    H module=0,session=0;
    unsigned route=1,mode=0,policy=D6J_SOURCE32;
    int result=0;
    try{
        OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(argv[1],std::strlen(argv[1]),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        for(;policy<=(sizeof(btScalar)==4?D6J_SOURCE32:D6J_HOST64);++policy){
            for(route=1;route<=4;++route){
                const unsigned last=(route==D6X_ROUTE_1 || route==D6X_ROUTE_3A)?D6R_SCALED:D6R_NATIVE;
                for(mode=D6R_NATIVE;mode<=last;++mode)simulate(session,route,policy,mode);
            }
        }
        CHECK(worlds==(sizeof(btScalar)==4?8u:24u) && truncated==(sizeof(btScalar)==4?6u:18u));
    }catch(const std::exception& ex){
        std::cerr<<"route "<<route<<" mode="<<mode<<" policy="<<policy<<" failed: "<<ex.what()<<'\n';
        result=1;
    }
    if(session && api.release(session)!=D6_OK)return 3;
    if(module && api.close(module)!=D6_OK)return 4;
    if(!result)std::cout<<"FP6 LIVE PASS width="<<sizeof(btScalar)<<" routes=4 worlds="<<worlds
                         <<" reads="<<reads<<" truncated="<<truncated<<'\n';
    return result;
}
