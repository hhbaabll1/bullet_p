// Verify actual world dispatch, cache invalidation, cold-start rejection
// and isolation from contacts. Uses no direct calls to the row implementation.
#include <d6r/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do {if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do { auto rc_=(x); if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
D6RHostV2 r{};
D6KHostV2 k{};
D6XApiV2 api{};
D6XHostV2 h{};
H session=0;
FILE* out;
const btVector3 zero(0,0,0);
const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
struct Case {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.5f};
    btRigidBody body{1,nullptr,&shape,btVector3(1,1,1)};
    btRigidBody floor{0,nullptr,&shape,zero};
    d6x::World sim{&dispatcher,&broad,&config};
    H w=0,a=0,j=0;
    D6XJointV2 d{};
    D6RTraceV2 t{};
    explicit Case(bool cache=false) {
        if(cache)OK(sim.enablePgsCache());
        OK(sim.bind(w));sim.setGravity(zero);
        auto& info=sim.getSolverInfo();
        info.m_solverMode=cache?SOLVER_USE_WARMSTARTING:0;
        info.m_numIterations=3;info.m_splitImpulse=false;
        info.m_leastSquaresResidualThreshold=-1;
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&body);OK(sim.track(body,a));
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        d.version=D6X_ABI_V2;d.size=sizeof d;d.id=31;d.backend=D6X_PGS;
        d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
        d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
        d.bodies[1]=a;d.desc=input.desc;d.desc.axis[0].motion=D6_LOCKED;
    }
    void create(){OK(k.create(session,w,&d,sizeof d,0,&j));}
    void run(const char* name,int mode){
        OK(h.step(w,&step,sizeof step));OK(r.read(w,j,&t,sizeof t));
        CHECK(t.count==1 && t.rows[0].kernel==unsigned(mode) && t.rows[0].calls==3);
        D6XJointInfoV2 info{};OK(h.info(w,j,&info,sizeof info));
        std::fprintf(out,"%s,%u,%u,%u,%u,%.17g,%.17g,%.17g\n",name,t.rows[0].kernel,
            t.rows[0].variant,info.captured,info.seeded,t.rows[0].linear1,
            t.rows[0].total,double(body.getLinearVelocity().x()));
    }
    void close(){
        OK(h.destroy(w,j));CHECK(r.read(w,j,&t,sizeof t)==D6X_STALE);
        OK(sim.untrack(a));sim.removeRigidBody(&body);
        if(floor.isInWorld())sim.removeRigidBody(&floor);
        OK(sim.unbind());CHECK(r.set_stored(w,1)==D6X_STALE);
    }
};
void cache(bool tiny){
    Case c(true);
    const float multiplier=tiny?std::ldexp(1.f,-std::numeric_limits<btScalar>::digits-2):1.f;
    if(tiny) {
        c.d.desc.mass_scale.linear1=multiplier;
        CHECK(btScalar(1)+(btScalar(multiplier)-1)==0);
        CHECK(k.create(session,c.w,&c.d,sizeof c.d,0,&c.j)!=D6_OK);
        c.d.desc.allow_small_scaled_response=1;
    }
    c.create();
    D6CacheV1 record{};
    for(int i=0;i<5;++i){
        const unsigned policy=i==2||i==3;
        if(i>0) {
            OK(h.impulses(c.w,c.j,D6X_READ_REUSABLE,&record,sizeof record));
            CHECK(bool(record.context.flags&D6_REUSE_STORED_DELTA)==(i==3||i==4));
            OK(r.set_stored(c.w,policy));
            const bool changed=i==2||i==4;
            auto rc=h.impulses(c.w,c.j,D6X_READ_REUSABLE,&record,sizeof record);
            CHECK(changed?rc==D6X_NO_SAMPLE:rc==D6_OK);
            CHECK(r.set_stored(c.w,2)==D6_INVALID);
        }
        c.body.setLinearVelocity(btVector3(.125f,0,0));
        c.run(tiny?"tiny":"cache",tiny?D6R_SCALED:(policy?D6R_STORED:D6R_NATIVE));
        const auto& x=c.t.rows[0];
        CHECK(x.linear1==multiplier && std::abs(x.total)==.125/multiplier);
        CHECK(c.body.getLinearVelocity().isZero());
        D6XJointInfoV2 info{};OK(h.info(c.w,c.j,&info,sizeof info));
        CHECK(info.captured==1 && info.seeded==unsigned(i==1||i==3));
    }
    c.close();
}
struct Seed final: btSolverHooks{
    bool seen=false;
    btScalar initial=0;
    btSolverRowKey identify(const btTypedConstraint&,int i)override{return {1,unsigned(i)+1};}
    bool batch(const btSolverEvent& event,const btSolverBatch& b)override{
        if(b.size()!=1)return false;
        if(event.kind==BT_HOOK_PREPARED)return b.seed(0,initial);
        if(event.kind==BT_HOOK_BEFORE && !event.iteration){
            btSolverRowSample v;
            if(!b.read(0,v))return false;
            seen=v.impulse==initial && std::abs(v.deltaVelocity[1].x())==.125;
            return seen;
        }
        return true;
    }
};
void directSeed(){
    Case c;
    auto scale=std::ldexp(1.f,-std::numeric_limits<btScalar>::digits-2);
    c.d.desc.mass_scale.linear1=scale;c.d.desc.allow_small_scaled_response=1;
    c.create();
    Seed s;s.initial=.125f/scale;
    CHECK(btStepWithSolverHooks(c.sim,s,step.dt,1,step.dt)==1 && s.seen);
    CHECK(c.body.getLinearVelocity().isZero());
    OK(r.read(c.w,c.j,&c.t,sizeof c.t));CHECK(c.t.rows[0].total==0);
    c.close();
}
btSingleConstraintRowSolver base;
unsigned callbacks=0,friction=0;
Case* inner=nullptr;
H held=0;
bool nested=false;
btScalar custom(btSolverBody& a,btSolverBody& b,const btSolverConstraint& row){
    ++callbacks;
    if(!row.m_originalContactPoint)++friction;
    if(inner && !nested){
        nested=true;
        CHECK(r.set_stored(held,1)==D6_BUSY);
        inner->run("nested",D6R_STORED);
    }
    return base(a,b,row);
}
btScalar fail(btSolverBody& a,btSolverBody& b,const btSolverConstraint& row){
    a.internalGetDeltaLinearVelocity().setX(31);
    b.internalGetDeltaAngularVelocity().setZ(19);
    row.m_appliedImpulse=9;
    throw std::runtime_error("abort update");
}
void callbacksAndRecovery(){
    Case c,other; other.create();OK(r.set_stored(other.w,1));
    c.create();
    auto* si=dynamic_cast<btSequentialImpulseConstraintSolver*>(c.sim.getConstraintSolver());
    CHECK(si);base=si->getScalarConstraintRowSolverGeneric();
    si->setConstraintRowSolverGeneric(custom);
    held=c.w;inner=&other;
    c.run("custom",D6R_NATIVE);CHECK(nested && callbacks==3);
    inner=nullptr;
    CHECK(c.t.rows[0].variant==D6R_CUSTOM);
    CHECK(r.read(c.w,c.j,&c.t,sizeof c.t-1)==D6_BUFFER_SIZE);
    CHECK(r.read(c.w,c.j,nullptr,sizeof c.t)==D6_INVALID);
    OK(r.set_stored(c.w,1));
    D6RTraceV2 prior=c.t;
    CHECK(h.step(c.w,&step,sizeof step)==d6::D6_HOST_REJECTED);
    CHECK(callbacks==3 && si->getActiveConstraintRowSolverGeneric()==custom);
    CHECK(r.read(c.w,c.j,&c.t,sizeof c.t)==D6X_NO_SAMPLE && !std::memcmp(&prior,&c.t,sizeof c.t));
    si->setConstraintRowSolverGeneric(base);
    c.run("recover",D6R_STORED);
    OK(r.set_stored(c.w,0));si->setConstraintRowSolverGeneric(fail);
    CHECK(h.step(c.w,&step,sizeof step)==d6::D6_HOST_REJECTED);
    CHECK(c.body.getLinearVelocity().isZero() && c.body.getAngularVelocity().isZero());
    si->setConstraintRowSolverGeneric(base);c.run("recover_throw",D6R_NATIVE);
    // Active scaled joints bypass the custom callback. Native tangent rows
    // still call it. Exercise actual sliding, rolling and spinning friction.
    si->setConstraintRowSolverGeneric(custom);OK(r.set_stored(c.w,1));
    c.d.desc.mass_scale.angular1=2;OK(h.update(c.w,c.j,&c.d,sizeof c.d));
    btTransform x;x.setIdentity();x.setOrigin(btVector3(0,-.98f,0));
    c.floor.setWorldTransform(x);c.sim.addRigidBody(&c.floor);
    for(auto* b:{&c.floor,&c.body}){
        b->setFriction(.8f);b->setRollingFriction(.25f);b->setSpinningFriction(.15f);
    }
    c.body.setLinearVelocity(btVector3(0,-1,2));
    c.body.setAngularVelocity(btVector3(1,2,1));
    c.run("contact",D6R_SCALED);
    CHECK(c.dispatcher.getNumManifolds()>0 && friction>0 && callbacks==3+friction);
    CHECK(c.body.getLinearVelocity().z()<2 && c.body.getLinearVelocity().y()>-1);
    si->setConstraintRowSolverGeneric(base);
    other.close();c.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"case,kernel,variant,captured,seeded,scale,total,vx\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    CHECK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r-1,&r)==D6_BUFFER_SIZE);
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    CHECK(r.trace_bytes==sizeof(D6RTraceV2) && r.scalar_bytes==sizeof(btScalar));
    cache(false);cache(true);directSeed();callbacksAndRecovery();
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(out) && std::fclose(out)==0);
    std::printf("BOUNDARY PASS cache_steps=10 seed=1 nested=1 rejected=2 friction_calls=%u\n",friction);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
