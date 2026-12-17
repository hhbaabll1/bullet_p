#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btScalar dt=btScalar(1)/128;
const btVector3 zero(0,0,0),unit(1,1,1),X(1,0,0);
const uint64_t id=(1ULL<<38)+71;

void closeTo(btScalar a,btScalar b) {
    if (!(btFabs(a-b)<btScalar(2e-5))) {
        std::fprintf(stderr,"actual=%.10g expected=%.10g ",double(a),double(b));
        throw std::runtime_error("scalar mismatch");
    }
}
void closeTo(const btVector3& a,const btVector3& b) {
    for (int i=0;i<3;++i) closeTo(a[i],b[i]);
}

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit};
    btPoint2PointConstraint point{a,b,zero,zero};
    btJointFeedback feedback{};
    World w{&dispatcher,&broad,&config};
    bool connected=false;

    explicit Scene(bool cache=true) {
        if (cache) {
            CHECK(w.enablePgsCache()==D6_OK);
            CHECK(w.enablePgsCache()==D6_BUSY);
        }
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        auto& si=w.getSolverInfo();
        si.m_numIterations=32;
        si.m_warmstartingFactor=1;
        si.m_solverMode|=SOLVER_USE_WARMSTARTING;
        si.m_solverMode&=~SOLVER_RANDMIZE_ORDER;
        for (auto* body:{&a,&b}) {
            body->setActivationState(DISABLE_DEACTIVATION);
            w.addRigidBody(body,1,0);
        }
    }
    void attach(const Session& s,Joint& j,const Parameters& p,bool typed) {
        CHECK((typed?j.createReferenced(s,w,id,nullptr,&a,p,Backend::PGS):
                     j.create(s,w,id,nullptr,&a,p,Backend::PGS))==D6_OK);
    }
    void connect() {
        point.enableFeedback(true);
        point.setJointFeedback(&feedback);
        CHECK(addBulletPGS(w,point,true)==D6_OK);
        connected=true;
    }
    void step() {
        CHECK(w.stepSimulation(dt,1,dt)==1 && w.getTgsStatus().isOk() && w.lastStatus()==D6_OK);
        CHECK(!dispatcher.getNumManifolds());
    }
    ~Scene() {
        if (connected) w.removeConstraint(&point);
        w.removeRigidBody(&b);
        w.removeRigidBody(&a);
    }
};

void absent(const Joint& j) {
    D6CacheV1 c={};
    CHECK(j.lastImpulseCache(c)==D6_NO_SAMPLE);
}
void bypassed(const Joint& j) {
    absent(j);
    CacheInfo info;
    CHECK(j.cacheInfo(info)==D6_OK && !info.captured && !info.seeded && !info.maxSeed);
}
void check(const Joint& j,unsigned count,const btVector3& impulse,btScalar previous) {
    JointInfo joint;
    CHECK(j.info(joint)==D6_OK && joint.feedbackValid && joint.backend==Backend::PGS);
    closeTo(joint.forceB*dt,impulse);
    closeTo(joint.forceA*dt,-impulse);
    CacheInfo info;
    CHECK(j.cacheInfo(info)==D6_OK && info.captured==count);
    CHECK(info.seeded==(previous>0?count:0u));
    if (previous>0) CHECK(info.admission==D6_REUSE_READY);
    closeTo(info.maxSeed,previous);
    D6CacheV1 c={};
    CHECK(j.lastImpulseCache(c)==D6_OK && c.valid && c.version==D6PREP_ABI_V1);
    CHECK(c.context.dt==dt && (c.context.flags&D6_REUSE_SINGLE_STAGE));
    CHECK(c.plan.active.count==count && c.plan.source.count==count);
    unsigned seen=0;
    for (unsigned i=0;i<count;++i) {
        const auto& row=c.plan.active.rows[i];
        CHECK(row.kind==D6_ROW_DRIVE && row.axis>=0 && unsigned(row.axis)<count);
        const int k=c.plan.origin[i];
        CHECK(k>=0 && unsigned(k)<count && c.plan.source.rows[k].axis==row.axis);
        seen|=1u<<row.axis;
        // The source subtracts the B Jacobian. A positive impulse on B
        // corresponds to a negative signed scalar in the D6 drive row.
        closeTo(c.velocity[i],-impulse[row.axis]);
        closeTo(c.source_velocity[k],c.velocity[i]);
        CHECK(c.position[i]==0 && c.source_position[k]==0);
    }
    CHECK(seen==(1u<<count)-1);
}

void twoAxes(const Session& session,bool typed) {
    Scene world;
    Joint j;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(Drive::X,{0,128,8,0,1})==D6_OK);
    CHECK(p.setDrive(Drive::Y,{0,128,4,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{16,-16,0},{0,0,0})==D6_OK);
    world.attach(session,j,p,typed);
    absent(j);
    const btVector3 force(8,-4,0);
    // Keep both bases fixed through the first two solves. On release the
    // saturated rows have zero incremental impulse. The velocity must still
    // contain exactly one copy of each seed, including its sign.
    for (int i=0;i<3;++i) {
        if (i<2) world.a.applyCentralForce(-force);
        world.step();
        check(j,2,force*dt,i?8*dt:0);
        closeTo(world.a.getLinearVelocity(),i<2?zero:force*dt);
        CHECK(!world.w.getTgsPreparedRowCount());
    }
    CHECK(p.setTarget(identityPose(),{-16,16,0},{0,0,0})==D6_OK);
    CHECK(j.update(p)==D6_OK);
    absent(j);
    world.step();
    check(j,2,-force*dt,0);
    closeTo(world.a.getLinearVelocity(),zero);

    CHECK(j.setBackend(Backend::TGS)==D6_OK);
    absent(j);
    world.step();
    CHECK(world.w.getTgsPreparedRowCount()==2 && !world.w.getBulletPreparedJointRowCount());
    bypassed(j);
    CHECK(j.setBackend(Backend::PGS)==D6_OK);
    absent(j);
    world.step();
    check(j,2,-force*dt,0);
    CHECK(j.destroy()==D6_OK);
}

void shared(const Session& session,bool typed) {
    Scene world;
    Joint j;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(Drive::X,{0,128,256,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{1,0,0},{0,0,0})==D6_OK);
    world.attach(session,j,p,typed);
    world.connect();
    // Two unit masses leave the native point joint with the same velocity.
    // dt*damping=1 gives J=1-v_new and 2*(v_new-v_old)=J.
    btScalar velocity=0,previous=0;
    for (int i=0;i<5;++i) {
        const btScalar impulse=2*(1-velocity)/3;
        velocity+=impulse/2;
        world.step();
        check(j,1,X*impulse,previous);
        closeTo(world.a.getLinearVelocity(),X*velocity);
        closeTo(world.b.getLinearVelocity(),X*velocity);
        closeTo(world.feedback.m_appliedForceBodyB*dt,X*(impulse/2));
        previous=impulse;
    }
    // An active TGS joint selects the host's internal interleaved solver.
    // No cross-route warm cache. A typed joint can still observe final impulses.
    Joint guide;
    Parameters q;
    CHECK(Parameters::defaults(session,q)==D6_OK);
    CHECK(q.setDrive(Drive::Z,{0,128,4,0,1})==D6_OK);
    CHECK(q.setTarget(identityPose(),{0,0,8},{0,0,0})==D6_OK);
    CHECK(guide.create(session,world.w,id+1,nullptr,&world.a,q,Backend::TGS)==D6_OK);
    world.step();
    CHECK(world.w.getTgsPreparedRowCount()==1 && world.w.getBulletPreparedJointRowCount()==4);
    CHECK(world.w.getInterleavedIterationCount()>0);
    bypassed(j); bypassed(guide);
    D6CacheV1 snapshot;
    CHECK(j.lastImpulseSnapshot(snapshot)==(typed?int(D6_OK):int(D6_NO_SAMPLE)));
    if (typed) CHECK(snapshot.valid && snapshot.plan.active.count==1);
    CHECK(guide.lastImpulseSnapshot(snapshot)==D6_NO_SAMPLE);
    CHECK(guide.destroy()==D6_OK);
    world.step();
    CacheInfo c;
    CHECK(j.cacheInfo(c)==D6_OK && c.captured==1 && c.seeded==0);
    CHECK(j.destroy()==D6_OK);
}

void oneSweep(const Session& session,bool typed) {
    // A single sweep makes the time of injection observable on a native row.
    // Try both registration orders to cover both orders within the island.
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(Drive::X,{0,128,8,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    const btScalar impulse=8*dt;
    unsigned transferred=0;
    for (bool pointFirst:{false,true}) {
        Scene cold(false),warm;
        Joint cj,wj;
        for (auto* s:{&cold,&warm}) {
            s->w.getSolverInfo().m_numIterations=1;
            if (pointFirst) s->connect();
            s->attach(session,s==&cold?cj:wj,p,typed);
            if (!pointFirst) s->connect();
            s->step();
        }
        closeTo(cold.a.getLinearVelocity(),warm.a.getLinearVelocity());
        closeTo(cold.b.getLinearVelocity(),warm.b.getLinearVelocity());
        check(wj,1,X*impulse,0);
        cold.step(); warm.step();
        check(wj,1,X*impulse,impulse);
        for (auto* s:{&cold,&warm})
            closeTo(s->a.getLinearVelocity()+s->b.getLinearVelocity(),X*(2*impulse));
        // If P2P runs before the motor it sees half the seed on the second
        // unit mass. In the opposite order the motor has already saturated.
        const btScalar delta=warm.b.getLinearVelocity().x()-cold.b.getLinearVelocity().x();
        if (delta>impulse/4) { closeTo(delta,impulse/2); ++transferred; }
        else closeTo(delta,0);
    }
    CHECK(transferred==1);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquireAdvanced(session)==D6_OK);
    for (bool typed:{false,true}) {
        twoAxes(session,typed);
        shared(session,typed);
        oneSweep(session,typed);
    }
    session.reset();
    CHECK(module.close()==D6_OK);
    std::puts("WARM PASS registrations=2 signed_rows=2 native=P2P mixed=TGS one_sweep=2 steps=42");
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"WARM: %s\n",e.what());
    return 1;
}
