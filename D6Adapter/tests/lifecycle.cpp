// Real rigid bodies, both registrations, both solvers. No contacts or gravity.
#include <d6adapter/checkpoint.hpp>
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btScalar h=btScalar(1)/128;
const btVector3 X(1,0,0),zero(0,0,0),unit(1,1,1);
const uint64_t id=601;

void close(const btVector3& actual,const btVector3& expected) {
    if (!((actual-expected).length()<btScalar(2e-5)*(1+expected.length()))) {
        std::fprintf(stderr,"actual=(%.10g %.10g %.10g) expected=(%.10g %.10g %.10g) ",
                     double(actual.x()),double(actual.y()),double(actual.z()),
                     double(expected.x()),double(expected.y()),double(expected.z()));
        throw std::runtime_error("load or velocity mismatch");
    }
}

struct Listener final : btPhysXConstraintBreakListener {
    int calls=0,count=0;
    btPhysXConstraintBreak last{};
    void onConstraintBreak(const btPhysXConstraintBreak* events,int n) override {
        ++calls;
        count+=n;
        if (events && n==1) last=*events;
    }
};

enum DriveMode { Linear, Twist, Both };
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit};
    Listener listener;
    World w{&dispatcher,&broad,&config};
    Joint joint;
    btTypedConstraint* owner;

    Scene(const Session& session,bool typed,Backend backend,DriveMode mode) {
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        CHECK(w.getConstraintLifecycle().setBreakListener(&listener).isOk());
        // Leave automatic activation enabled for the explicit sleep tests.
        w.addRigidBody(&a,1,0);
        w.addRigidBody(&b,1,0);
        Parameters p;
        CHECK(Parameters::defaults(session,p)==D6_OK);
        p.useForceLimits(true);
        D6Pose goal=identityPose();
        D6Vec3 velocity={0,0,0};
        if (mode!=Twist) {
            CHECK(p.setDrive(Drive::X,{0,128,16,0,1})==D6_OK);
            velocity.x=8;
        }
        if (mode!=Linear) {
            CHECK(p.setAngularMode(D6_SWING_TWIST)==D6_OK);
            CHECK(p.setDrive(Drive::Twist,{1024,16,4,0,1})==D6_OK);
            goal.q={.6f,0,0,.8f};
        }
        CHECK(p.setTarget(goal,velocity,{0,0,0})==D6_OK);
        CHECK((typed?joint.createReferenced(session,w,id,nullptr,&a,p,backend):
                     joint.create(session,w,id,nullptr,&a,p,backend))==D6_OK);
        owner=typed?static_cast<btTypedConstraint*>(joint.coordinate()):w.getConstraintLifecycle().find(id);
        CHECK(owner && w.getNumConstraints()==1 && w.getConstraint(0)==owner);
        CHECK(joint.setHistoryCapacity(3)==D6_OK);
        CHECK(info().enabled && !info().sleeping && !info().broken && history().empty());
    }
    JointInfo info() const {
        JointInfo i;
        CHECK(joint.info(i)==D6_OK && i.id==id && i.lastStatus==D6_OK);
        return i;
    }
    std::vector<ImpulseSample> history() const {
        std::vector<ImpulseSample> out;
        CHECK(joint.history(out)==D6_OK);
        return out;
    }
    void step(int count=1,btScalar dt=h) {
        CHECK(w.stepSimulation(dt*count,count?count:1,dt)==count);
        CHECK(w.lastStatus()==D6_OK && w.getTgsStatus().isOk());
    }
    void noCache() const {
        D6InputV1 input;
        D6BatchV1 batch;
        btPhysXTgsJointRows rows;
        CHECK(!info().hasLastBatch && !info().feedbackValid);
        CHECK(joint.lastPrepared(input,batch)==D6_NO_SAMPLE && joint.lastRows(rows)==D6_NO_SAMPLE);
    }
    ~Scene() {
        w.getConstraintLifecycle().setBreakListener(nullptr);
        if (joint.alive()) joint.destroy();
        w.removeRigidBody(&b);
        w.removeRigidBody(&a);
    }
};

// X drives and coaxial frames leave no extra moment from the linear force.
void sample(const ImpulseSample& s,DriveMode mode,btScalar dt) {
    const auto f=mode==Twist?zero:X*16;
    const auto t=mode==Linear?zero:X*4;
    CHECK(s.dt==dt);
    close(s.forceA,-f); close(s.forceB,f);
    close(s.torqueA,-t); close(s.torqueB,t);
    close(s.linearImpulseA,-f*dt); close(s.linearImpulseB,f*dt);
    close(s.angularImpulseA,-t*dt); close(s.angularImpulseB,t*dt);
    close(s.hostLinearImpulse,-f*dt); close(s.hostAngularImpulse,-t*dt);
}

void breakage(const Session& session,bool typed,Backend route,DriveMode mode) {
    Scene s(session,typed,route,mode);
    auto& j=s.joint;
    const bool linear=mode==Linear;
    // A low threshold on the unloaded channel must not trip the joint.
    CHECK(j.setBreakForce(linear?32:1,linear?1:8)==D6_OK);
    CHECK(j.setBreakForce(-1,1)!=D6_OK && j.setBreakForce(1,-1)!=D6_OK);
    CHECK(s.info().breakForce==(linear?32:1) && s.info().breakTorque==(linear?1:8));
    s.step();
    CHECK(!s.info().broken && s.info().feedbackValid && !s.listener.calls);
    CHECK(j.setBreakForce(linear?8:32,linear?8:2)==D6_OK);
    const auto revision=s.info().revision;
    s.step(2); // The first substep breaks it. The second must not drive it again.
    CHECK(s.info().broken && s.owner->isPhysXBroken());
    CHECK(s.listener.calls==1 && s.listener.count==1);
    const auto& events=s.w.getConstraintLifecycle().getBreakEvents();
    CHECK(events.size()==1);
    const btPhysXConstraintBreak* copies[]={&events[0],&s.listener.last};
    for (const auto* e:copies) {
        CHECK(e->constraint==s.owner && e->substep==0 && e->feedback.m_broken);
        if (!typed) CHECK(e->id==id);
        close(e->feedback.m_forceB,linear?X*16:zero);
        close(e->feedback.m_torqueB,linear?zero:X*4);
    }
    const auto log=s.history();
    CHECK(log.size()==2 && !log[0].broken && log[1].broken);
    CHECK(log[1].sequence==2 && log[1].revision==revision && log[1].backend==route);
    sample(log[1],mode,h);
    close(s.a.getLinearVelocity(),log[1].linearImpulseB*2);
    close(s.a.getAngularVelocity(),log[1].angularImpulseB*2);
    s.step();
    CHECK(s.listener.calls==1 && !s.w.getConstraintLifecycle().getBreakEvents().size());
    CHECK(s.info().broken && s.history().size()==2);
    CHECK(j.repair()==D6_OK && !s.info().broken && !s.owner->isPhysXBroken());
    CHECK(j.setBreakForce(32,8)==D6_OK);
    const auto v=s.a.getLinearVelocity(),omega=s.a.getAngularVelocity();
    s.step();
    CHECK(s.listener.calls==1 && !s.info().broken && s.info().feedbackValid);
    close(s.a.getLinearVelocity()-v,log[1].linearImpulseB);
    close(s.a.getAngularVelocity()-omega,log[1].angularImpulseB);
}

void activity(const Session& session,bool typed,Backend route) {
    Scene s(session,typed,route,Linear);
    auto& j=s.joint;
    s.step();
    close(s.a.getLinearVelocity(),X*(16*h));
    CHECK(j.setEnabled(false)==D6_OK && !s.info().enabled);
    s.step(2);
    CHECK(!s.info().feedbackValid && !s.info().broken);
    CHECK(s.info().completed==1 && s.info().prepareCalls==1);
    close(s.a.getLinearVelocity(),X*(16*h));
    CHECK(j.setEnabled(true)==D6_OK && s.info().enabled);
    s.step();
    close(s.a.getLinearVelocity(),X*(32*h));
    CHECK(s.info().feedbackValid);
    s.a.setLinearVelocity(zero);
    CHECK(j.sleep()==D6_OK && s.info().sleeping);
    const auto x=s.a.getCenterOfMassPosition();
    s.step(2);
    CHECK(s.info().sleeping && !s.a.isActive() && !s.info().feedbackValid);
    CHECK(s.info().completed==2 && s.info().prepareCalls==2);
    close(s.a.getLinearVelocity(),zero);
    close(s.a.getCenterOfMassPosition(),x);
    CHECK(j.wake()==D6_OK && !s.info().sleeping && s.a.isActive());
    s.step();
    CHECK(s.info().feedbackValid && s.info().enabled);
    close(s.a.getLinearVelocity(),X*(16*h));
}

void rebind(const Session& session,bool typed,Backend route) {
    Scene s(session,typed,route,Linear);
    auto& j=s.joint;
    btRigidBody outsider(1,nullptr,&s.shape,unit);
    s.step();
    const auto revision=s.info().revision;
    CHECK(j.rebind(&s.a,&s.a)!=D6_OK && j.rebind(nullptr,nullptr)!=D6_OK);
    CHECK(j.rebind(nullptr,&outsider)!=D6_OK);
    CHECK(s.info().revision==revision && s.info().backend==route && s.info().feedbackValid);
    CHECK(&s.owner->getRigidBodyB()==&s.a);
    s.step();
    close(s.a.getLinearVelocity(),X*(32*h));
    close(s.b.getLinearVelocity(),zero);
    CHECK(j.rebind(nullptr,&s.b)==D6_OK);
    s.noCache();
    CHECK(s.w.getNumConstraints()==1 && s.w.getConstraint(0)==s.owner);
    CHECK(s.info().revision>revision && s.info().backend==route);
    CHECK(&s.owner->getRigidBodyB()==&s.b);
    s.step();
    close(s.a.getLinearVelocity(),X*(32*h));
    close(s.b.getLinearVelocity(),X*(16*h));
    CHECK(j.rebind(&s.a,&s.b)==D6_OK);
    CHECK(&s.owner->getRigidBodyA()==&s.a && &s.owner->getRigidBodyB()==&s.b);
    s.step();
    close(s.a.getLinearVelocity(),X*(16*h));
    close(s.b.getLinearVelocity(),X*(32*h));
}

void switched(const Session& session,bool typed,Backend route) {
    Scene s(session,typed,route,Both);
    auto& j=s.joint;
    const auto next=route==Backend::TGS?Backend::PGS:Backend::TGS;
    const auto first=s.info().revision;
    s.step(2);
    auto log=s.history();
    CHECK(log.size()==2 && s.info().prepareCalls==2);
    for (unsigned i=0;i<2;++i) {
        CHECK(log[i].sequence==i+1 && log[i].revision==first && log[i].backend==route);
        CHECK(!log[i].broken);
        sample(log[i],Both,h);
    }
    CHECK(j.setBackend(next)==D6_OK);
    const auto second=s.info().revision;
    CHECK(second==first+1 && s.info().backend==next);
    s.noCache();
    s.step(0);
    s.noCache();
    CHECK(s.history().size()==2 && s.info().prepareCalls==2 && s.info().completed==2);
    s.step(2,h/2);
    log=s.history();
    CHECK(log.size()==3 && s.info().prepareCalls==4 && s.info().completed==4 && s.info().feedbackValid);
    for (unsigned i=0;i<3;++i) {
        CHECK(log[i].sequence==i+2 && !log[i].broken);
        CHECK(log[i].revision==(i?second:first) && log[i].backend==(i?next:route));
        sample(log[i],Both,i?h/2:h);
    }
    CHECK(j.setBackend(route)==D6_OK && s.w.getConstraint(0)==s.owner);
    s.noCache();
    s.step();
    log=s.history();
    CHECK(log.size()==3 && log[0].sequence==3 && log[1].sequence==4 && log[2].sequence==5);
    CHECK(log[2].backend==route && log[2].revision==s.info().revision && s.info().prepareCalls==5);
    sample(log[2],Both,h);
    close(s.a.getLinearVelocity(),X*(64*h));
    close(s.a.getAngularVelocity(),X*(16*h));
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (bool typed:{false,true}) for (auto route:{d6::Backend::PGS,d6::Backend::TGS}) {
        std::printf("lifecycle registration=%s backend=%s\n",typed?"referenced":"connector",
                    route==d6::Backend::PGS?"PGS":"TGS");
        breakage(session,typed,route,Linear);
        breakage(session,typed,route,Twist);
        activity(session,typed,route);
        rebind(session,typed,route);
        switched(session,typed,route);
    }
    session.reset();
    CHECK(module.close()==D6_OK);
    std::puts("lifecycle PASS configurations=4 scenarios=20 break_events=8");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"lifecycle: %s\n",e.what()); return 1; }
