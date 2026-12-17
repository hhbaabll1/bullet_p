#include <d6adapter/checkpoint.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btScalar dt=btScalar(1)/128;
const btVector3 X(1,0,0),Y(0,1,0),zero(0,0,0);
const uint64_t actor=(1ULL<<39)+1,motor=(1ULL<<40)+2;

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape sphere{.1f};
    btRigidBody b{2,nullptr,&sphere,btVector3(1,1,1)};
    World w{&dispatcher,&broad,&config};
    explicit Scene(bool runtime=true) {
        w.setGravity(zero);
        w.setTgsIterations(8,2);
        w.addRigidBody(&b);
        if (runtime) CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings()));
    }
    ~Scene() { w.removeRigidBody(&b); }
    void step() {
        CHECK(w.stepSimulation(dt,1,dt)==1 && w.getTgsStatus().isOk() && w.lastStatus()==D6_OK);
    }
    btPhysXRigidRuntimeSnapshot snapshot() const {
        btPhysXRigidRuntimeSnapshot s;
        CHECK(b.capturePhysXRuntime(s) && s.m_runtime.valid(1) && s.m_forces.valid());
        return s;
    }
};

bool near(const btVector3& a,const btVector3& b) { return (a-b).length()<btScalar(2e-5); }
void compare(const Scene& a,const Scene& b) {
    const auto s=a.snapshot(),t=b.snapshot();
    const auto& r=s.m_runtime;
    const auto& q=t.m_runtime;
    CHECK(r.m_sleeping==q.m_sleeping && r.m_readyForSleep==q.m_readyForSleep && r.m_frozen==q.m_frozen);
    CHECK(r.m_wakeCounter==q.m_wakeCounter && r.m_freezeTime==q.m_freezeTime &&
          r.m_accelerationScale==q.m_accelerationScale && r.m_settings.m_wakeCounterReset==q.m_settings.m_wakeCounterReset);
    CHECK(r.m_motion[0].m_angularDamping==q.m_motion[0].m_angularDamping &&
          r.m_motion[0].m_disableGravity==q.m_motion[0].m_disableGravity);
    CHECK(near(r.m_filters[0].m_linear,q.m_filters[0].m_linear) &&
          near(r.m_filters[0].m_angular,q.m_filters[0].m_angular));
    const auto& f=s.m_forces;
    const auto& g=t.m_forces;
    CHECK(f.m_retain && g.m_retain && f.m_accelerationDirty==g.m_accelerationDirty);
    CHECK(near(f.m_linear,g.m_linear) && near(f.m_angular,g.m_angular));
    CHECK(near(f.m_linearStep,g.m_linearStep) && near(f.m_angularStep,g.m_angularStep));
    CHECK(near(s.m_force,t.m_force) && near(s.m_torque,t.m_torque));
    CHECK(near(s.m_linearVelocity,t.m_linearVelocity) && near(s.m_angularVelocity,t.m_angularVelocity));
    CHECK(near(s.m_pose.getOrigin(),t.m_pose.getOrigin()) && a.b.getActivationState()==b.b.getActivationState());
    CHECK(a.b.getCenterOfMassRotation().dot(b.b.getCenterOfMassRotation())>btScalar(.99999));
}
JointInfo info(const Joint& j) {
    JointInfo i;
    CHECK(j.info(i)==D6_OK && i.lastStatus==D6_OK && i.id==motor);
    return i;
}

void run(const Session& session,const char* prefix,Backend backend,bool asleep) {
    Scene source,dest,ordinary(false);
    btPhysXRuntimeSettings settings;
    settings.m_wakeCounterReset=btScalar(.875);
    CHECK(source.b.setPhysXRuntimeSettings(settings));
    btPhysXMotionSettings motion;
    motion.m_angularDamping=0;
    motion.m_disableGravity=true;
    CHECK(source.b.setPhysXMotionSettings(motion));
    Joint j;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setDrive(Drive::X,{0,128,8,0,1})==D6_OK);
    CHECK(p.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    CHECK(j.create(session,source.w,motor,nullptr,&source.b,p,backend)==D6_OK);
    source.step();
    auto& life=source.w.getConstraintLifecycle();
    CHECK(life.setRetainAccelerations(source.b,true).isOk());
    source.b.setCenterOfMassPose(Y,-btQuaternion::getIdentity());
    if (asleep) {
        CHECK(j.sleep()==D6_OK && source.b.getPhysXRuntime().m_sleeping);
    } else {
        // The motor controls X. Independent Y translation and X rotation
        // expose both retained acceleration and the one-shot velocity changes.
        CHECK(life.setForceAndTorque(source.b,4*Y,3*X,btPhysXForceMode::eFORCE).isOk());
        CHECK(life.setForceAndTorque(source.b,Y,X,btPhysXForceMode::eIMPULSE).isOk());
        CHECK(source.b.addPhysXForce(2*Y,X));
        CHECK(source.b.setPhysXWakeCounter(btScalar(.625)));
        const auto s=source.snapshot();
        CHECK(near(s.m_forces.m_linear,2*Y) && near(s.m_forces.m_angular,3*X));
        CHECK(near(s.m_forces.m_linearStep,Y/2) && near(s.m_forces.m_angularStep,X));
        CHECK(near(s.m_force,2*Y) && near(s.m_torque,X));
    }
    std::string file=std::string(prefix)+".runtime.XXXXXX";
    const int fd=::mkstemp(&file[0]);
    CHECK(fd>=0 && ::close(fd)==0);
    CHECK(Checkpoint::save(file.c_str(),source.w,{{actor,&source.b}})==D6_OK);
    Checkpoint saved;
    CHECK(saved.restore(file.c_str(),session,ordinary.w,{{actor,&ordinary.b}})==D6_INVALID);
    CHECK(!ordinary.b.getPhysXRuntime().enabled() && !ordinary.w.getNumConstraints() &&
          ordinary.b.getCenterOfMassPosition().isZero());
    CHECK(saved.restore(file.c_str(),session,dest.w,{{actor,&dest.b}})==D6_OK);
    auto* copy=saved.find(motor);
    CHECK(copy && info(*copy).sleeping==asleep && info(*copy).backend==backend);
    CHECK(dest.b.getCenterOfMassRotation().w()<0);
    compare(source,dest);
    if (asleep) {
        CHECK(j.wake()==D6_OK && copy->wake()==D6_OK);
        CHECK(!dest.b.getPhysXRuntime().m_sleeping);
    }
    const auto n=info(j).completed;
    for (unsigned step=1;step<=8;++step) {
        source.step(); dest.step();
        compare(source,dest);
        const auto a=info(j),b=info(*copy);
        CHECK(a.completed==n+step && b.completed==a.completed && b.feedbackValid);
        CHECK(near(a.forceB,b.forceB) && b.forceB.x()>7);
        if (!asleep) {
            const auto s=dest.snapshot();
            CHECK(s.m_forces.m_linearStep.isZero() && s.m_forces.m_angularStep.isZero());
            CHECK(near(s.m_forces.m_linear,2*Y) && near(s.m_forces.m_angular,3*X));
            CHECK(btFabs(s.m_linearVelocity.y()-(btScalar(.5)+(2*step+1)*dt))<btScalar(2e-5));
            CHECK(btFabs(s.m_angularVelocity.x()-(1+(3*step+1)*dt))<btScalar(2e-5));
        }
    }
    CHECK(saved.clear()==D6_OK && j.destroy()==D6_OK);
}
}

int main(int argc,char** argv) try {
    if (argc!=3) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (auto backend:{d6::Backend::PGS,d6::Backend::TGS})
        for (bool asleep:{false,true}) run(session,argv[2],backend,asleep);
    session.reset();
    CHECK(module.close()==D6_OK);
    std::puts("runtime_checkpoint PASS backends=2 archives=4 sleep=2 retained=2 replay=32");
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"runtime_checkpoint: %s\n",e.what());
    return 1;
}
