// One external D6 drives a body shared with one native Bullet joint or contact.
#include <d6adapter/world.hpp>
#include "pgs_joints.hpp"
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
using namespace pgs;
void check(D6Status status) {
    if (status!=D6_OK) throw std::runtime_error(d6::statusMessage(status));
}

void run(const d6::Session& session,Case scene) {
    const bool contact=scene==Contact;
    const btScalar dt=btScalar(1)/64;
    const btVector3 zero(0,0,0),inertia(1,1,1);
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broadphase;
    btSphereShape ball(.5f);
    btStaticPlaneShape plane(btVector3(0,1,0),0);
    btCollisionShape* shape=contact?static_cast<btCollisionShape*>(&plane):&ball;
    btRigidBody driver(1,nullptr,&ball,contact?zero:inertia);
    btRigidBody other(contact?0:1,nullptr,shape,contact?zero:inertia);
    btJointFeedback reaction{};
    std::unique_ptr<btTypedConstraint> native(makeJoint(scene,driver,other));
    btPhysXTgsDynamicsWorld world(&dispatcher,&broadphase,&cfg);
    world.setGravity(zero);
    world.getSolverInfo().m_numIterations=32;
    world.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING|SOLVER_USE_2_FRICTION_DIRECTIONS;

    d6::Parameters p;
    check(d6::Parameters::defaults(session,p));
    p.useForceLimits(true);
    auto target=d6::identityPose();
    if (contact) {
        // Press the sphere down while driving it along X. Zero inertia prevents rolling.
        driver.setCenterOfMassPose(btVector3(0,.5f,0),btQuaternion::getIdentity());
        driver.setFriction(.5f);
        other.setFriction(1);
        auto anchor=d6::identityPose();
        anchor.p.y=.5f;
        check(p.setFrame(0,d6::FrameSpace::World,anchor));
        for (auto axis:{d6::Drive::X,d6::Drive::Y})
            check(p.setDrive(axis,{512,24,128,0,1}));
        target.p={1.f/16,-1.f/32,0};
    } else {
        check(p.setDrive(d6::Drive::Y,{4096,64,1024,0,1}));
        target.p.y=.125f;
    }
    check(p.setTarget(target,{0,0,0},{0,0,0}));
    world.addRigidBody(&driver);
    world.addRigidBody(&other);
    d6::Joint external;
    check(external.create(session,world,601,nullptr,&driver,p,d6::Backend::PGS));
    if (native) {
        native->setJointFeedback(&reaction);
        native->enableFeedback(true);
        check(d6::addBulletPGS(world,*native,true));
    }
    const int steps=world.stepSimulation(dt,0);
    if (native) world.removeConstraint(native.get());
    if (steps!=1 || !world.getTgsStatus().isOk()) throw std::runtime_error("PGS step failed");
    d6::JointInfo info;
    check(external.info(info));
    if (!info.feedbackValid || info.prepareCalls!=1 || !(btFabs(info.forceB.y())>0))
        throw std::runtime_error("missing D6 reaction");
    if (native) {
        const auto fy=reaction.m_appliedForceBodyB.y();
        if (!(fy>0 && other.getLinearVelocity().y()>0)) throw std::runtime_error("missing joint reaction");
        std::printf("native_pgs %s vy=%.8g followerVy=%.8g d6Fy=%.8g nativeFy=%.8g\n",
                    names[scene],double(driver.getLinearVelocity().y()),double(other.getLinearVelocity().y()),
                    double(info.forceB.y()),double(fy));
    } else {
        btScalar normal=0,friction=0;
        for (int i=0;i<dispatcher.getNumManifolds();++i) {
            const auto* manifold=dispatcher.getManifoldByIndexInternal(i);
            for (int j=0;j<manifold->getNumContacts();++j) {
                const auto& pt=manifold->getContactPoint(j);
                normal+=pt.getAppliedImpulse()/dt;
                friction+=btSqrt(pt.m_appliedImpulseLateral1*pt.m_appliedImpulseLateral1+
                                 pt.m_appliedImpulseLateral2*pt.m_appliedImpulseLateral2)/dt;
            }
        }
        if (!(normal>0 && friction>0 && info.forceB.x()>0 && info.forceB.y()<0))
            throw std::runtime_error("missing normal or friction reaction");
        std::printf("native_pgs %s vx=%.8g d6Fx=%.8g d6Fy=%.8g normal=%.8g friction=%.8g\n",
                    names[scene],double(driver.getLinearVelocity().x()),double(info.forceB.x()),
                    double(info.forceB.y()),double(normal),double(friction));
    }
    check(external.destroy());
    world.removeRigidBody(&other);
    world.removeRigidBody(&driver);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) { std::fprintf(stderr,"Usage: pgs_example /absolute/path/libD6Prep.so\n"); return 2; }
    d6::Module module;
    d6::Session session;
    check(module.open(argv[1]));
    check(module.acquire(session));
    for (auto scene:{Point,Hinge,Slider,Fixed,Generic,Contact}) run(session,scene);
    session.reset();
    check(module.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
