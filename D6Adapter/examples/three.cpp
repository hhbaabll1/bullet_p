// One world and three unit masses. Only the external D6 changes backend.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cstdio>
#include <stdexcept>

namespace {
void check(D6Status status) {
    if (status!=D6_OK) throw std::runtime_error(d6::statusMessage(status));
}

void run(const d6::Session& session) {
    const btVector3 zero(0,0,0),inertia(1,1,1);
    const auto id=btTransform::getIdentity();
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody a(1,nullptr,&shape,inertia),b(1,nullptr,&shape,inertia),c(1,nullptr,&shape,inertia);
    btJointFeedback feedback{};
    btPoint2PointConstraint p2p(a,b,zero,zero);
    p2p.setJointFeedback(&feedback);
    p2p.enableFeedback(true);
    btPhysXFixedConstraint fixed(a,c,id,id);
    d6::World w(&dispatcher,&broad,&config);
    w.setGravity(zero);
    w.setTgsIterations(8,2);
    w.getSolverInfo().m_numIterations=10;
    for (auto* body:{&a,&b,&c}) w.addRigidBody(body,1,0); // Coincident centers, no contacts.

    d6::Parameters p;
    check(d6::Parameters::defaults(session,p));
    p.useForceLimits(true);
    check(p.setDrive(d6::Drive::Y,{0,128,16,0,1}));
    check(p.setTarget(d6::identityPose(),{0,8,0},{0,0,0}));
    d6::Joint motor;
    check(motor.create(session,w,601,nullptr,&a,p,d6::Backend::PGS));
    check(d6::addBulletPGS(w,p2p,true));
    check(d6::addPhysXTGS(w,fixed,true));

    const btScalar dt=btScalar(1)/128;
    const int steps=4;
    const auto momentum=[&]() {
        return a.getLinearVelocity().y()+b.getLinearVelocity().y()+c.getLinearVelocity().y();
    };
    for (int phase=0;phase<3;++phase) {
        const bool tgs=phase==1;
        const auto route=tgs?d6::Backend::TGS:d6::Backend::PGS;
        if (phase) check(motor.setBackend(route));

        // Each outer call advances four physical substeps under both loads.
        const auto before=momentum();
        b.applyCentralForce(btVector3(0,-2,0));
        c.applyCentralForce(btVector3(0,-5,0));
        if (w.stepSimulation(steps*dt,steps,dt)!=steps || !w.getTgsStatus().isOk())
            throw std::runtime_error("simulation failed");
        check(w.lastStatus());
        d6::JointInfo info;
        check(motor.info(info));
        const int si=w.getBulletPreparedJointRowCount(),tg=w.getTgsPreparedRowCount();
        const int overlap=w.getInterleavedIterationCount();
        if (info.backend!=route || info.prepareCalls!=uint64_t((phase+1)*steps) ||
            w.getConstraintBackend(&p2p)!=BT_CONSTRAINT_BACKEND_BULLET ||
            w.getConstraintBackend(&fixed)!=BT_CONSTRAINT_BACKEND_PHYSX_TGS ||
            w.getNumConstraints()!=3 || si!=(tgs?3:4) || tg!=(tgs?7:6) ||
            w.getBulletPreparedContactRowCount()!=0 || overlap!=10)
            throw std::runtime_error("unexpected solver routing");

        // Feedback describes the final substep. Internal reactions cancel in
        // the full phase momentum balance, leaving (16 - 2 - 5) newtons.
        const auto fy=info.forceB.y(),p2pFy=feedback.m_appliedForceBodyB.y();
        const auto fixedFy=fixed.getPhysXTgsFeedback().m_forceB.y();
        if (!info.feedbackValid || !(btFabs(fy-16)<1e-4 && p2pFy>0 && fixedFy>0 &&
            btFabs(momentum()-before-9*steps*dt)<1e-4))
            throw std::runtime_error("missing load transfer or incorrect total momentum");
        std::printf("three_way phase=%d d6=%s substeps=%d calls=%llu bulletRows=%d tgsRows=%d "
                    "interleaved=%d d6Fy=%.8g p2pFy=%.8g fixedFy=%.8g vy=%.8g\n",
                    phase+1,tgs?"TGS":"PGS",steps,static_cast<unsigned long long>(info.prepareCalls),
                    si,tg,overlap,double(fy),double(p2pFy),double(fixedFy),double(a.getLinearVelocity().y()));
    }
    w.removeConstraint(&fixed);
    w.removeConstraint(&p2p);
    check(motor.destroy());
    for (auto* body:{&c,&b,&a}) w.removeRigidBody(body);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) { std::fprintf(stderr,"Usage: three_example /absolute/path/libD6Prep.so\n"); return 2; }
    d6::Module module;
    d6::Session session;
    check(module.open(argv[1]));
    check(module.acquire(session));
    run(session);
    session.reset();
    check(module.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
