// Standalone consumer for the installed headers and archive. No SDK includes.
#include <d6adapter/joint.hpp>
#ifdef D6_TEST_REFERENCED
#include <d6adapter/world.hpp>
#endif
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <cmath>
#include <cstdio>
#include <stdexcept>

static void check(D6Status rc) {
    if (rc!=D6_OK) throw std::runtime_error(d6::statusMessage(rc));
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module provider;
    d6::Session session;
    check(provider.open(argv[1]));
    check(provider.acquire(session));

    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    btSphereShape shape(.1f);
    btRigidBody body(1,nullptr,&shape,btVector3(1,1,1));
#ifdef D6_TEST_REFERENCED
    d6::World world(&dispatcher,&broadphase,&config);
#else
    btPhysXTgsDynamicsWorld world(&dispatcher,&broadphase,&config);
#endif
    world.setGravity(btVector3(0,0,0));
    world.setTgsIterations(8,2);
    body.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&body,1,0);

    d6::Parameters p;
    check(d6::Parameters::defaults(session,p));
    for (auto axis:{d6::Axis::Y,d6::Axis::Z,d6::Axis::Twist,d6::Axis::Swing1,d6::Axis::Swing2})
        check(p.setMotion(axis,d6::Motion::Locked));
    check(p.setDrive(d6::Drive::X,{120,24,100,0,1}));
    auto target=d6::identityPose();
    target.p.x=.5f;
    check(p.setTarget(target,{0,0,0},{0,0,0}));
    d6::Joint joint;
#ifdef D6_TEST_REFERENCED
    check(joint.createReferenced(session,world,601,nullptr,&body,p,d6::Backend::PGS));
    auto* const ref=joint.coordinate();
#else
    check(joint.create(session,world,601,nullptr,&body,p,d6::Backend::PGS));
#endif
    session.reset();  // The joint pins the provider.
    for (int phase=0;phase<2;++phase) {
        if (phase) {
            check(joint.parameters(p));
            target.p.x=-.25f;
            check(p.setTarget(target,{0,0,0},{0,0,0}));
            check(joint.update(p,d6::Backend::TGS));
        }
        for (int i=0;i<256;++i) {
            if (world.stepSimulation(btScalar(1)/128,0)!=1 || !world.getTgsStatus().isOk())
                throw std::runtime_error("host simulation failed");
        }
        d6::JointInfo info;
        check(joint.info(info));
#ifdef D6_TEST_REFERENCED
        btPhysXTgsJointRows rows;
        check(joint.lastRows(rows));
        if (!ref || joint.coordinate()!=ref || rows.m_owner!=ref || rows.m_rows.size()!=6 ||
            !info.feedbackValid || world.lastStatus()!=D6_OK)
            throw std::runtime_error("external D6 snapshot mismatch");
#endif
        const double x=body.getCenterOfMassPosition().x();
        std::printf("bytes=%zu backend=%s revision=%llu calls=%llu x=%.8f target=%.3f\n",
                    sizeof(btScalar),info.backend==d6::Backend::PGS?"PGS":"TGS",
                    (unsigned long long)info.revision,(unsigned long long)info.prepareCalls,x,target.p.x);
        if (!std::isfinite(x) || std::abs(x-target.p.x)>.001 || info.id!=601 ||
            info.revision!=unsigned(phase+1) || info.prepareCalls!=256u*(phase+1) ||
            info.backend!=(phase?d6::Backend::TGS:d6::Backend::PGS) || info.lastStatus!=D6_OK)
            throw std::runtime_error("drive target or joint state mismatch");
    }
    check(joint.destroy());
    world.removeRigidBody(&body);
    check(provider.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
