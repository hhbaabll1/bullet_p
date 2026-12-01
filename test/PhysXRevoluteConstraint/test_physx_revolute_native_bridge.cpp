/*
 * Compare Bullet's Hinge solver, the existing Bullet-solved PhysX-style
 * Revolute rows, and an opt-in native PhysX CPU Revolute scene.
 * The shared-body case measures the limitation of sequential world stepping:
 * it is deliberately not presented as a jointly iterated hybrid solver.
 */
#include "BulletDynamics/ConstraintSolver/btHingeConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteNativeBridge.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#define CHECK(expression)                                                       \
    do {                                                                        \
        if (!(expression)) {                                                    \
            std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #expression); \
            return false;                                                       \
        }                                                                       \
    } while (0)

namespace
{
btTransform identity()
{
    return btTransform::getIdentity();
}

btTransform rotatedX(btScalar angle)
{
    return btTransform(btQuaternion(btVector3(1, 0, 0), angle), btVector3(0, 0, 0));
}

bool finite(btScalar value)
{
    return std::isfinite(static_cast<double>(value)) != 0;
}

struct RigidWorld
{
    btSphereShape shape;
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver solver;
    btDiscreteDynamicsWorld world;
    std::vector<btRigidBody*> bodies;
    std::vector<btTypedConstraint*> constraints;

    RigidWorld()
        : shape(btScalar(0.15)), dispatcher(&configuration),
          world(&dispatcher, &broadphase, &solver, &configuration)
    {
        world.setGravity(btVector3(0, 0, 0));
        world.getSolverInfo().m_numIterations = 40;
    }

    ~RigidWorld()
    {
        for (std::vector<btTypedConstraint*>::reverse_iterator it = constraints.rbegin();
             it != constraints.rend(); ++it)
        {
            world.removeConstraint(*it);
            delete *it;
        }
        for (std::vector<btRigidBody*>::reverse_iterator it = bodies.rbegin();
             it != bodies.rend(); ++it)
        {
            world.removeRigidBody(*it);
            delete *it;
        }
    }

    btRigidBody* addBody(btScalar mass, const btTransform& pose = identity())
    {
        btVector3 inertia(0, 0, 0);
        if (mass > 0)
            shape.calculateLocalInertia(mass, inertia);
        btRigidBody::btRigidBodyConstructionInfo info(mass, 0, &shape, inertia);
        btRigidBody* body = new btRigidBody(info);
        body->setCenterOfMassTransform(pose);
        body->setInterpolationWorldTransform(pose);
        body->setDamping(0, 0);
        body->setSleepingThresholds(0, 0);
        world.addRigidBody(body);
        bodies.push_back(body);
        return body;
    }

    void addConstraint(btTypedConstraint* constraint)
    {
        world.addConstraint(constraint, true);
        constraints.push_back(constraint);
    }
};

bool bulletHingeSolves()
{
    RigidWorld fixture;
    btRigidBody* anchor = fixture.addBody(0);
    btRigidBody* moving = fixture.addBody(1);
    fixture.addConstraint(new btHingeConstraint(*anchor, *moving, identity(), identity()));

    // Bullet Hinge leaves local Z free and removes angular velocity on X/Y.
    moving->setAngularVelocity(btVector3(4, 0, 2));
    fixture.world.stepSimulation(btScalar(0.01), 0, btScalar(0.01));
    const btVector3 omega = moving->getAngularVelocity();
    std::printf("bullet_hinge angular=(%.6g, %.6g, %.6g)\n",
                double(omega.x()), double(omega.y()), double(omega.z()));
    CHECK(finite(omega.x()) && finite(omega.z()));
    CHECK(btFabs(omega.x()) < btScalar(0.3));
    CHECK(btFabs(omega.z()) > btScalar(1.0));
    return true;
}

bool physXRowsSolvedByBullet()
{
    RigidWorld fixture;
    btRigidBody* moving = fixture.addBody(1);
    btPhysXRevoluteConstraint* joint =
        new btPhysXRevoluteConstraint(identity(), *moving, identity());
    btPhysXRevoluteParameters parameters;
    parameters.m_driveEnabled = true;
    parameters.m_driveVelocity = btScalar(2);
    parameters.m_driveForceLimit = btScalar(1000);
    if (!joint->setParameters(parameters).isOk())
    {
        delete joint;
        return false;
    }
    fixture.addConstraint(joint);
    fixture.world.stepSimulation(btScalar(0.02), 0, btScalar(0.02));
    const btVector3 omega = moving->getAngularVelocity();
    std::printf("physx_rows_bullet_solver angular=(%.6g, %.6g, %.6g)\n",
                double(omega.x()), double(omega.y()), double(omega.z()));
    CHECK(joint->getStatus().isOk());
    CHECK(btFabs(omega.x()) > btScalar(0.1));
    return true;
}

bool bulletHingeConstructionWithPhysXSolver()
{
    RigidWorld fixture;
    btRigidBody* anchor = fixture.addBody(0);
    btRigidBody* moving = fixture.addBody(1);
    const btHingeConstraint bulletDescription(*anchor, *moving, identity(), identity());
    // Bullet Hinge frees local Z; PhysX Revolute frees local X. Rotate each
    // joint frame so its X points along the original Bullet Z axis.
    const btTransform reaxis(btQuaternion(btVector3(0, 1, 0), -SIMD_HALF_PI),
                             btVector3(0, 0, 0));
    btPhysXRevoluteParameters parameters;
    btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
    CHECK(bridge.attach(anchor, moving,
                        bulletDescription.getAFrame() * reaxis,
                        bulletDescription.getBFrame() * reaxis,
                        parameters).isOk());
    moving->setAngularVelocity(btVector3(4, 0, 2));
    CHECK(bridge.step(btScalar(0.01)).isOk());
    const btVector3 omega = moving->getAngularVelocity();
    std::printf("bullet_build_physx_solve angular=(%.6g, %.6g, %.6g)\n",
                double(omega.x()), double(omega.y()), double(omega.z()));
    CHECK(btFabs(omega.x()) < btScalar(0.3));
    CHECK(btFabs(omega.z()) > btScalar(1));
    return true;
}

bool nativePhysXSolves(btPhysXNativeCpuSolver solverType)
{
    const btScalar dt = btScalar(1) / btScalar(120);
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1);
        btPhysXRevoluteParameters parameters;
        parameters.m_driveEnabled = true;
        parameters.m_driveVelocity = btScalar(2);
        parameters.m_driveForceLimit = btScalar(1000);
        btPhysXRevoluteNativeBridge bridge(solverType, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        CHECK(bridge.getSolverType() == solverType);
        for (int i = 0; i < 12; ++i)
            CHECK(bridge.step(dt).isOk());
        const btVector3 omega = moving->getAngularVelocity();
        std::printf("physx_native_%s_drive angular=(%.6g, %.6g, %.6g) angle=%.6g\n",
                    solverType == BT_PHYSX_NATIVE_CPU_PGS ? "pgs" : "tgs",
                    double(omega.x()), double(omega.y()), double(omega.z()),
                    double(bridge.getAngle()));
        CHECK(bridge.getStatus().isOk());
        CHECK(finite(bridge.getAngle()) && finite(bridge.getVelocity()));
        CHECK(btFabs(omega.x()) > btScalar(0.1));
        CHECK(btFabs(omega.y()) < btScalar(0.3));
        CHECK(btFabs(omega.z()) < btScalar(0.3));
    }
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1, rotatedX(btScalar(0.8)));
        btPhysXRevoluteParameters parameters;
        parameters.m_limitEnabled = true;
        parameters.m_lower = btScalar(-0.25);
        parameters.m_upper = btScalar(0.25);
        btPhysXRevoluteNativeBridge bridge(solverType, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        for (int i = 0; i < 24; ++i)
            CHECK(bridge.step(dt).isOk());
        const btScalar angle = bridge.getAngle();
        std::printf("physx_native_%s_limit angle=%.6g angular_x=%.6g\n",
                    solverType == BT_PHYSX_NATIVE_CPU_PGS ? "pgs" : "tgs",
                    double(angle), double(moving->getAngularVelocity().x()));
        CHECK(finite(angle));
        CHECK(btFabs(angle) < btScalar(0.7));
    }
    return true;
}

bool nativeUpdatesFramesAndFeedback()
{
    RigidWorld fixture;
    btRigidBody* moving = fixture.addBody(1, rotatedX(btScalar(0.4)));
    btConstraintLocalFrame worldA, worldB;
    worldA.m_space = BT_CONSTRAINT_WORLD_FRAME;
    worldB.m_space = BT_CONSTRAINT_WORLD_FRAME;
    btPhysXRevoluteParameters parameters;
    btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
    CHECK(bridge.attachFrames(0, moving, worldA, worldB, identity(), identity(),
                              parameters).isOk());
    CHECK(btFabs(bridge.getAngle()) < btScalar(0.02));
    CHECK(bridge.setFrames(identity(), identity()).isOk());
    CHECK(btFabs(bridge.getAngle()) > btScalar(0.2));

    parameters.m_driveEnabled = true;
    parameters.m_driveVelocity = btScalar(2);
    parameters.m_driveForceLimit = btScalar(1000);
    CHECK(bridge.setParameters(parameters).isOk());
    btPhysXRevoluteParameters invalid = parameters;
    invalid.m_lower = btScalar(1);
    invalid.m_upper = btScalar(-1);
    CHECK(!bridge.setParameters(invalid).isOk());
    CHECK(bridge.getStatus().isOk());
    btConstraintCommonParameters common;
    common.m_outputForce = true;
    common.m_inverseMassScale[1] = btScalar(0.75);
    common.m_inverseInertiaScale[1] = btScalar(0.5);
    CHECK(bridge.setCommonParameters(common).isOk());
    CHECK(bridge.step(btScalar(0.01)).isOk());
    btVector3 force, torque;
    bridge.getConstraintForce(force, torque);
    std::printf("native_updates angle=%.6g angular_x=%.6g torque=(%.6g, %.6g, %.6g)\n",
                double(bridge.getAngle()), double(moving->getAngularVelocity().x()),
                double(torque.x()), double(torque.y()), double(torque.z()));
    CHECK(finite(force.x()) && finite(torque.x()));
    CHECK(btFabs(moving->getAngularVelocity().x()) > btScalar(0.1));
    CHECK(!bridge.isBroken());
    return true;
}

bool nativeDynamicPair()
{
    RigidWorld fixture;
    btRigidBody* a = fixture.addBody(1);
    btRigidBody* b = fixture.addBody(1, rotatedX(btScalar(0.6)));
    btPhysXRevoluteParameters parameters;
    parameters.m_limitEnabled = true;
    parameters.m_lower = btScalar(-0.1);
    parameters.m_upper = btScalar(0.1);
    btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_TGS, btVector3(0, 0, 0));
    CHECK(bridge.attach(a, b, identity(), identity(), parameters).isOk());
    for (int i = 0; i < 40; ++i)
        CHECK(bridge.step(btScalar(1) / btScalar(120)).isOk());
    std::printf("native_pair relative_angle=%.6g a_x=%.6g b_x=%.6g\n",
                double(bridge.getAngle()), double(a->getAngularVelocity().x()),
                double(b->getAngularVelocity().x()));
    CHECK(finite(bridge.getAngle()));
    CHECK(btFabs(bridge.getAngle()) < btScalar(0.3));
    return true;
}

bool nativeEnableAndFreeSpin()
{
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1);
        moving->setAngularVelocity(btVector3(0, 3, 0));
        btPhysXRevoluteParameters parameters;
        btConstraintCommonParameters common;
        common.m_enabled = false;
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters, common).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        const btScalar disabled = btFabs(moving->getAngularVelocity().y());
        common.m_enabled = true;
        CHECK(bridge.setCommonParameters(common).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        const btScalar enabled = btFabs(moving->getAngularVelocity().y());
        std::printf("native_enable disabled_y=%.6g enabled_y=%.6g\n",
                    double(disabled), double(enabled));
        CHECK(disabled > btScalar(2));
        CHECK(enabled < btScalar(0.5));
    }
    btScalar speeds[2] = {0, 0};
    for (int mode = 0; mode < 2; ++mode)
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1);
        moving->setAngularVelocity(btVector3(3, 0, 0));
        btPhysXRevoluteParameters parameters;
        parameters.m_driveEnabled = true;
        parameters.m_driveVelocity = btScalar(1);
        parameters.m_driveForceLimit = btScalar(1000);
        parameters.m_freeSpin = mode != 0;
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        speeds[mode] = moving->getAngularVelocity().x();
    }
    std::printf("native_freespin braking=%.6g free=%.6g\n",
                double(speeds[0]), double(speeds[1]));
    CHECK(speeds[0] < btScalar(1.5));
    CHECK(speeds[1] > btScalar(2.5));
    return true;
}

bool nativeDriveForceAndImpulseCaps()
{
    btScalar speeds[2] = {0, 0};
    for (int mode = 0; mode < 2; ++mode)
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1);
        btPhysXRevoluteParameters parameters;
        parameters.m_driveEnabled = true;
        parameters.m_driveVelocity = btScalar(5);
        parameters.m_driveForceLimit = btScalar(0.1);
        parameters.m_driveLimitsAreForces = mode == 0;
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        speeds[mode] = moving->getAngularVelocity().x();
    }
    std::printf("native_drive_units force_cap=%.6g impulse_cap=%.6g\n",
                double(speeds[0]), double(speeds[1]));
    CHECK(speeds[0] > btScalar(0));
    CHECK(speeds[1] > speeds[0] * btScalar(10));
    return true;
}

bool nativeBreakAndExtendedLimit()
{
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1);
        moving->setAngularVelocity(btVector3(0, 10, 0));
        btPhysXRevoluteParameters parameters;
        btConstraintCommonParameters common;
        common.m_breakTorque = btScalar(0.01);
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters, common).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        std::printf("native_break broken=%d\n", int(bridge.isBroken()));
        CHECK(bridge.isBroken());
    }
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1, rotatedX(btScalar(3.5)));
        btPhysXRevoluteParameters parameters;
        parameters.m_limitEnabled = true;
        parameters.m_extendedLimits = true;
        parameters.m_lower = btScalar(-4);
        parameters.m_upper = btScalar(4);
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        std::printf("native_extended angle=%.6g\n", double(bridge.getAngle()));
        CHECK(finite(bridge.getAngle()));
        CHECK(btFabs(bridge.getAngle()) > btScalar(3));
    }
    return true;
}

bool nativeSpringAndBounceLimits()
{
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1, rotatedX(btScalar(0.8)));
        btPhysXRevoluteParameters parameters;
        parameters.m_limitEnabled = true;
        parameters.m_lower = btScalar(-0.25);
        parameters.m_upper = btScalar(0.25);
        parameters.m_stiffness = btScalar(40);
        parameters.m_damping = btScalar(4);
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_TGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        for (int i = 0; i < 60; ++i)
            CHECK(bridge.step(btScalar(0.01)).isOk());
        std::printf("native_spring angle=%.6g\n", double(bridge.getAngle()));
        CHECK(btFabs(bridge.getAngle()) < btScalar(0.7));
    }
    {
        RigidWorld fixture;
        btRigidBody* moving = fixture.addBody(1, rotatedX(btScalar(0.3)));
        moving->setAngularVelocity(btVector3(4, 0, 0));
        btPhysXRevoluteParameters parameters;
        parameters.m_limitEnabled = true;
        parameters.m_lower = btScalar(-0.25);
        parameters.m_upper = btScalar(0.25);
        parameters.m_restitution = btScalar(0.8);
        parameters.m_bounceThreshold = btScalar(0);
        btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
        CHECK(bridge.attach(0, moving, identity(), identity(), parameters).isOk());
        CHECK(bridge.step(btScalar(0.01)).isOk());
        std::printf("native_bounce angular_x=%.6g angle=%.6g\n",
                    double(moving->getAngularVelocity().x()), double(bridge.getAngle()));
        CHECK(moving->getAngularVelocity().x() < btScalar(0));
    }
    return true;
}

struct SharedResult
{
    btVector3 omega;
    btScalar physXAngle;
    bool valid;
    SharedResult() : omega(0, 0, 0), physXAngle(0), valid(false) {}
};

SharedResult runSharedBody(bool bulletFirst)
{
    SharedResult result;
    RigidWorld fixture;
    btRigidBody* anchor = fixture.addBody(0);
    btRigidBody* moving = fixture.addBody(1);
    btHingeConstraint* hinge =
        new btHingeConstraint(*anchor, *moving, identity(), identity());
    hinge->enableAngularMotor(true, btScalar(2), btScalar(100));
    fixture.addConstraint(hinge);

    btPhysXRevoluteParameters parameters;
    parameters.m_driveEnabled = true;
    parameters.m_driveVelocity = btScalar(2);
    parameters.m_driveForceLimit = btScalar(1000);
    btPhysXRevoluteNativeBridge bridge(BT_PHYSX_NATIVE_CPU_PGS, btVector3(0, 0, 0));
    if (!bridge.attach(0, moving, identity(), identity(), parameters).isOk())
        return result;

    const btScalar dt = btScalar(0.01);
    if (bulletFirst)
    {
        fixture.world.stepSimulation(dt, 0, dt);
        if (!bridge.step(dt).isOk()) return result;
    }
    else
    {
        if (!bridge.step(dt).isOk()) return result;
        fixture.world.stepSimulation(dt, 0, dt);
    }
    result.omega = moving->getAngularVelocity();
    result.physXAngle = bridge.getAngle();
    result.valid = finite(result.omega.x()) && finite(result.omega.z()) &&
                   finite(result.physXAngle);
    return result;
}

bool mixedSharedBodyShowsSequentialBoundary()
{
    const SharedResult bulletThenPhysX = runSharedBody(true);
    const SharedResult physXThenBullet = runSharedBody(false);
    CHECK(bulletThenPhysX.valid && physXThenBullet.valid);
    std::printf("mixed_shared bullet_then_physx angular=(%.6g, %.6g, %.6g); "
                "physx_then_bullet angular=(%.6g, %.6g, %.6g)\n",
                double(bulletThenPhysX.omega.x()), double(bulletThenPhysX.omega.y()),
                double(bulletThenPhysX.omega.z()), double(physXThenBullet.omega.x()),
                double(physXThenBullet.omega.y()), double(physXThenBullet.omega.z()));
    // Each independent backend solves its own allowed axis last. A shared body
    // is synchronized between complete steps, not coupled inside one island.
    CHECK(btFabs(bulletThenPhysX.omega.x()) > btScalar(0.1));
    CHECK(btFabs(physXThenBullet.omega.z()) > btScalar(0.1));
    CHECK(btFabs(bulletThenPhysX.omega.x() - physXThenBullet.omega.x()) > btScalar(0.2));
    CHECK(btFabs(bulletThenPhysX.omega.z() - physXThenBullet.omega.z()) > btScalar(0.2));
    return true;
}
}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2) return 2;
    struct Case { const char* name; bool (*run)(); };
    const Case cases[] = {
        {"bullet_hinge", bulletHingeSolves},
        {"physx_rows_bullet_solver", physXRowsSolvedByBullet},
        {"bullet_build_physx_solve", bulletHingeConstructionWithPhysXSolver},
        {"physx_pgs", []() { return nativePhysXSolves(BT_PHYSX_NATIVE_CPU_PGS); }},
        {"physx_tgs", []() { return nativePhysXSolves(BT_PHYSX_NATIVE_CPU_TGS); }},
        {"native_updates", nativeUpdatesFramesAndFeedback},
        {"native_pair", nativeDynamicPair},
        {"native_flags", nativeEnableAndFreeSpin},
        {"native_drive_units", nativeDriveForceAndImpulseCaps},
        {"native_break_extended", nativeBreakAndExtendedLimit},
        {"native_limit_response", nativeSpringAndBounceLimits},
        {"mixed_shared", mixedSharedBodyShowsSequentialBoundary}
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
        if (std::strcmp(argv[1], cases[i].name) == 0)
        {
            if (!cases[i].run()) return 1;
            std::printf("PASS %s (%s)\n", cases[i].name,
                        sizeof(btScalar) == 8 ? "double" : "float");
            return 0;
        }
    return 2;
}
