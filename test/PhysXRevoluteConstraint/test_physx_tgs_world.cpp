/* TGS world integration tests. Distributed under the Bullet zlib license. */
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include <cstdio>
#include <cstring>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); return false; } } while (0)

static btTransform pose(const btVector3& point = btVector3(0, 0, 0),
                        const btQuaternion& rotation = btQuaternion::getIdentity())
{ return btTransform(rotation, point); }

struct World
{
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    btPhysXTgsDynamicsWorld world;
    btSphereShape shape;
    World() : dispatcher(&config), world(&dispatcher, &broadphase, &config), shape(btScalar(.2))
    { world.setGravity(btVector3(0, 0, 0)); world.setTgsIterations(8, 2); }
    btRigidBody* add(btScalar mass, const btVector3& point,
                     const btQuaternion& rotation = btQuaternion::getIdentity())
    {
        btVector3 inertia(0, 0, 0);
        if (mass > 0) shape.calculateLocalInertia(mass, inertia);
        btRigidBody::btRigidBodyConstructionInfo info(mass, 0, &shape, inertia);
        btRigidBody* body = new btRigidBody(info);
        body->setWorldTransform(pose(point, rotation));
        body->setDamping(0, 0);
        world.addRigidBody(body);
        return body;
    }
    void remove(btRigidBody* body)
    { world.removeRigidBody(body); delete body; }
};

static bool hingeLimit()
{
    World w;
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0), btQuaternion(btVector3(1, 0, 0), btScalar(1)));
    btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
    btPhysXRevoluteParameters p;
    p.m_limitEnabled = true;
    p.m_lower = btScalar(-.5);
    p.m_upper = btScalar(.5);
    CHECK(hinge.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    CHECK(w.world.stepSimulation(btScalar(.1), 0, btScalar(.1)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount() >= 6);
    std::printf("hinge_limit omega=%.8g angle=%.8g\n",
        double(arm->getAngularVelocity().x()), double(hinge.getAngle()));
    CHECK(hinge.getAngle() < btScalar(.8));
    CHECK(arm->getAngularVelocity().x() <= btScalar(.01));
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

static bool hingeDrive()
{
    World w;
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0));
    btPhysXRevoluteConstraint hinge(*arm, pose(), pose());
    btPhysXRevoluteParameters p;
    p.m_driveEnabled = true;
    p.m_driveVelocity = 1;
    p.m_driveForceLimit = 10;
    CHECK(hinge.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    CHECK(w.world.stepSimulation(btScalar(.1), 0, btScalar(.1)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount() == 6);
    CHECK(arm->getAngularVelocity().x() < 0);
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

static bool hingeSoftLimit()
{
    World w;
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0),
        btQuaternion(btVector3(1, 0, 0), btScalar(1)));
    btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
    btPhysXRevoluteParameters p;
    p.m_limitEnabled = true;
    p.m_lower = btScalar(-.5);
    p.m_upper = btScalar(.5);
    p.m_stiffness = 50;
    p.m_damping = 4;
    CHECK(hinge.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(arm->getAngularVelocity().x() < 0);
    CHECK(hinge.getAngle() < btScalar(1));
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

static bool hingeRestitution()
{
    World w;
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0),
        btQuaternion(btVector3(1, 0, 0), btScalar(.7)));
    arm->setAngularVelocity(btVector3(3, 0, 0));
    btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
    btPhysXRevoluteParameters p;
    p.m_limitEnabled = true;
    p.m_lower = btScalar(-.5);
    p.m_upper = btScalar(.5);
    p.m_restitution = btScalar(.5);
    p.m_bounceThreshold = btScalar(.1);
    CHECK(hinge.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(arm->getAngularVelocity().x() < 0);
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

static bool hingeFreeSpin()
{
    World w;
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0));
    arm->setAngularVelocity(btVector3(4, 0, 0));
    btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
    btPhysXRevoluteParameters p;
    p.m_driveEnabled = true;
    p.m_driveVelocity = 2;
    p.m_driveForceLimit = 100;
    p.m_freeSpin = true;
    CHECK(hinge.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(arm->getAngularVelocity().x() > btScalar(3.5));
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

static bool mixedCategories(bool includeRope)
{
    World w;
    w.world.setTgsIterations(8, 2);
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0));
    btRigidBody* tool = w.add(1, btVector3(1, 0, 0));
    btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
    btPhysXFixedConstraint fixed(*arm, *tool, pose(btVector3(1, 0, 0)), pose());
    btDistanceConstraint rope(*tool, btVector3(0, 0, 0), btVector3(0, 0, 0));
    btDistanceConstraintParameters p;
    p.m_maxDistance = btScalar(1.1);
    CHECK(rope.setParameters(p).isOk());
    w.world.addConstraint(&hinge);
    w.world.addConstraint(&fixed);
    if (includeRope) w.world.addConstraint(&rope);
    tool->setLinearVelocity(btVector3(0, 2, 0));
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsStatus().isOk());
    CHECK(w.world.getTgsPreparedRowCount() >= (includeRope ? 11 : 10));
    std::printf("mixed_tgs arm_y=%.8g tool_y=%.8g arm_vy=%.8g tool_vy=%.8g rows=%d\n",
        double(arm->getWorldTransform().getOrigin().y()),
        double(tool->getWorldTransform().getOrigin().y()),
        double(arm->getLinearVelocity().y()), double(tool->getLinearVelocity().y()),
        w.world.getTgsPreparedRowCount());
    CHECK(btFabs(tool->getWorldTransform().getOrigin().y() -
                 arm->getWorldTransform().getOrigin().y()) < btScalar(.05));
    CHECK(btConstraintScalarFinite(arm->getLinearVelocity().y()));
    CHECK(btConstraintScalarFinite(tool->getLinearVelocity().y()));
    if (includeRope) w.world.removeConstraint(&rope);
    w.world.removeConstraint(&fixed);
    w.world.removeConstraint(&hinge);
    w.remove(tool);
    w.remove(arm);
    return true;
}

static bool activeDistanceAndFixed()
{
    {
        World w;
        btRigidBody* body = w.add(1, btVector3(1, 0, 0));
        btDistanceConstraint rope(*body, btVector3(0, 0, 0), btVector3(0, 0, 0));
        btDistanceConstraintParameters p;
        p.m_maxDistance = btScalar(.5);
        p.m_tolerance = 0;
        CHECK(rope.setParameters(p).isOk());
        w.world.addConstraint(&rope);
        CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
        CHECK(w.world.getTgsStatus().isOk());
        CHECK(w.world.getTgsPreparedRowCount() == 1);
        CHECK(body->getWorldTransform().getOrigin().x() < btScalar(1));
        w.world.removeConstraint(&rope);
        w.remove(body);
    }
    {
        World w;
        btRigidBody* body = w.add(1, btVector3(1, 0, 0));
        btPhysXFixedConstraint fixed(*body, pose(), pose());
        w.world.addConstraint(&fixed);
        CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
        CHECK(w.world.getTgsStatus().isOk());
        CHECK(w.world.getTgsPreparedRowCount() == 6);
        CHECK(body->getWorldTransform().getOrigin().x() < btScalar(1));
        w.world.removeConstraint(&fixed);
        w.remove(body);
    }
    return true;
}

static bool nativeReferenceScenes()
{
    const btScalar dt = btScalar(1) / btScalar(120);
    {
        World w;
        btRigidBody* arm = w.add(1, btVector3(0, 0, 0));
        btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
        btPhysXRevoluteParameters p;
        p.m_driveEnabled = true;
        p.m_driveVelocity = 2;
        p.m_driveForceLimit = 1000;
        CHECK(hinge.setParameters(p).isOk());
        w.world.addConstraint(&hinge);
        for (int i = 0; i < 12; ++i) CHECK(w.world.stepSimulation(dt, 0, dt) == 1);
        std::printf("ported_tgs_drive angular_x=%.8g angle=%.8g\n",
            double(arm->getAngularVelocity().x()), double(hinge.getAngle()));
        CHECK(btFabs(arm->getAngularVelocity().x() - btScalar(2)) < btScalar(.02));
        CHECK(btFabs(hinge.getAngle() - btScalar(.2)) < btScalar(.02));
        w.world.removeConstraint(&hinge);
        w.remove(arm);
    }
    {
        World w;
        btRigidBody* arm = w.add(1, btVector3(0, 0, 0),
            btQuaternion(btVector3(1, 0, 0), btScalar(.8)));
        btPhysXRevoluteConstraint hinge(pose(), *arm, pose());
        btPhysXRevoluteParameters p;
        p.m_limitEnabled = true;
        p.m_lower = btScalar(-.25);
        p.m_upper = btScalar(.25);
        CHECK(hinge.setParameters(p).isOk());
        w.world.addConstraint(&hinge);
        for (int i = 0; i < 24; ++i) CHECK(w.world.stepSimulation(dt, 0, dt) == 1);
        std::printf("ported_tgs_limit angle=%.8g angular_x=%.8g\n",
            double(hinge.getAngle()), double(arm->getAngularVelocity().x()));
        CHECK(btFabs(hinge.getAngle() - btScalar(.25)) < btScalar(.02));
        CHECK(btFabs(arm->getAngularVelocity().x()) < btScalar(.02));
        w.world.removeConstraint(&hinge);
        w.remove(arm);
    }
    return true;
}

static bool unsupportedPaths()
{
    {
        World w;
        btRigidBody* a = w.add(1, btVector3(0, 0, 0));
        btRigidBody* b = w.add(1, btVector3(1, 0, 0));
        btPoint2PointConstraint joint(*a, *b, btVector3(0, 0, 0), btVector3(0, 0, 0));
        w.world.addConstraint(&joint);
        CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == -1);
        CHECK(w.world.getTgsStatus().m_code == BT_CONSTRAINT_UNSUPPORTED);
        w.world.removeConstraint(&joint);
        w.remove(b);
        w.remove(a);
    }
    {
        World w;
        btRigidBody* a = w.add(1, btVector3(0, 0, 0));
        btRigidBody* b = w.add(1, btVector3(.1, 0, 0));
        // No TGS joint was selected: Bullet's native collision/contact path
        // handles the pair instead of rejecting contact in this world.
        CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
        CHECK(w.world.getTgsStatus().isOk());
        w.remove(b);
        w.remove(a);
    }
    return true;
}

static bool selectableBackend()
{
    World w;
    w.world.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
    btRigidBody* arm = w.add(1, btVector3(0, 0, 0));
    btPhysXRevoluteConstraint hinge(*arm, pose(), pose());
    w.world.addConstraint(&hinge);
    CHECK(w.world.setConstraintBackend(&hinge, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
    CHECK(w.world.getConstraintBackend(&hinge) == BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsPreparedRowCount() >= 5);
    CHECK(w.world.setConstraintBackend(&hinge, BT_CONSTRAINT_BACKEND_BULLET).isOk());
    CHECK(w.world.getConstraintBackend(&hinge) == BT_CONSTRAINT_BACKEND_BULLET);
    CHECK(w.world.stepSimulation(btScalar(.02), 0, btScalar(.02)) == 1);
    CHECK(w.world.getTgsPreparedRowCount() == 0);
    w.world.removeConstraint(&hinge);
    w.remove(arm);
    return true;
}

int main(int argc, char** argv)
{
    if (argc != 2) return 2;
    bool ok = false;
    if (!std::strcmp(argv[1], "hinge_limit")) ok = hingeLimit();
    else if (!std::strcmp(argv[1], "hinge_drive")) ok = hingeDrive();
    else if (!std::strcmp(argv[1], "hinge_soft_limit")) ok = hingeSoftLimit();
    else if (!std::strcmp(argv[1], "hinge_restitution")) ok = hingeRestitution();
    else if (!std::strcmp(argv[1], "hinge_free_spin")) ok = hingeFreeSpin();
    else if (!std::strcmp(argv[1], "mixed_categories")) ok = mixedCategories(true);
    else if (!std::strcmp(argv[1], "mixed_fixed_hinge")) ok = mixedCategories(false);
    else if (!std::strcmp(argv[1], "active_distance_fixed")) ok = activeDistanceAndFixed();
    else if (!std::strcmp(argv[1], "native_reference_scenes")) ok = nativeReferenceScenes();
    else if (!std::strcmp(argv[1], "unsupported_paths")) ok = unsupportedPaths();
    else if (!std::strcmp(argv[1], "selectable_backend")) ok = selectableBackend();
    else return 2;
    return ok ? 0 : 1;
}
