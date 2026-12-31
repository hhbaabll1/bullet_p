// A native Bullet point-to-point joint between two unit masses.
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <cstdio>

struct PointObserver final : btSolverHooks {
    const btTypedConstraint& point;
    bool completed = false;
    btScalar first = 0, finalImpulse = 0;
    explicit PointObserver(const btTypedConstraint& p) : point(p) {}

    btSolverRowKey identify(const btTypedConstraint& owner, int source) override {
        // The application tracks only the X row of joint 42.
        if (&owner == &point && source == 0) return btSolverRowKey(42, 1);
        return btSolverRowKey();
    }
    bool batch(const btSolverEvent& event, const btSolverBatch& view) override {
        btSolverRowSample row;
        if (event.backend != BT_HOOK_SI || view.size() != 1 || !view.read(0, row) ||
            row.key.owner != 42 || row.key.row != 1) return false;
        // The host applies the matching velocity change once. The normal
        // Bullet kernel then solves all three rows, including the selected X row.
        if (event.kind == BT_HOOK_PREPARED) return view.seed(0, btScalar(-0.125));
        if (event.kind == BT_HOOK_BEFORE && event.iteration == 0) first = row.impulse;
        if (event.kind == BT_HOOK_WRITEBACK) finalImpulse = row.impulse;
        return true;
    }
    void complete(bool success, int steps) override { completed = success && steps == 1; }
};

int main() {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broadphase;
    btSphereShape shape(btScalar(0.1));
    const btVector3 inertia(1,1,1), zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,inertia), b(1,nullptr,&shape,inertia);
    btPoint2PointConstraint point(a,b,zero,zero);
    btPhysXTgsDynamicsWorld world(&dispatcher,&broadphase,&cfg);
    world.setGravity(zero);
    world.addRigidBody(&a,1,0);
    world.addRigidBody(&b,1,0);
    world.addConstraint(&point,true);
    a.setLinearVelocity(btVector3(1,0,0));
    PointObserver observer(point);
    const btScalar dt = btScalar(1)/128;
    const bool routed = world.setConstraintBackend(&point, BT_CONSTRAINT_BACKEND_BULLET).isOk();
    const int steps = routed ? btStepWithSolverHooks(world,observer,dt,1,dt) : -1;
    const btScalar va = a.getLinearVelocity().x(), vb = b.getLinearVelocity().x();
    world.removeConstraint(&point);
    world.removeRigidBody(&a);
    world.removeRigidBody(&b);
    std::printf("scalar_bytes=%zu first=%g final=%g velocity_A=%g velocity_B=%g\n",
                sizeof(btScalar),double(observer.first),double(observer.finalImpulse),double(va),double(vb));
    return steps == 1 && observer.completed && observer.first == btScalar(-0.125) &&
           btFabs(observer.finalImpulse + btScalar(0.5)) < 1e-6 &&
           btFabs(va - btScalar(0.5)) < 1e-6 && btFabs(vb - btScalar(0.5)) < 1e-6 ? 0 : 1;
}
