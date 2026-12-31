#pragma once
#include "joint.hpp"
#include <BulletDynamics/ConstraintSolver/btConstraintSolver.h>
#include <unordered_map>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <vector>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

// Register a caller-owned native Bullet joint and select SI for this object
// only. On success, remove it with world.removeConstraint(&joint) before
// destroying it. Native contacts require no constraint registration.
D6Status addBulletPGS(btPhysXTgsDynamicsWorld& world,btTypedConstraint& joint,
                      bool disableCollision=false);

// Caller-owned migrated rigid joints (Distance through RackAndPinion).
// External D6 handles still register via Joint::create or createReferenced.
// PhysX contacts use the host's getContactRouting() separately.
D6Status addPhysXTGS(btPhysXTgsDynamicsWorld& world,btTypedConstraint& joint,
                     bool disableCollision=false);

// One host world. Its virtual substep hook prepares registered D6 subtypes
// before either solver, without taking over application tick callbacks.
namespace detail { struct RestoreGroup; class CacheSolver; }
class World : public btPhysXTgsDynamicsWorld {
    friend class Joint;
    friend struct LifecycleAccess;
    friend class Checkpoint;
    std::shared_ptr<detail::RestoreGroup> restored_;
    void dropRestored(bool shutdown);
    friend struct Joint::State;
    std::vector<std::shared_ptr<Joint::State>> handles_;
    D6Status status_=D6_OK;
    friend class detail::CacheSolver;
    bool stepping_=false,started_=false;
    std::unique_ptr<btConstraintSolver> cacheSolver_;
    std::unordered_map<btTypedConstraint*,Joint::State*> cacheOwners_;
    bool seedFor(btTypedConstraint*,int,btScalar,btScalar&);
    void collectImpulse(btTypedConstraint*,int,btScalar,btScalar,btScalar);
    void forget(Joint::State*) noexcept;
    bool referenced(btTypedConstraint*,bool disconnect);
    bool containsId(uint64_t) const noexcept;
    void collect() noexcept;
protected:
    void internalSingleStepSimulation(btScalar dt) override;
public:
    World(btDispatcher* d,btBroadphaseInterface* b,btCollisionConfiguration* c)
        :btPhysXTgsDynamicsWorld(d,b,c) {}
    ~World() override;
    // Install before registering constraints. The host's private interleaved
    // solver cannot consume SI warm starts. It continues to solve cold.
    D6Status enablePgsCache();
    World(const World&)=delete;
    World& operator=(const World&)=delete;
    int stepSimulation(btScalar dt,int maxSteps=1,btScalar fixedDt=btScalar(1)/60) override;
    D6Status lastStatus() const noexcept { return status_; }
    void removeConstraint(btTypedConstraint*) override;
    void removeRigidBody(btRigidBody*) override;
};
}
}
