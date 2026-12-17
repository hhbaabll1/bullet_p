
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

template<class World>
bool configure(World& world, btTypedConstraint& migrated,
               btCollisionObject* bulletA = nullptr, btCollisionObject* bulletB = nullptr)
{
    auto& route = world.getContactRouting();
    btPhysXCpuSceneSettings policy;
    policy.m_enabled = true;
    policy.m_externalForcesEveryIteration = true;
    policy.m_enhancedDeterminism = true;
    policy.m_enableBodyAccelerations = true;
    policy.m_enableSolverResidualReporting = true;
    policy.m_enableActiveActors = true;
    if (!route.setCpuSceneSettings(policy).isOk()) return false;
    if (!route.setSceneContactGeneration(true).isOk()) return false;
    if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
    if (!world.setConstraintBackend(&migrated, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
        return false;
    if (bulletA && bulletB)
        return route.setPairBackend(*bulletA, *bulletB, BT_CONSTRAINT_BACKEND_BULLET).isOk();
    return !bulletA && !bulletB;
}

#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
template bool configure<btPhysXTgsDynamicsWorld>(btPhysXTgsDynamicsWorld&,btTypedConstraint&,btCollisionObject*,btCollisionObject*);
template bool configure<btPhysXArticulationDynamicsWorld>(btPhysXArticulationDynamicsWorld&,btTypedConstraint&,btCollisionObject*,btCollisionObject*);
