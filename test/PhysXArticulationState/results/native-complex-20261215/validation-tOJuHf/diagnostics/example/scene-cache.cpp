#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
template <typename World>
bool check(World& world, btPersistentManifold& manifold, World& rebuilt,btPersistentManifold& rebuiltManifold)
{
    btPhysXContactPatchCache patches;
    auto saved = world.getContactRouting().saveScenePatchCache(manifold, patches);
    if (!saved.isOk()) return false;
    rebuilt.performDiscreteCollisionDetection();
    auto restored = rebuilt.getContactRouting().restoreScenePatchCache(rebuiltManifold, patches);
    return restored.isOk();
}
template bool check<btPhysXTgsDynamicsWorld>(btPhysXTgsDynamicsWorld&,btPersistentManifold&,btPhysXTgsDynamicsWorld&,btPersistentManifold&);
template bool check<btPhysXArticulationDynamicsWorld>(btPhysXArticulationDynamicsWorld&,btPersistentManifold&,btPhysXArticulationDynamicsWorld&,btPersistentManifold&);
