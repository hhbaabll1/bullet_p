
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamics.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

bool runTree(btPhysXArticulation& tree, btPhysXArticulationDynamicsWorld* world,
             const btPhysXArticulationTgsInput& input, btPhysXArticulationCache& cache)
{
    using F = btPhysXArticulationCacheFlag;
    if (tree.getDofCount() == 0 || !tree.createCache(cache).isOk()) return false;
    if (!tree.copyInternalStateToCache(cache).isOk()) return false;
    cache.m_jointVelocity[0] = btScalar(.25);
    const auto applied = world ? world->applyArticulationCache(tree,cache,F::eVELOCITY)
                               : tree.applyCache(cache,F::eVELOCITY);
    if (!applied.isOk()) return false;
    const btScalar dt = btScalar(1)/120;
    if (world)
    {
        if (world->stepSimulation(dt,0) != 1 || !world->getArticulationStatus().isOk()) return false;
    }
    else
    {
        btPhysXArticulationTgs tgs;
        if (!tgs.step(tree,dt,input).isOk()) return false;
    }
    if (!tree.copyInternalStateToCache(cache,F::eALL|F::eLINK_INCOMING_JOINT_FORCE).isOk()) return false;
    btPhysXArticulationDynamics query;
    const auto ready = world ? world->commonInit(tree,query)
                             : query.commonInit(tree,input.m_gravity,input.m_armature);
    return ready.isOk() && query.computeDenseJacobian(cache).isOk()
        && query.computeMassMatrix(cache).isOk() && query.computeGravityCompensation(cache).isOk();
}
