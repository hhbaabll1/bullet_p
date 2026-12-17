
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"
#include "BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h"

struct Reports : btPhysXContactSceneCallbacks, btPhysXConstraintBreakListener
{
    int breaks = 0, triggers = 0, contactHeaders = 0;
    btScalar normalImpulse = 0;

    unsigned int filterPair(const btPhysXContactSceneShape&,
                            const btPhysXContactSceneShape&, bool trigger) override
    {
        if (trigger) return BT_PHYSX_SCENE_TRIGGER_DEFAULT;
        return BT_PHYSX_SCENE_CONTACT_DEFAULT | BT_PHYSX_SCENE_DETECT_CCD |
               BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS |
               BT_PHYSX_SCENE_NOTIFY_LOST | BT_PHYSX_SCENE_NOTIFY_CCD |
               BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS |
               BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_POST_SOLVER_VELOCITY |
               BT_PHYSX_SCENE_CONTACT_EVENT_POSE;
    }
    void onConstraintBreak(const btPhysXConstraintBreak*, int count) override
    {
        breaks += count;
    }
    void onTrigger(const btPhysXContactSceneEvent*, int count) override
    {
        triggers += count;
    }
    void onContact(const btPhysXContactReport& h) override
    {
        ++contactHeaders;
        for (int i = 0; i < h.m_pairCount; ++i)
        {
            const auto& e = h.m_pairs[i];
            for (int j = 0; j < e.m_reportPointCount; ++j)
                normalImpulse += e.m_reportPoints[j].m_impulse.length();
        }
    }
};

template<class World>
bool configure(World& world, Reports& listener, btCollisionObject& moving)
{
    auto& r = world.getContactRouting();
    btPhysXContactSceneParameters p;
    p.m_enableCcd = true;
    p.m_ccdMaxPasses = 3;
    if (!r.setSceneContactGeneration(true, p).isOk()) return false;
    if (!r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
    btPhysXCcdBodySettings body;
    body.m_enableCcd = true;
    if (!r.setSceneCcdBodySettings(moving, body).isOk()) return false;
    r.setSceneCallbacks(&listener);
    return world.getConstraintLifecycle().setBreakListener(&listener).isOk();
}

#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
template bool configure<btPhysXTgsDynamicsWorld>(btPhysXTgsDynamicsWorld&,Reports&,btCollisionObject&);
template bool configure<btPhysXArticulationDynamicsWorld>(btPhysXArticulationDynamicsWorld&,Reports&,btCollisionObject&);
