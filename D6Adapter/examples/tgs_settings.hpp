#pragma once
#include <d6adapter/world.hpp>
#include <BulletDynamics/Dynamics/btPhysXContactRouting.h>
#include <stdexcept>

namespace migrated {
inline void requireSetting(bool ok) {
    if (!ok) throw std::runtime_error("invalid TGS example settings");
}
using d6::Axis;
using d6::Parameters;
using d6::Session;
inline Parameters shaft(const Session& s,Axis freeAxis,bool driven) {
    Parameters p;
    requireSetting(Parameters::defaults(s,p)==D6_OK);
    for (unsigned i=0;i<6;++i)
        requireSetting(p.setMotion(Axis(i),Axis(i)==freeAxis?d6::Motion::Free:d6::Motion::Locked)==D6_OK);
    if (driven) {
        requireSetting(p.setAngularMode(D6_SWING_TWIST)==D6_OK);
        requireSetting(p.setDrive(d6::Drive::Twist,{1024,16,4,0,1})==D6_OK);
        D6Pose goal=d6::identityPose();
        goal.q={.6f,0,0,.8f};
        requireSetting(p.setTarget(goal,{0,0,0},{0,0,0})==D6_OK);
        p.useForceLimits(true);
    }
    return p;
}

// In a new scene, explicitly select CPU PCM, the pair's TGS backend and PATCH.
// The material belongs to the two collision shapes, not to a synthetic manifold.
inline void patch(btPhysXTgsDynamicsWorld& w,btRigidBody& ball,btRigidBody& floor,btScalar mu) {
    auto& route=w.getContactRouting();
    btPhysXContactSceneParameters setup;
    setup.m_narrowPhase.m_enablePcm=true;
    requireSetting(route.setSceneContactGeneration(true,setup).isOk());
    btPhysXContactPairSettings pair;
    pair.m_enablePatchFriction=true;
    requireSetting(route.setPairBackend(ball,floor,BT_CONSTRAINT_BACKEND_PHYSX_TGS,pair).isOk());
    btPhysXContactSceneShapeSettings shape;
    shape.m_material.m_values.m_staticFriction=mu;
    shape.m_material.m_values.m_dynamicFriction=mu;
    requireSetting(route.setSceneShapeSettings(ball,shape).isOk());
    requireSetting(route.setSceneShapeSettings(floor,shape).isOk());
}
}
