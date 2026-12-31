#pragma once
// Optional PhysX-side header. Never include PhysX in the Bullet host translation unit.
#include <extensions/PxD6Joint.h>
#include <foundation/PxFoundation.h>
namespace d6u {
namespace detail {
inline bool invalid(const char* what,int line) {
    PxGetFoundation().error(physx::PxErrorCode::eINVALID_PARAMETER,__FILE__,line,"%s",what);
    return false;
}
}
// These functions require a live joint and SDK write access outside simulation.
// Always forward the raw pose. PhysX normalizes it once inside the actual setter.
inline bool setLocalPose(physx::PxD6Joint& j,physx::PxJointActorIndex::Enum slot,
                         const physx::PxTransform& pose) {
    using Index=physx::PxJointActorIndex;
    if((slot!=Index::eACTOR0 && slot!=Index::eACTOR1) || !pose.isSane())
        return detail::invalid("D6: invalid local pose or actor index",__LINE__);
    j.setLocalPose(slot,pose);
    return true;
}
inline bool setDrivePosition(physx::PxD6Joint& j,const physx::PxTransform& pose,bool wake=true) {
    if(!pose.isSane())return detail::invalid("D6: invalid drive pose",__LINE__);
    j.setDrivePosition(pose,wake);
    return true;
}
// Reject the entire pose edit before the first SDK write. Snapshot aliased getters.
inline bool setPoses(physx::PxD6Joint& j,physx::PxTransform a,physx::PxTransform b,
                     physx::PxTransform goal,bool wake=true) {
    if(!a.isSane() || !b.isSane() || !goal.isSane())
        return detail::invalid("D6: invalid pose group",__LINE__);
    j.setLocalPose(physx::PxJointActorIndex::eACTOR0,a);
    j.setLocalPose(physx::PxJointActorIndex::eACTOR1,b);
    j.setDrivePosition(goal,wake);
    return true;
}
}
