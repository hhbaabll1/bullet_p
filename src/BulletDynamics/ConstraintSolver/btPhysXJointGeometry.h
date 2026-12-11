/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_JOINT_GEOMETRY_H
#define BT_PHYSX_JOINT_GEOMETRY_H

#include "LinearMath/btTransform.h"

struct btConstraintLocalFrame;

namespace btPhysXJointGeometry
{
void coneLimit(const btQuaternion& swing, btScalar yAngle, btScalar zAngle,
    btVector3& axis, btScalar& error);
void separateSwingTwist(const btQuaternion& relative, btQuaternion& swing, btQuaternion& twist);
btScalar nativeTwistAngle(const btQuaternion& relative);
btQuaternion nativeFrameRotation(const btQuaternion& comRotation, const btTransform& actorToCom,
    const btConstraintLocalFrame& frame);
btScalar nativeRelativeTwist(const btQuaternion& a, const btQuaternion& b);
void quaternionAxes(const btQuaternion& a, const btQuaternion& b, btVector3 axes[3]);
}
#endif
