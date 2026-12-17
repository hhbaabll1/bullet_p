/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_JOINT_GEOMETRY_H
#define BT_PHYSX_JOINT_GEOMETRY_H

#include "LinearMath/btTransform.h"

struct btConstraintLocalFrame;
class btTypedConstraint;

// Common to the eight built-in PxJoint families. Use at step boundaries.
// Local poses use actor coordinates (world for a missing endpoint).
struct btPhysXJointKinematics
{
    btTransform m_localPose[2], m_world[2], m_relativeTransform;
    btVector3 m_relativeLinearVelocity, m_relativeAngularVelocity;

    bool read(const btTypedConstraint& joint);
    static bool setLocalPose(btTypedConstraint& joint, int slot, const btTransform& pose);
    // A missing anchor or axis resets that component to local identity.
    static bool setGlobalFrame(btTypedConstraint& joint, const btVector3* anchor, const btVector3* axis);
};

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
