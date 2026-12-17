/* Internal float arithmetic for PhysX CPU TGS. Bullet zlib license. */
#ifndef BT_PHYSX_TGS_NATIVE_MATH_H
#define BT_PHYSX_TGS_NATIVE_MATH_H

#include "LinearMath/btTransform.h"
#include "foundation/PxSIMDHelpers.h"

namespace btPhysXTgsNativeMath
{
inline physx::PxVec3 vector(const btVector3& value)
{
    return physx::PxVec3(float(value.x()), float(value.y()), float(value.z()));
}

inline btVector3 vector(const physx::PxVec3& value)
{
    return btVector3(value.x, value.y, value.z);
}

inline physx::PxQuat rotation(const btQuaternion& value)
{
    return physx::PxQuat(float(value.x()), float(value.y()), float(value.z()), float(value.w()));
}

inline btQuaternion rotation(const physx::PxQuat& value)
{
    return btQuaternion(value.x, value.y, value.z, value.w);
}
}

#endif
