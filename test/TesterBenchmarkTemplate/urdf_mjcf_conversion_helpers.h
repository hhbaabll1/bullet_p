/* Exact URDF / MJCF parameter conversion helpers for bullet_p benchmarks.
 * Distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_URDF_MJCF_CONVERSION_HELPERS_H
#define BT_PHYSX_URDF_MJCF_CONVERSION_HELPERS_H

#include "LinearMath/btMatrix3x3.h"
#include "LinearMath/btQuaternion.h"
#include "LinearMath/btTransform.h"
#include "LinearMath/btVector3.h"
#include <cmath>

namespace btPhysXBenchConvert
{

// 1. MJCF quaternion (w, x, y, z) -> Bullet / PhysX quaternion (x, y, z, w).
inline btQuaternion quatFromMjcfWxyz(btScalar w, btScalar x, btScalar y, btScalar z)
{
    btQuaternion q(x, y, z, w);
    const btScalar len = q.length();
    return len > btScalar(0) ? (q / len) : btQuaternion::getIdentity();
}

// 2. URDF <origin rpy="roll pitch yaw"/> (extrinsic fixed-XYZ: R = Rz(yaw) * Ry(pitch) * Rx(roll)).
// Note: Do NOT call btQuaternion::setEuler(yaw, pitch, roll), which uses YXZ order!
inline btQuaternion quatFromUrdfRpy(btScalar roll, btScalar pitch, btScalar yaw)
{
    const btQuaternion qx(btVector3(1, 0, 0), roll);
    const btQuaternion qy(btVector3(0, 1, 0), pitch);
    const btQuaternion qz(btVector3(0, 0, 1), yaw);
    btQuaternion q = qz * qy * qx;
    q.normalize();
    return q;
}

// 3. Diagonalize a symmetric 3x3 URDF inertia tensor [ixx, ixy, ixz; ixy, iyy, iyz; ixz, iyz, izz]
// expressed in the URDF <inertial><origin> frame into principal moments (I1, I2, I3)
// and a right-handed principal rotation matrix R_principal (det = +1).
// Resulting actor-to-principal-COM transform:
//   T_actor_to_com = T_urdf_inertial_origin * btTransform(R_principal, btVector3(0, 0, 0))
inline void diagonalizeUrdfInertia(btScalar ixx, btScalar ixy, btScalar ixz,
                                   btScalar iyy, btScalar iyz, btScalar izz,
                                   btVector3& principalMoments,
                                   btMatrix3x3& principalAxes)
{
    btScalar a[3][3] = {
        {ixx, ixy, ixz},
        {ixy, iyy, iyz},
        {ixz, iyz, izz}
    };
    btScalar v[3][3] = {
        {1, 0, 0},
        {0, 1, 0},
        {0, 0, 1}
    };

    // Jacobi iterations for 3x3 real symmetric matrix.
    for (int sweep = 0; sweep < 32; ++sweep)
    {
        int p = 0, q = 1;
        btScalar maxOff = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > maxOff) { p = 0; q = 2; maxOff = std::fabs(a[0][2]); }
        if (std::fabs(a[1][2]) > maxOff) { p = 1; q = 2; maxOff = std::fabs(a[1][2]); }
        if (maxOff <= btScalar(1e-14)) break;

        const btScalar diff = a[q][q] - a[p][p];
        btScalar t;
        if (std::fabs(a[p][q]) <= btScalar(1e-30) * std::fabs(diff))
        {
            t = a[p][q] / diff;
        }
        else
        {
            const btScalar phi = diff / (btScalar(2) * a[p][q]);
            t = btScalar(1) / (std::fabs(phi) + std::sqrt(phi * phi + btScalar(1)));
            if (phi < 0) t = -t;
        }
        const btScalar c = btScalar(1) / std::sqrt(btScalar(1) + t * t);
        const btScalar s = t * c;
        const btScalar tau = s / (btScalar(1) + c);
        const btScalar apq = a[p][q];
        a[p][q] = a[q][p] = 0;
        a[p][p] -= t * apq;
        a[q][q] += t * apq;

        for (int r = 0; r < 3; ++r)
        {
            if (r != p && r != q)
            {
                const btScalar arp = a[r][p];
                const btScalar arq = a[r][q];
                a[r][p] = a[p][r] = arp - s * (arq + tau * arp);
                a[r][q] = a[q][r] = arq + s * (arp - tau * arq);
            }
            const btScalar vrp = v[r][p];
            const btScalar vrq = v[r][q];
            v[r][p] = vrp - s * (vrq + tau * vrp);
            v[r][q] = vrq + s * (vrp - tau * vrq);
        }
    }

    principalMoments.setValue(a[0][0], a[1][1], a[2][2]);
    principalAxes.setValue(
        v[0][0], v[0][1], v[0][2],
        v[1][0], v[1][1], v[1][2],
        v[2][0], v[2][1], v[2][2]);

    // Enforce right-handed rotation (det = +1).
    if (principalAxes.determinant() < btScalar(0))
    {
        principalAxes[0][2] = -principalAxes[0][2];
        principalAxes[1][2] = -principalAxes[1][2];
        principalAxes[2][2] = -principalAxes[2][2];
    }
}

// 4. Construct a joint frame rotation whose local +X axis aligns with a given unit axis
// (Required by bullet_p / PhysX Revolute, Prismatic, D6 TWIST/X, and Articulation TWIST/X).
inline btQuaternion rotationAligningLocalXToAxis(const btVector3& axis)
{
    btVector3 ex = axis.normalized();
    const btVector3 ref(btScalar(1), btScalar(0), btScalar(0));
    const btScalar d = ref.dot(ex);
    if (d > btScalar(1.0 - 1e-12))
        return btQuaternion::getIdentity();
    if (d < btScalar(-1.0 + 1e-12))
        return btQuaternion(btVector3(0, 1, 0), SIMD_PI); // 180 deg around +Y maps +X -> -X
    btVector3 cross = ref.cross(ex);
    btQuaternion q(cross.x(), cross.y(), cross.z(), btScalar(1) + d);
    q.normalize();
    return q;
}

// 5. Construct a joint frame rotation whose local +Z axis aligns with a given unit axis
// (Required by native Bullet btHingeConstraint frame constructor).
inline btQuaternion rotationAligningLocalZToAxis(const btVector3& axis)
{
    btVector3 ez = axis.normalized();
    const btVector3 ref(btScalar(0), btScalar(0), btScalar(1));
    const btScalar d = ref.dot(ez);
    if (d > btScalar(1.0 - 1e-12))
        return btQuaternion::getIdentity();
    if (d < btScalar(-1.0 + 1e-12))
        return btQuaternion(btVector3(1, 0, 0), SIMD_PI); // 180 deg around +X maps +Z -> -Z
    btVector3 cross = ref.cross(ez);
    btQuaternion q(cross.x(), cross.y(), cross.z(), btScalar(1) + d);
    q.normalize();
    return q;
}

} // namespace btPhysXBenchConvert

#endif
