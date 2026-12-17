// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.  

// Adapted from PhysX 5.6.1 ExtSphericalJoint.cpp, ExtConstraintHelper.h,
// CmConeLimitHelper.h and PxMathUtils.h.
#include "btPhysXSphericalConstraint.h"
#include "btPhysXJointGeometry.h"
#include <cmath>
#include <cstring>

namespace
{
btQuaternion shortestSwing(const btQuaternion& a, const btQuaternion& b)
{
    const btQuaternion relative = a.inverse() * (a.dot(b) < 0 ? -b : b);
    btQuaternion swing, twist;
    btPhysXJointGeometry::separateSwingTwist(relative, swing, twist);
    return swing.w() < 0 ? -swing : swing;
}

btScalar swingAngle(btScalar component, btScalar w)
{
    return 4 * btAtan2(component, 1 + w);
}

// PhysX projects the swing angles onto the ellipse boundary, including
// points inside it. The near-axis branches select its signed tip.
void ellipseBoundary(double y, double z, double yRadius, double zRadius,
    double& projectedY, double& projectedZ)
{
    const double absY = std::abs(y);
    const double absZ = std::abs(z);
    if (yRadius >= zRadius && absZ < 1e-6)
    {
        projectedY = y > 0 ? yRadius : -yRadius;
        projectedZ = 0;
        return;
    }
    if (yRadius < zRadius && absY < 1e-6)
    {
        projectedY = 0;
        projectedZ = z > 0 ? zRadius : -zRadius;
        return;
    }

    const double yy = yRadius * yRadius;
    const double zz = zRadius * zRadius;
    const double ey = yRadius * absY;
    const double ez = zRadius * absZ;
    double t = btMax(ey - yy, ez - zz);
    // Keep the denominators positive if subtraction lost a very small gap.
    const double lower = -btMin(yy, zz);
    if (t <= lower) t = std::nextafter(lower, 0.0);
    for (int iteration = 0; iteration < 20; ++iteration)
    {
        const double invY = 1 / (t + yy);
        const double invZ = 1 / (t + zz);
        const double uy = ey * invY;
        const double uz = ez * invZ;
        const double f = uy * uy + uz * uz - 1;
        projectedY = yRadius * uy * (y < 0 ? -1 : 1);
        projectedZ = zRadius * uz * (z < 0 ? -1 : 1);
        if (f < 1e-4) return;
        t += f / (2 * (uy * uy * invY + uz * uz * invZ));
    }
    const double length = std::hypot(projectedY / yRadius, projectedZ / zRadius);
    projectedY /= length;
    projectedZ /= length;
}

}

void btPhysXJointGeometry::coneLimit(const btQuaternion& swing, btScalar yAngle, btScalar zAngle,
    btVector3& axis, btScalar& error)
{
    double y, z;
    const double yRadius = yAngle;
    const double zRadius = zAngle;
    ellipseBoundary(swingAngle(swing.y(), swing.w()), swingAngle(swing.z(), swing.w()),
        yRadius, zRadius, y, z);

    const btVector3 r(0, btScalar(std::tan(y / 4)), btScalar(std::tan(z / 4)));
    const double normalY = (y / yRadius) / yRadius;
    const double normalZ = (z / zRadius) / zRadius;
    const double normalLength = std::hypot(normalY, normalZ);
    const btVector3 d(0, btScalar(normalY / normalLength), btScalar(normalZ / normalLength));
    const btScalar r2 = r.length2();
    const btScalar a = 1 - r2;
    const btScalar b = 1 / (1 + r2);
    const btScalar v1 = 2 * a * b * b;
    const btVector3 v2(a, 2 * r.z(), -2 * r.y());
    const btVector3 coneLine = v1 * v2 - btVector3(1, 0, 0);
    const btScalar rd = r.dot(d);
    const btScalar dv1 = -4 * rd * (3 - r2) * b * b * b;
    const btVector3 dv2(-2 * rd, 2 * d.z(), -2 * d.y());
    const btVector3 coneNormal = v1 * dv2 + dv1 * v2;
    axis = coneLine.cross(coneNormal) / coneNormal.length();
    error = coneLine.cross(axis).dot(quatRotate(swing, btVector3(1, 0, 0)));
}

void btPhysXJointGeometry::separateSwingTwist(const btQuaternion& relative,
    btQuaternion& swing, btQuaternion& twist)
{
    swing = relative;
    twist = btQuaternion::getIdentity();
    if (relative.x() != 0)
    {
        const double twistLength = std::hypot(double(relative.x()), double(relative.w()));
        twist = btQuaternion(btScalar(relative.x() / twistLength), 0, 0,
            btScalar(relative.w() / twistLength));
        swing = relative * twist.inverse();
    }
}

// Phase coordinates come from the PhysX float accessor. Near zero, the
// normalize/acos rounding is observable in Gear's accumulated phase.
btScalar btPhysXJointGeometry::nativeTwistAngle(const btQuaternion& relative)
{
    const float x = float(relative.x()), w = float(relative.w());
    if (x == 0) return 0;
    const float reciprocal = 1.0f / std::sqrt(x*x+w*w);
    const float angle = 2.0f * std::acos(btClamped(w*reciprocal,-1.0f,1.0f));
    return x < 0 ? -angle : angle;
}

namespace
{
// ExtJoint.h samples its float relative quaternion before separating twist.
btQuaternion nativeQuaternionProduct(const btQuaternion& a, const btQuaternion& b)
{
    const float ax = float(a.x()), ay = float(a.y()), az = float(a.z()), aw = float(a.w());
    const float bx = float(b.x()), by = float(b.y()), bz = float(b.z()), bw = float(b.w());
    return btQuaternion(
        aw * bx + bw * ax + ay * bz - by * az,
        aw * by + bw * ay + az * bx - bz * ax,
        aw * bz + bw * az + ax * by - bx * ay,
        aw * bw - ax * bx - ay * by - az * bz);
}
}

btQuaternion btPhysXJointGeometry::nativeFrameRotation(const btQuaternion& comRotation,
    const btTransform& actorToCom, const btConstraintLocalFrame& frame)
{
    const btQuaternion local = frame.m_transform.getRotation();
    if (frame.m_space == BT_CONSTRAINT_WORLD_FRAME)
        return local;
    const btQuaternion parent = frame.m_space == BT_CONSTRAINT_ACTOR_FRAME ?
        nativeQuaternionProduct(comRotation, actorToCom.getRotation()) : comRotation;
    return nativeQuaternionProduct(parent, local);
}

btScalar btPhysXJointGeometry::nativeRelativeTwist(const btQuaternion& a, const btQuaternion& b)
{
    return nativeTwistAngle(nativeQuaternionProduct(btQuaternion(-a.x(), -a.y(), -a.z(), a.w()), b));
}

namespace
{
void decodeParameters(const btConstraintDescription& d, btPhysXSphericalParameters& p)
{
    p.m_limitEnabled = d.m_payload[1] != 0;
    btScalar* values[] = {&p.m_yAngle, &p.m_zAngle, &p.m_restitution,
        &p.m_bounceThreshold, &p.m_stiffness, &p.m_damping};
    for (int i = 0; i < 6; ++i)
    {
        uint64_t bits = 0;
        for (int j = 0; j < 8; ++j)
            bits |= uint64_t(d.m_payload[2 + 8*i + j]) << (8*j);
        double value;
        std::memcpy(&value, &bits, sizeof(value));
        *values[i] = btScalar(value);
    }
}
}

btPhysXSphericalParameters::btPhysXSphericalParameters()
    : m_yAngle(SIMD_HALF_PI), m_zAngle(SIMD_HALF_PI), m_restitution(0),
      m_bounceThreshold(btScalar(.5)), m_stiffness(0), m_damping(0), m_limitEnabled(false)
{
}

btConstraintStatus btPhysXSphericalParameters::validate() const
{
    // The source API accepts finite float angles strictly between zero and pi.
    if (!(m_yAngle > 0 && m_yAngle < SIMD_PI && m_zAngle > 0 && m_zAngle < SIMD_PI) ||
        float(m_yAngle) == 0 || float(m_zAngle) == 0 ||
        !(m_restitution >= 0 && m_restitution <= 1) ||
        !btConstraintScalarFinite(m_bounceThreshold) || m_bounceThreshold < 0 ||
        !btConstraintScalarFinite(m_stiffness) || m_stiffness < 0 ||
        !btConstraintScalarFinite(m_damping) || m_damping < 0)
        return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, "invalid Spherical cone limits");
    return btConstraintStatus();
}

btPhysXSphericalConstraint::btPhysXSphericalConstraint(btRigidBody& a, btRigidBody& b,
    const btTransform& frameA, const btTransform& frameB)
    : btPhysXOrdinaryRigidJoint(PHYSX_SPHERICAL_CONSTRAINT_TYPE, a, b, frameA, frameB)
{
}

btPhysXSphericalConstraint::btPhysXSphericalConstraint(btRigidBody& a,
    const btTransform& frameA, const btTransform& worldFrame)
    : btPhysXSphericalConstraint(a, getFixedBody(), frameA, worldFrame)
{
    m_frames[1].m_space = BT_CONSTRAINT_WORLD_FRAME;
}

btPhysXSphericalConstraint::btPhysXSphericalConstraint(const btTransform& worldFrame,
    btRigidBody& b, const btTransform& frameB)
    : btPhysXSphericalConstraint(getFixedBody(), b, worldFrame, frameB)
{
    m_frames[0].m_space = BT_CONSTRAINT_WORLD_FRAME;
}

btConstraintStatus btPhysXSphericalConstraint::setParameters(const btPhysXSphericalParameters& p)
{
    const btConstraintStatus status = p.validate();
    if (!status.isOk()) return status;
    m_parameters = p;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}

btQuaternion btPhysXSphericalConstraint::swing() const
{
    return shortestSwing(worldFrame(0).getRotation(), worldFrame(1).getRotation());
}

btScalar btPhysXSphericalConstraint::getSwingYAngle() const
{
    const btQuaternion q = swing();
    return swingAngle(q.y(), q.w());
}

btScalar btPhysXSphericalConstraint::getSwingZAngle() const
{
    const btQuaternion q = swing();
    return swingAngle(q.z(), q.w());
}

void btPhysXSphericalConstraint::buildRows(const btTransform& a, const btTransform& b,
    btPhysXTgsJointRows& rows) const
{
    if (m_parameters.m_limitEnabled)
    {
        btVector3 axis;
        btPhysXTgs1DRow row;
        btPhysXJointGeometry::coneLimit(shortestSwing(a.getRotation(), b.getRotation()),
            m_parameters.m_yAngle, m_parameters.m_zAngle, axis,
            row.m_geometricError);
        row.m_angularA = a.getBasis() * axis;
        row.m_angularB = -row.m_angularA;
        row.m_angular = true;
        row.m_minImpulse = 0;
        row.m_outputForce = true;
        row.m_stiffness = m_parameters.m_stiffness;
        row.m_damping = m_parameters.m_damping;
        row.m_spring = row.m_stiffness > 0 || row.m_damping > 0;
        if (!row.m_spring)
        {
            row.m_solveHint = BT_TGS_HINT_INEQUALITY;
            row.m_keepBias = row.m_geometricError > 0;
            row.m_restitution = m_parameters.m_restitution;
            row.m_bounceThreshold = m_parameters.m_bounceThreshold;
            row.m_restitutionEnabled = row.m_restitution > 0;
        }
        rows.m_rows.push_back(row);
    }

    // ExtConstraintHelper's linear lock mask is XYZ. The two ball anchors
    // remain distinct when their current positions are separated.
    const btVector3 ra = rows.m_anchorA - getRigidBodyA().getCenterOfMassPosition();
    const btVector3 rb = rows.m_anchorB - getRigidBodyB().getCenterOfMassPosition();
    const btVector3 separation = rows.m_anchorA - rows.m_anchorB;
    for (int i = 0; i < 3; ++i)
    {
        btPhysXTgs1DRow row;
        row.m_linearA = a.getBasis().getColumn(i);
        row.m_linearB = -row.m_linearA;
        row.m_angularA = ra.cross(row.m_linearA);
        row.m_angularB = rb.cross(row.m_linearB);
        row.m_geometricError = row.m_linearA.dot(separation);
        row.m_equality = true;
        row.m_solveHint = BT_TGS_HINT_EQUALITY;
        row.m_outputForce = true;
        rows.m_rows.push_back(row);
    }
}

btConstraintStatus btPhysXSphericalConstraint::validateDescription(const btConstraintDescription& d)
{
    if (d.m_category != BT_CONSTRAINT_CATEGORY_SPHERICAL || d.m_payloadVersion != 1 ||
        d.m_payload.size() != 50 || d.m_payload[0] > 1 || d.m_payload[1] > 1)
        return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT, "invalid Spherical payload");
    const btConstraintStatus status = validateRigidDescription(d);
    if (!status.isOk()) return status;
    btPhysXSphericalParameters p;
    decodeParameters(d, p);
    return p.validate();
}

btConstraintStatus btPhysXSphericalConstraint::writeDescription(uint64_t id,
    const btConstraintObjectRef& a, const btConstraintObjectRef& b, btConstraintDescription& out) const
{
    btConstraintDescription d;
    d.m_id = id;
    d.m_category = BT_CONSTRAINT_CATEGORY_SPHERICAL;
    d.m_objects.push_back(a);
    d.m_objects.push_back(b);
    d.m_frameA = m_frames[0];
    d.m_frameB = m_frames[1];
    d.m_common = m_common;
    d.m_payloadVersion = 1;
    d.m_payload.push_back(m_broken ? 1 : 0);
    d.m_payload.push_back(m_parameters.m_limitEnabled ? 1 : 0);
    const double values[] = {double(m_parameters.m_yAngle), double(m_parameters.m_zAngle),
        double(m_parameters.m_restitution), double(m_parameters.m_bounceThreshold),
        double(m_parameters.m_stiffness), double(m_parameters.m_damping)};
    for (double value : values)
    {
        uint64_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        for (int j = 0; j < 8; ++j)
            d.m_payload.push_back(static_cast<unsigned char>(bits >> (8*j)));
    }
    const btConstraintStatus status = validateDescription(d);
    if (status.isOk()) out = d;
    return status;
}

btConstraintStatus btPhysXSphericalConstraint::readDescription(const btConstraintDescription& d)
{
    const btConstraintStatus status = validateDescription(d);
    if (!status.isOk()) return status;
    decodeParameters(d, m_parameters);
    m_frames[0] = d.m_frameA;
    m_frames[1] = d.m_frameB;
    m_common = d.m_common;
    m_broken = d.m_payload[0] != 0;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}
