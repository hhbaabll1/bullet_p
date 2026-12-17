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

// PhysX 5.6.1 ExtD6Joint.cpp and ExtConstraintHelper.h, scalar RB rows.
#include "btPhysXD6Constraint.h"
#include "btPhysXJointGeometry.h"
#include "btPhysXJointPayload.h"
#include <limits>

namespace
{
btConstraintStatus invalid(const char* message)
{
    return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message);
}

bool nonnegative(btScalar x) { return btConstraintScalarFinite(x) && x >= 0; }

bool validLimit(const btConstraintLimitParameters& p)
{
    return btConstraintScalarFinite(p.m_lower) && btConstraintScalarFinite(p.m_upper) &&
        p.m_restitution >= 0 && p.m_restitution <= 1 && nonnegative(p.m_bounceThreshold) &&
        nonnegative(p.m_stiffness) && nonnegative(p.m_damping);
}

bool validDrive(const btPhysXD6Drive& d)
{
    return nonnegative(d.m_stiffness) && nonnegative(d.m_damping) && nonnegative(d.m_forceLimit);
}

int driveSlot(int id, btPhysXD6AngularDriveConfig config)
{
    if (id >= BT_D6_DRIVE_X && id <= BT_D6_DRIVE_Z) return id;
    if (id == BT_D6_DRIVE_TWIST && config != BT_D6_SLERP) return BT_D6_DRIVE_TWIST;
    if (id == BT_D6_DRIVE_SLERP && config != BT_D6_SWING_TWIST) return BT_D6_DRIVE_SLERP;
    if (id == BT_D6_DRIVE_SWING && config == BT_D6_LEGACY) return BT_D6_DRIVE_SWING;
    if (id == BT_D6_DRIVE_SWING1 && config == BT_D6_SWING_TWIST) return BT_D6_DRIVE_SWING;
    if (id == BT_D6_DRIVE_SWING2 && config == BT_D6_SWING_TWIST) return BT_D6_DRIVE_SLERP;
    return -1;
}

btScalar swingAngle(btScalar c, btScalar w) { return 4 * btAtan2(c, 1+w); }
btScalar twistAngle(const btQuaternion& q)
{
    const btScalar angle = 2 * btAcos(btClamped(q.w(), btScalar(-1), btScalar(1)));
    return q.x() < 0 ? -angle : angle;
}

void swingAndTwist(const btTransform& relative, btQuaternion& swing, btQuaternion& twist)
{
    btQuaternion q = relative.getRotation();
    if (q.w() < 0) q = -q;
    btPhysXJointGeometry::separateSwingTwist(q, swing, twist);
}

struct D6Rows
{
    btPhysXTgsJointRows& m_output;
    btVector3 m_ra, m_rb;

    btPhysXTgs1DRow linear(const btVector3& axis, btScalar error) const
    {
        btPhysXTgs1DRow row;
        row.m_linearA = axis;
        row.m_linearB = -axis;
        row.m_angularA = m_ra.cross(axis);
        row.m_angularB = m_rb.cross(-axis);
        row.m_geometricError = error;
        return row;
    }

    static btPhysXTgs1DRow angular(const btVector3& axis, btScalar error)
    {
        btPhysXTgs1DRow row;
        row.m_angularA = axis;
        row.m_angularB = -axis;
        row.m_angular = true;
        row.m_geometricError = error;
        return row;
    }

    void lock(btPhysXTgs1DRow row)
    {
        row.m_solveHint = BT_TGS_HINT_EQUALITY;
        row.m_equality = row.m_outputForce = true;
        m_output.m_rows.push_back(row);
    }

    void limit(btPhysXTgs1DRow row, const btConstraintLimitParameters& limit, bool keepSoftInside = false)
    {
        row.m_spring = limit.m_stiffness > 0 || limit.m_damping > 0;
        if (row.m_spring && !keepSoftInside && row.m_geometricError >= 0) return;
        row.m_outputForce = true;
        row.m_minImpulse = 0;
        row.m_stiffness = limit.m_stiffness;
        row.m_damping = limit.m_damping;
        if (!row.m_spring)
        {
            row.m_solveHint = BT_TGS_HINT_INEQUALITY;
            row.m_keepBias = row.m_geometricError > 0;
            row.m_restitution = limit.m_restitution;
            row.m_bounceThreshold = limit.m_bounceThreshold;
            row.m_restitutionEnabled = limit.m_restitution > 0;
        }
        m_output.m_rows.push_back(row);
    }

    void angles(const btVector3& axis, btScalar angle, btScalar lower, btScalar upper,
        const btConstraintLimitParameters& limits)
    {
        // ExtConstraintHelper::anglePair emits lower before upper.
        limit(angular(-axis, angle-lower), limits);
        limit(angular(axis, upper-angle), limits);
    }

    void drive(btPhysXTgs1DRow row, btScalar velocity, const btPhysXD6Drive& d,
        bool asForce, int hint = BT_TGS_HINT_NONE, bool improvedSlerp = false)
    {
        row.m_velocityTarget = velocity;
        row.m_stiffness = d.m_stiffness;
        row.m_damping = d.m_damping;
        row.m_minImpulse = -d.m_forceLimit;
        row.m_maxImpulse = d.m_forceLimit;
        row.m_spring = row.m_drive = true;
        row.m_accelerationSpring = d.m_acceleration;
        row.m_driveLimitIsForce = asForce;
        row.m_outputForce = d.m_outputForce;
        row.m_solveHint = hint;
        row.m_improvedSlerp = improvedSlerp;
        m_output.m_rows.push_back(row);
    }
};

void limits(D6Rows& rows, const btPhysXD6Parameters& p, const btTransform& a,
    const btMatrix3x3& basisB, const btQuaternion& relative, const btVector3& position)
{
    const btMatrix3x3& basisA = a.getBasis();
    btQuaternion swing, twist;
    btPhysXJointGeometry::separateSwingTwist(relative, swing, twist);
    const bool limitedY = p.m_motion[BT_CONSTRAINT_SWING1] == BT_CONSTRAINT_LIMITED;
    const bool limitedZ = p.m_motion[BT_CONSTRAINT_SWING2] == BT_CONSTRAINT_LIMITED;
    if (limitedY && limitedZ && p.m_useCone)
    {
        btVector3 axis;
        btScalar error;
        btPhysXJointGeometry::coneLimit(swing, p.m_cone.m_lower, p.m_cone.m_upper, axis, error);
        rows.limit(rows.angular(basisA*axis, error), p.m_cone, true);
    }
    const btMatrix3x3 pyramidBasis(a.getRotation()*swing);
    const btVector3 bx = basisB.getColumn(0);
    for (int i = 1; i <= 2; ++i)
    {
        const int axis = i+3;
        const int other = 9-axis;
        if (p.m_motion[axis] != BT_CONSTRAINT_LIMITED) continue;
        const btScalar halfAngle = i == 1 ? p.m_cone.m_lower : p.m_cone.m_upper;
        if (p.m_usePyramid && p.m_motion[other] != BT_CONSTRAINT_FREE)
        {
            const btScalar lower = i == 1 ? p.m_pyramid.m_lower : p.m_pyramidZLower;
            const btScalar upper = i == 1 ? p.m_pyramid.m_upper : p.m_pyramidZUpper;
            rows.angles(pyramidBasis.getColumn(i), swingAngle(swing[i], swing.w()), lower, upper, p.m_pyramid);
        }
        else if (p.m_motion[other] == BT_CONSTRAINT_LOCKED)
        {
            rows.angles(basisA.getColumn(i), swingAngle(swing[i], swing.w()),
                -halfAngle, halfAngle, p.m_cone);
        }
        else if (p.m_motion[other] == BT_CONSTRAINT_FREE && !p.m_usePyramid)
        {
            const btVector3 side = basisA.getColumn(3-i) * (i == 1 ? 1 : -1);
            const btVector3 cross = side.cross(bx);
            const btVector3 normal = cross.length2() > 0 ? cross.normalized() : cross;
            const btScalar angle = btAsin(btClamped(-side.dot(bx), btScalar(-1), btScalar(1)));
            rows.angles(normal, angle, -halfAngle, halfAngle, p.m_cone);
        }
    }
    if (p.m_motion[BT_CONSTRAINT_TWIST] == BT_CONSTRAINT_LIMITED)
        rows.angles(bx, twistAngle(twist), p.m_twist.m_lower, p.m_twist.m_upper, p.m_twist);

    btVector3 radial(0,0,0);
    for (int i = 0; i < 3; ++i)
        if (p.m_motion[i] == BT_CONSTRAINT_LIMITED) radial += basisA.getColumn(i)*position[i];
    const btScalar distance = radial.length();
    if (p.m_useDistance && distance > btScalar(1e-6)*p.m_lengthScale)
        rows.limit(rows.linear(radial/distance, p.m_distance.m_upper-distance), p.m_distance);
    if (p.m_useLinear)
        for (int i = 0; i < 3; ++i)
        {
            if (p.m_motion[i] != BT_CONSTRAINT_LIMITED) continue;
            const btVector3 axis = basisA.getColumn(i);
            const btConstraintLimitParameters& limit = p.m_linear[i];
            rows.limit(rows.linear(axis, limit.m_upper-position[i]), limit);
            rows.limit(rows.linear(-axis, position[i]-limit.m_lower), limit);
        }
}

void drives(D6Rows& rows, const btPhysXD6Parameters& p, const btQuaternion& qa,
    const btQuaternion& qb, const btQuaternion& relative, const btVector3& position)
{
    const btMatrix3x3 basisA(qa);
    for (int i = 0; i < 3; ++i)
        if (p.m_motion[i] != BT_CONSTRAINT_LOCKED && p.m_drive[i].active())
            rows.drive(rows.linear(basisA.getColumn(i), p.m_drivePose.getOrigin()[i]-position[i]),
                -p.m_driveLinearVelocity[i], p.m_drive[i], p.m_driveLimitsAreForces);

    const btQuaternion target = relative.dot(p.m_drivePose.getRotation()) > 0 ?
        p.m_drivePose.getRotation() : -p.m_drivePose.getRotation();
    const btQuaternion delta = target.inverse()*relative;
    const btVector3& v = p.m_driveAngularVelocity;
    const btPhysXD6Drive* slerp = p.getDrive(BT_D6_DRIVE_SLERP);
    if (slerp && slerp->active() && p.m_motion[3] != BT_CONSTRAINT_LOCKED &&
        p.m_motion[4] != BT_CONSTRAINT_LOCKED && p.m_motion[5] != BT_CONSTRAINT_LOCKED)
    {
        btVector3 axes[3] = {btVector3(1,0,0), btVector3(0,1,0), btVector3(0,0,1)};
        if (slerp->m_stiffness != 0) btPhysXJointGeometry::quaternionAxes(qa*target, qb, axes);
        const btVector3 velocity = -(basisA*v);
        for (int i = 0; i < 3; ++i)
            rows.drive(rows.angular(axes[i], -delta[i]), axes[i].dot(velocity),
                *slerp, p.m_driveLimitsAreForces, BT_TGS_HINT_SLERP_SPRING, p.m_improvedSlerp);
        return;
    }
    const btPhysXD6Drive* twist = p.getDrive(BT_D6_DRIVE_TWIST);
    if (twist && twist->active() && p.m_motion[3] != BT_CONSTRAINT_LOCKED)
        rows.drive(rows.angular(basisA.getColumn(0), -2*delta.x()), v.x(), *twist, p.m_driveLimitsAreForces);
    const btVector3 error = quatRotate(delta, btVector3(1,0,0));
    for (int i = 1; i <= 2; ++i)
    {
        const btPhysXD6Drive* swing = p.getDrive(p.m_angularDriveConfig == BT_D6_LEGACY ?
            BT_D6_DRIVE_SWING : btPhysXD6DriveId(BT_D6_DRIVE_SWING1+i-1));
        if (swing && swing->active() && p.m_motion[i+3] != BT_CONSTRAINT_LOCKED)
            rows.drive(rows.angular(basisA.getColumn(i), i == 1 ? error.z() : -error.y()),
                v[i], *swing, p.m_driveLimitsAreForces);
    }
}

void storeLimit(btAlignedObjectArray<unsigned char>& bytes, const btConstraintLimitParameters& l)
{
    const btScalar values[] = {l.m_lower,l.m_upper,l.m_restitution,l.m_bounceThreshold,l.m_stiffness,l.m_damping};
    for (btScalar x : values) btPhysXJointPayload::put(bytes,x);
}
void loadLimit(btPhysXJointPayload::Reader& r, btConstraintLimitParameters& l)
{
    l.m_lower=r.scalar(); l.m_upper=r.scalar(); l.m_restitution=r.scalar();
    l.m_bounceThreshold=r.scalar(); l.m_stiffness=r.scalar(); l.m_damping=r.scalar();
}
bool decode(const btConstraintDescription& d, btPhysXD6Parameters& p, bool& broken,
    bool& initialized, btQuaternion& cover)
{
    btPhysXJointPayload::Reader r(d.m_payload);
    const int flags = r.byte();
    const int config = r.byte();
    const int improved = r.byte();
    if (config > BT_D6_SLERP || improved > 1) return false;
    p.m_improvedSlerp = improved != 0;
    broken = (flags & 1) != 0; initialized = (flags & 2) != 0;
    p.m_useLinear = (flags & 4) != 0; p.m_useDistance = (flags & 8) != 0;
    p.m_useCone = (flags & 16) != 0; p.m_usePyramid = (flags & 32) != 0;
    p.m_driveLimitsAreForces = (flags & 64) != 0; p.m_extendedLimits = (flags & 128) != 0;
    p.m_angularDriveConfig = btPhysXD6AngularDriveConfig(config);
    for (btConstraintMotion& m : p.m_motion)
    {
        const int motion = r.byte();
        if (motion > BT_CONSTRAINT_FREE) return false;
        m = btConstraintMotion(motion);
    }
    for (auto& l : p.m_linear) loadLimit(r,l);
    loadLimit(r,p.m_distance); loadLimit(r,p.m_twist); loadLimit(r,p.m_cone); loadLimit(r,p.m_pyramid);
    p.m_pyramidZLower=r.scalar(); p.m_pyramidZUpper=r.scalar(); p.m_lengthScale=r.scalar();
    for (auto& drive : p.m_drive)
    {
        drive.m_stiffness=r.scalar(); drive.m_damping=r.scalar(); drive.m_forceLimit=r.scalar();
        const int driveFlags=r.byte();
        if (driveFlags>3) return false;
        drive.m_acceleration=(driveFlags&1)!=0; drive.m_outputForce=(driveFlags&2)!=0;
    }
    for (int i=0;i<3;++i)
    {
        p.m_drivePose.getOrigin()[i]=r.scalar();
        p.m_driveLinearVelocity[i]=r.scalar();
        p.m_driveAngularVelocity[i]=r.scalar();
        for (int j=0;j<3;++j) p.m_drivePose.getBasis()[i][j]=r.scalar();
    }
    for (int i=0;i<4;++i) cover[i]=r.scalar();
    return r.finished() && btFabs(cover.length2()-1)<btScalar(1e-4);
}
}

btPhysXD6Drive::btPhysXD6Drive()
    : m_stiffness(0), m_damping(0), m_forceLimit(SIMD_INFINITY), m_acceleration(false), m_outputForce(false)
{
}
btPhysXD6Parameters::btPhysXD6Parameters()
    : m_pyramidZLower(-SIMD_HALF_PI), m_pyramidZUpper(SIMD_HALF_PI),
      m_useLinear(false), m_useDistance(false), m_useCone(false), m_usePyramid(false),
      m_driveLimitsAreForces(false), m_extendedLimits(false), m_improvedSlerp(false), m_lengthScale(1),
      m_angularDriveConfig(BT_D6_LEGACY), m_drivePose(btTransform::getIdentity()),
      m_driveLinearVelocity(0,0,0), m_driveAngularVelocity(0,0,0)
{
    for (auto& motion : m_motion) motion = BT_CONSTRAINT_LOCKED;
    for (auto& limit : m_linear)
    {
        limit.m_upper = btScalar(std::numeric_limits<float>::max()/3);
        limit.m_lower = -limit.m_upper;
        limit.m_bounceThreshold = 2;
    }
    m_distance.m_upper = btScalar(std::numeric_limits<float>::max());
    m_twist.m_lower = m_pyramid.m_lower = -SIMD_HALF_PI;
    m_twist.m_upper = m_pyramid.m_upper = SIMD_HALF_PI;
    m_cone.m_lower = m_cone.m_upper = SIMD_HALF_PI;
    m_twist.m_bounceThreshold = m_pyramid.m_bounceThreshold = m_cone.m_bounceThreshold = btScalar(.5);
}

btConstraintStatus btPhysXD6Parameters::validate() const
{
    for (auto motion : m_motion)
        if (motion<BT_CONSTRAINT_LOCKED || motion>BT_CONSTRAINT_FREE) return invalid("invalid D6 axis mode");
    for (const auto& limit : m_linear)
        if (!validLimit(limit) || limit.m_upper<limit.m_lower ||
            !btConstraintScalarFinite(limit.m_upper-limit.m_lower)) return invalid("invalid D6 linear pair");
    if (!validLimit(m_distance) || m_distance.m_upper<=0 || !validLimit(m_twist) ||
        m_twist.m_lower<=-SIMD_2_PI || m_twist.m_upper>=SIMD_2_PI || m_twist.m_upper<m_twist.m_lower ||
        !validLimit(m_cone) || !(m_cone.m_lower>0 && m_cone.m_lower<SIMD_PI &&
        m_cone.m_upper>0 && m_cone.m_upper<SIMD_PI) || float(m_cone.m_lower)==0 || float(m_cone.m_upper)==0)
        return invalid("invalid D6 distance/twist/cone limits");
    if (!validLimit(m_pyramid) || m_pyramid.m_lower<=-SIMD_PI || m_pyramid.m_upper>=SIMD_PI ||
        m_pyramid.m_lower>m_pyramid.m_upper || !(m_pyramidZLower>-SIMD_PI &&
        m_pyramidZUpper<SIMD_PI && m_pyramidZLower<=m_pyramidZUpper))
        return invalid("invalid D6 pyramid limits");
    if (m_usePyramid && ((m_motion[4]==BT_CONSTRAINT_LIMITED && m_motion[5]==BT_CONSTRAINT_FREE) ||
        (m_motion[5]==BT_CONSTRAINT_LIMITED && m_motion[4]==BT_CONSTRAINT_FREE)))
        return invalid("D6 pyramid requires the other swing axis locked or limited");
    if (m_angularDriveConfig<BT_D6_LEGACY || m_angularDriveConfig>BT_D6_SLERP ||
        !btConstraintScalarFinite(m_lengthScale) || m_lengthScale<=0)
        return invalid("invalid D6 drive configuration or length scale");
    for (const auto& drive : m_drive)
        if (!validDrive(drive)) return invalid("invalid D6 drive");
    for (int i=0;i<3;++i)
        if (!btConstraintScalarFinite(m_driveLinearVelocity[i]) || !btConstraintScalarFinite(m_driveAngularVelocity[i]))
            return invalid("invalid D6 drive velocity");
    return btConstraintStatus();
}

btConstraintStatus btPhysXD6Parameters::setAngularDriveConfig(btPhysXD6AngularDriveConfig config)
{
    if (config<BT_D6_LEGACY || config>BT_D6_SLERP) return invalid("invalid D6 angular drive configuration");
    if (config != m_angularDriveConfig)
    {
        m_angularDriveConfig=config;
        for (int i=3;i<6;++i) m_drive[i]=btPhysXD6Drive();
    }
    return btConstraintStatus();
}
const btPhysXD6Drive* btPhysXD6Parameters::getDrive(btPhysXD6DriveId channel) const
{
    const int slot=driveSlot(channel,m_angularDriveConfig);
    return slot<0 ? nullptr : &m_drive[slot];
}
btConstraintStatus btPhysXD6Parameters::setDrive(btPhysXD6DriveId channel, const btPhysXD6Drive& drive)
{
    const int slot=driveSlot(channel,m_angularDriveConfig);
    if (slot<0 || !validDrive(drive)) return invalid("invalid D6 drive or drive channel");
    m_drive[slot]=drive;
    return btConstraintStatus();
}

btPhysXD6Constraint::btPhysXD6Constraint(btRigidBody& a,btRigidBody& b,
    const btTransform& fa,const btTransform& fb)
    :btPhysXOrdinaryRigidJoint(PHYSX_D6_CONSTRAINT_TYPE,a,b,fa,fb),
      m_relativeCover(btQuaternion::getIdentity()),m_coverInitialized(false) {}
btPhysXD6Constraint::btPhysXD6Constraint(btRigidBody& a,const btTransform& fa,const btTransform& world)
    :btPhysXD6Constraint(a,getFixedBody(),fa,world) {m_frames[1].m_space=BT_CONSTRAINT_WORLD_FRAME;}
btPhysXD6Constraint::btPhysXD6Constraint(const btTransform& world,btRigidBody& b,const btTransform& fb)
    :btPhysXD6Constraint(getFixedBody(),b,world,fb) {m_frames[0].m_space=BT_CONSTRAINT_WORLD_FRAME;}

btConstraintStatus btPhysXD6Constraint::setParameters(const btPhysXD6Parameters& p)
{
    const btConstraintStatus status=p.validate();
    if (!status.isOk()) return status;
    btConstraintLocalFrame frame;
    frame.m_transform=p.m_drivePose;
    if (!validFrame(frame)) return invalid("invalid D6 drive pose");
    if (m_parameters.m_extendedLimits!=p.m_extendedLimits) m_coverInitialized=false;
    m_parameters=p;
    wakeEndpoints();
    return m_status=btConstraintStatus();
}

btScalar btPhysXD6Constraint::getTwistAngle() const
{
    btQuaternion q = getRelativeTransform().getRotation();
    const bool flip = m_parameters.m_extendedLimits && m_coverInitialized ?
        m_relativeCover.dot(q) < 0 : q.w() < 0;
    if (flip) q = -q;
    return btPhysXJointGeometry::nativeTwistAngle(q);
}

btScalar btPhysXD6Constraint::getCouplingAngle() const
{
    const btQuaternion a = btPhysXJointGeometry::nativeFrameRotation(getRigidBodyA().getCenterOfMassRotation(),
        m_actorToCom[0], m_frames[0]);
    const btQuaternion b = btPhysXJointGeometry::nativeFrameRotation(getRigidBodyB().getCenterOfMassRotation(),
        m_actorToCom[1], m_frames[1]);
    return btPhysXJointGeometry::nativeRelativeTwist(a, b);
}
btScalar btPhysXD6Constraint::getSwingYAngle() const
{
    btQuaternion swing,twist;
    swingAndTwist(getRelativeTransform(),swing,twist);
    return swingAngle(swing.y(),swing.w());
}
btScalar btPhysXD6Constraint::getSwingZAngle() const
{
    btQuaternion swing,twist;
    swingAndTwist(getRelativeTransform(),swing,twist);
    return swingAngle(swing.z(),swing.w());
}

void btPhysXD6Constraint::buildRows(const btTransform& a,const btTransform& b,btPhysXTgsJointRows& output) const
{
    const btPhysXD6Parameters& p=m_parameters;
    const btQuaternion qa=a.getRotation();
    btQuaternion qb=b.getRotation();
    btQuaternion relative=qa.inverse()*qb;
    const bool flip=p.m_extendedLimits && m_coverInitialized ?
        m_relativeCover.dot(relative)<0 : relative.w()<0;
    if (flip) {qb=-qb; relative=-relative;}
    if (p.m_extendedLimits) {m_relativeCover=relative; m_coverInitialized=true;}

    const btVector3 position=a.invXform(b.getOrigin());
    const btVector3 ra=b.getOrigin()-getRigidBodyA().getCenterOfMassPosition();
    const btVector3 rb=b.getOrigin()-getRigidBodyB().getCenterOfMassPosition();
    D6Rows rows={output,ra,rb};
    drives(rows,p,qa,qb,relative,position);
    limits(rows,p,a,b.getBasis(),relative,position);

    int locked=0;
    for (int axis=0;axis<6;++axis)
        if (p.m_motion[axis]==BT_CONSTRAINT_LOCKED) locked|=1<<axis;
    const int angular=locked&56;
    if (angular==(1<<4) || angular==(1<<5))
    {
        const btVector3 bx=b.getBasis().getColumn(0);
        const btVector3 orthogonal=a.getBasis().getColumn(angular==(1<<4)?2:1);
        rows.lock(rows.angular(bx.cross(orthogonal),-bx.dot(orthogonal)));
        locked &= ~angular;
    }
    btVector3 correction(0,0,0);
    for (int i=0;i<3;++i)
        if (locked&(1<<i)) correction-=a.getBasis().getColumn(i)*position[i];
    rows.m_ra+=correction;
    output.m_anchorA=b.getOrigin()+correction;
    for (int i=0;i<3;++i)
        if (locked&(1<<i)) rows.lock(rows.linear(a.getBasis().getColumn(i),-position[i]));
    btVector3 axes[3];
    btPhysXJointGeometry::quaternionAxes(qa,qb,axes);
    for (int i=0;i<3;++i)
        if (locked&(1<<(i+3))) rows.lock(rows.angular(axes[i],-relative[i]));
}

btConstraintStatus btPhysXD6Constraint::validateDescription(const btConstraintDescription& d)
{
    if (d.m_category!=BT_CONSTRAINT_CATEGORY_D6 || d.m_payloadVersion!=2)
        return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"invalid D6 payload version");
    const btConstraintStatus common=validateRigidDescription(d);
    if (!common.isOk()) return common;
    btPhysXD6Parameters p; bool broken,initialized; btQuaternion cover;
    if (!decode(d,p,broken,initialized,cover)) return invalid("invalid D6 payload");
    btConstraintLocalFrame frame;
    frame.m_transform=p.m_drivePose;
    if (!validFrame(frame)) return invalid("invalid D6 drive pose");
    return p.validate();
}

btConstraintStatus btPhysXD6Constraint::writeDescription(uint64_t id,const btConstraintObjectRef& a,
    const btConstraintObjectRef& b,btConstraintDescription& out) const
{
    btConstraintDescription d;
    d.m_id=id; d.m_category=BT_CONSTRAINT_CATEGORY_D6;
    d.m_objects.push_back(a); d.m_objects.push_back(b);
    d.m_frameA=m_frames[0]; d.m_frameB=m_frames[1]; d.m_common=m_common; d.m_payloadVersion=2;
    const btPhysXD6Parameters& p=m_parameters;
    d.m_payload.push_back(static_cast<unsigned char>((m_broken?1:0)|(m_coverInitialized?2:0)|
        (p.m_useLinear?4:0)|(p.m_useDistance?8:0)|(p.m_useCone?16:0)|(p.m_usePyramid?32:0)|
        (p.m_driveLimitsAreForces?64:0)|(p.m_extendedLimits?128:0)));
    d.m_payload.push_back(static_cast<unsigned char>(p.m_angularDriveConfig));
    d.m_payload.push_back(p.m_improvedSlerp ? 1 : 0);
    for (auto motion:p.m_motion) d.m_payload.push_back(static_cast<unsigned char>(motion));
    for (const auto& l:p.m_linear) storeLimit(d.m_payload,l);
    storeLimit(d.m_payload,p.m_distance); storeLimit(d.m_payload,p.m_twist);
    storeLimit(d.m_payload,p.m_cone); storeLimit(d.m_payload,p.m_pyramid);
    using btPhysXJointPayload::put;
    put(d.m_payload,p.m_pyramidZLower); put(d.m_payload,p.m_pyramidZUpper); put(d.m_payload,p.m_lengthScale);
    for (const auto& drive:p.m_drive)
    {
        put(d.m_payload,drive.m_stiffness); put(d.m_payload,drive.m_damping); put(d.m_payload,drive.m_forceLimit);
        d.m_payload.push_back(static_cast<unsigned char>((drive.m_acceleration?1:0)|(drive.m_outputForce?2:0)));
    }
    for (int i=0;i<3;++i)
    {
        put(d.m_payload,p.m_drivePose.getOrigin()[i]);
        put(d.m_payload,p.m_driveLinearVelocity[i]); put(d.m_payload,p.m_driveAngularVelocity[i]);
        for (int j=0;j<3;++j) put(d.m_payload,p.m_drivePose.getBasis()[i][j]);
    }
    for (int i=0;i<4;++i) put(d.m_payload,m_relativeCover[i]);
    const btConstraintStatus status=validateDescription(d);
    if (status.isOk()) out=d;
    return status;
}

btConstraintStatus btPhysXD6Constraint::readDescription(const btConstraintDescription& d)
{
    const btConstraintStatus status=validateDescription(d);
    if (!status.isOk()) return status;
    decode(d,m_parameters,m_broken,m_coverInitialized,m_relativeCover);
    m_frames[0]=d.m_frameA; m_frames[1]=d.m_frameB; m_common=d.m_common;
    wakeEndpoints();
    return m_status=btConstraintStatus();
}
