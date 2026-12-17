/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_D6_CONSTRAINT_H
#define BT_PHYSX_D6_CONSTRAINT_H

#include "btPhysXOrdinaryRigidJoint.h"

enum btPhysXD6DriveId
{
    BT_D6_DRIVE_X, BT_D6_DRIVE_Y, BT_D6_DRIVE_Z,
    BT_D6_DRIVE_SWING, BT_D6_DRIVE_TWIST, BT_D6_DRIVE_SLERP,
    BT_D6_DRIVE_SWING1, BT_D6_DRIVE_SWING2
};
enum btPhysXD6AngularDriveConfig { BT_D6_LEGACY, BT_D6_SWING_TWIST, BT_D6_SLERP };

struct btPhysXD6Drive
{
    btScalar m_stiffness, m_damping, m_forceLimit;
    bool m_acceleration, m_outputForce;
    btPhysXD6Drive();
    bool active() const { return m_stiffness != 0 || m_damping != 0; }
};

struct btPhysXD6Parameters
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btConstraintMotion m_motion[6];
    btConstraintLimitParameters m_linear[3], m_distance, m_twist, m_cone, m_pyramid;
    btScalar m_pyramidZLower, m_pyramidZUpper;
    // Cone uses m_lower/m_upper for the Y and Z half-angles.
    // Distance uses m_upper for radius. Pyramid uses its pair for Y.
    bool m_useLinear, m_useDistance, m_useCone, m_usePyramid;
    bool m_driveLimitsAreForces, m_extendedLimits, m_improvedSlerp;
    btScalar m_lengthScale;
    btPhysXD6AngularDriveConfig m_angularDriveConfig;
    // As in PhysX, SWING1 shares SWING's slot and SWING2 shares SLERP's slot.
    btPhysXD6Drive m_drive[6];
    btTransform m_drivePose;
    btVector3 m_driveLinearVelocity, m_driveAngularVelocity;

    btPhysXD6Parameters();
    btConstraintStatus validate() const;
    btConstraintStatus setAngularDriveConfig(btPhysXD6AngularDriveConfig config);
    btConstraintStatus setDrive(btPhysXD6DriveId channel, const btPhysXD6Drive& drive);
    const btPhysXD6Drive* getDrive(btPhysXD6DriveId channel) const;
};

class btPhysXD6Constraint : public btPhysXOrdinaryRigidJoint
{
    btPhysXD6Parameters m_parameters;
    mutable btQuaternion m_relativeCover;
    mutable bool m_coverInitialized;

    void buildRows(const btTransform&, const btTransform&, btPhysXTgsJointRows&) const override;
public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXD6Constraint(btRigidBody& a, btRigidBody& b, const btTransform& fa, const btTransform& fb);
    btPhysXD6Constraint(btRigidBody& a, const btTransform& fa, const btTransform& world);
    btPhysXD6Constraint(const btTransform& world, btRigidBody& b, const btTransform& fb);

    btConstraintStatus setParameters(const btPhysXD6Parameters& parameters);
    const btPhysXD6Parameters& getParameters() const { return m_parameters; }
    btTransform getRelativeTransform() const { return worldFrame(0).inverseTimes(worldFrame(1)); }
    btScalar getTwistAngle() const;
    btScalar getCouplingAngle() const;
    btScalar getSwingYAngle() const;
    btScalar getSwingZAngle() const;
    const btJointFeedback& getD6Feedback() const { return m_feedback; }
    btConstraintStatus writeDescription(uint64_t, const btConstraintObjectRef&,
        const btConstraintObjectRef&, btConstraintDescription&) const;
    btConstraintStatus readDescription(const btConstraintDescription&);
    static btConstraintStatus validateDescription(const btConstraintDescription&);
};
#endif
