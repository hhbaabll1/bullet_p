/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_SPHERICAL_CONSTRAINT_H
#define BT_PHYSX_SPHERICAL_CONSTRAINT_H

#include "btPhysXOrdinaryRigidJoint.h"

struct btPhysXSphericalParameters
{
    btScalar m_yAngle, m_zAngle;
    btScalar m_restitution, m_bounceThreshold, m_stiffness, m_damping;
    bool m_limitEnabled;

    btPhysXSphericalParameters();
    btConstraintStatus validate() const;
};

class btPhysXSphericalConstraint : public btPhysXOrdinaryRigidJoint
{
    btPhysXSphericalParameters m_parameters;

    btQuaternion swing() const;
    void buildRows(const btTransform& a, const btTransform& b,
        btPhysXTgsJointRows& rows) const override;

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();

    btPhysXSphericalConstraint(btRigidBody& a, btRigidBody& b,
        const btTransform& frameA, const btTransform& frameB);
    btPhysXSphericalConstraint(btRigidBody& a, const btTransform& frameA,
        const btTransform& worldFrame);
    btPhysXSphericalConstraint(const btTransform& worldFrame, btRigidBody& b,
        const btTransform& frameB);

    btConstraintStatus setParameters(const btPhysXSphericalParameters& parameters);
    const btPhysXSphericalParameters& getParameters() const { return m_parameters; }
    btScalar getSwingYAngle() const;
    btScalar getSwingZAngle() const;
    const btJointFeedback& getSphericalFeedback() const { return m_feedback; }

    btConstraintStatus writeDescription(uint64_t id, const btConstraintObjectRef& a,
        const btConstraintObjectRef& b, btConstraintDescription& description) const;
    btConstraintStatus readDescription(const btConstraintDescription& description);
    static btConstraintStatus validateDescription(const btConstraintDescription& description);
};

#endif
