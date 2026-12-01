#ifndef BT_PHYSX_PRISMATIC_CONSTRAINT_H
#define BT_PHYSX_PRISMATIC_CONSTRAINT_H

#include "btPhysXOrdinaryRigidJoint.h"

// PhysX PxPrismaticJoint's unique limit contract. The free axis is local X.
// Equal enabled bounds lock that axis at coincident joint frames, following
// ExtPrismaticJoint::PrismaticJointSolverPrep.
struct btPhysXPrismaticParameters
{
    btScalar m_lower, m_upper, m_restitution, m_bounceThreshold;
    btScalar m_stiffness, m_damping;
    bool m_limitEnabled;
    btPhysXPrismaticParameters();
    btConstraintStatus validate() const;
};

struct btPhysXPrismaticRow
{
    btVector3 m_linearA, m_angularA, m_linearB, m_angularB;
    btVector3 m_anchorA, m_anchorB;
    btScalar m_error, m_lower, m_upper, m_stiffness, m_damping;
    btScalar m_restitution, m_bounceThreshold;
    bool m_angular, m_limit, m_soft;
    btPhysXPrismaticRow();
};

// 5 locked rows + 0, 1 (equal bound), or 2 (lower/upper) X-axis rows.
int btBuildPhysXPrismaticRows(const btTransform& frameA,
    const btTransform& frameB, const btVector3& comA,
    const btVector3& comB, const btPhysXPrismaticParameters& parameters,
    btPhysXPrismaticRow rows[7]);

class btPhysXPrismaticConstraint : public btPhysXOrdinaryRigidJoint
{
    btPhysXPrismaticParameters m_parameters;

    void buildRows(const btTransform& a, const btTransform& b,
        btPhysXTgsJointRows& rows) const override;

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXPrismaticConstraint(btRigidBody& a, btRigidBody& b,
        const btTransform& frameA, const btTransform& frameB);
    btPhysXPrismaticConstraint(btRigidBody& a, const btTransform& frameA,
        const btTransform& worldFrame);
    btPhysXPrismaticConstraint(const btTransform& worldFrame, btRigidBody& b,
        const btTransform& frameB);
    btConstraintStatus setParameters(const btPhysXPrismaticParameters& parameters);
    const btPhysXPrismaticParameters& getParameters() const { return m_parameters; }
    const btJointFeedback& getPrismaticFeedback() const { return m_feedback; }
    btConstraintStatus writeDescription(uint64_t id, const btConstraintObjectRef& a,
        const btConstraintObjectRef& b, btConstraintDescription& description) const;
    btConstraintStatus readDescription(const btConstraintDescription& description);
    static btConstraintStatus validateDescription(const btConstraintDescription& description);
    btScalar getPosition() const;
    btScalar getVelocity() const;
};

#endif
