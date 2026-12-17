/* Internal rigid joint batch shared by the two CPU worlds. Bullet zlib license. */
#ifndef BT_PHYSX_TGS_RIGID_JOINT_BLOCK_H
#define BT_PHYSX_TGS_RIGID_JOINT_BLOCK_H
#include "btPhysXTgsBody.h"
#include "BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h"

class btPhysXTgsRigidJointBlock
{
    struct Impl;
    Impl* m_impl;
    btPhysXTgsRigidJointBlock(const btPhysXTgsRigidJointBlock&) = delete;
    btPhysXTgsRigidJointBlock& operator=(const btPhysXTgsRigidJointBlock&) = delete;
public:
    btPhysXTgsRigidJointBlock();
    ~btPhysXTgsRigidJointBlock();
    btConstraintStatus prepare(btTypedConstraint& owner, const btPhysXTgsJointRows& source, const btPhysXTgsStep& step);
    btConstraintStatus solveIteration(btPhysXTgsRigidBody* a, btPhysXTgsRigidBody* b, const btPhysXTgsStep& step, int iteration);
    btPhysXTgsFeedback feedback(btTypedConstraint& owner, const btPhysXTgsJointRows& source, btScalar dt) const;
};
#endif
