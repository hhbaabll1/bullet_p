/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_ORDINARY_RIGID_JOINT_H
#define BT_PHYSX_ORDINARY_RIGID_JOINT_H

#include "btTypedConstraint.h"
#include "btConstraintExtension.h"

// Shared adapter for ordinary categories that build scalar joint rows directly.
// Category geometry is supplied by buildRows; Bullet SI and TGS prepare their
// own coefficients from the same unconverted row data.
class btPhysXOrdinaryRigidJoint : public btTypedConstraint
{
    friend class btPhysXConstraintLifecycle;
protected:
    btPhysXTgsJointRows m_prepared;
    btVector3 m_linearImpulse, m_angularImpulse;
    virtual void prepareRows();
    void resetPreparedRows();
    btConstraintLocalFrame m_frames[2];
    btTransform m_actorToCom[2];
    btConstraintCommonParameters m_common;
    btConstraintStatus m_status;
    btJointFeedback m_feedback;
    bool m_broken;

    btPhysXOrdinaryRigidJoint(btTypedConstraintType type, btRigidBody& a, btRigidBody& b,
        const btTransform& frameA, const btTransform& frameB);
    btTransform worldFrame(int endpoint) const;
    void wakeEndpoints();
    static bool validFrame(const btConstraintLocalFrame& frame);
    static btConstraintStatus validateCommon(const btConstraintCommonParameters& common);
    static btConstraintStatus validateRigidDescription(const btConstraintDescription& description, bool allowReferences = false);
    virtual void buildRows(const btTransform& a, const btTransform& b,
        btPhysXTgsJointRows&) const {}

public:
    BT_DECLARE_ALIGNED_ALLOCATOR();

    btConstraintStatus setFrames(const btConstraintLocalFrame& a, const btConstraintLocalFrame& b);
    btConstraintStatus setActorToCom(int endpoint, const btTransform& actorToCom);
    btConstraintStatus setCommonParameters(const btConstraintCommonParameters& common);
    const btConstraintCommonParameters& getCommonParameters() const { return m_common; }
    const btConstraintStatus& getStatus() const { return m_status; }
    const btTransform& getActorToCom(int endpoint) const { return m_actorToCom[endpoint]; }
    bool isBroken() const { return m_broken; }
    void repair();

    void getInfo1(btConstraintInfo1* info) override;
    void getInfo2(btConstraintInfo2* info) override;
    bool isPhysXBroken() const override { return m_broken; }
    bool supportsPhysXRebinding() const override { return true; }
protected:
    const btConstraintLocalFrame* physXLocalFrames() const override { return m_frames; }
    bool replacePhysXLocalFrames(const btConstraintLocalFrame& a, const btConstraintLocalFrame& b) override
    { return setFrames(a, b).isOk(); }
    btTransform physXActorFrame(int slot) const override { return getActorToCom(slot); }
    void onPhysXActorsChanged(btRigidBody*, btRigidBody*, const btTransform*) override;
    void onPhysXOriginShift(const btVector3&) override;
public:
    bool bindPhysXTgsLinkFrame(int index, const btTransform& frame) override
    { return setActorToCom(index, frame).isOk(); }
    bool getPhysXTgsJointRows(btPhysXTgsJointRows& rows) override;
    void onPhysXTgsFeedback(const btPhysXTgsFeedback& value) override;
    bool finalizeExtensionRow(btSolverConstraint& row, int index,
        const btContactSolverInfo& info, const btSolverBody& a, const btSolverBody& b) override;
    void onExtensionRowSolved(int index, btScalar impulse, btScalar dt) override;
    void setParam(int, btScalar, int = -1) override;
    btScalar getParam(int, int = -1) const override;
};

#endif
