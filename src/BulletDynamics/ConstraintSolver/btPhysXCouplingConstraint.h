/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_COUPLING_CONSTRAINT_H
#define BT_PHYSX_COUPLING_CONSTRAINT_H

#include "btPhysXOrdinaryRigidJoint.h"

class btPhysXOrdinaryJointFactory;
class btPhysXArticulation;
class btPhysXArticulationDynamicsWorld;

// The child index uses tree numbering. IDs are stable across world rebuilds.
struct btPhysXCouplingCoordinate
{
    uint64_t m_id;
    int m_child;
    btTypedConstraint* m_joint;
    btPhysXCouplingCoordinate(uint64_t treeId, int child) : m_id(treeId), m_child(child), m_joint(0) {}
    btPhysXCouplingCoordinate(btTypedConstraint& joint, uint64_t id) : m_id(id), m_child(-1), m_joint(&joint) {}
};

// Referenced constraints are borrowed. Remove the coupling before releasing
// either joint, or use the ordinary factory for dependency-managed removal.
class btPhysXCouplingConstraint : public btPhysXOrdinaryRigidJoint
{
    btTypedConstraint* m_references[2];
    uint64_t m_referenceIds[2];
    const btPhysXArticulation* m_trees[2];
    int m_children[2], m_treeSigns[2];
    uint64_t m_treeVersions[2];
    friend class btPhysXArticulationDynamicsWorld;
    friend class btPhysXConstraintLifecycle;
    btScalar readCoordinate(int slot, bool angular) const;
    void writePhaseHeader(btAlignedObjectArray<unsigned char>& bytes) const;
    btScalar m_ratio;
    mutable btScalar m_previous[2], m_travel[2];
    // PhysX retains these signed solver inputs when a coordinate reference
    // goes null. resetPhase only resets the angle tracker.
    mutable btScalar m_rackPosition, m_rackAngle;
    mutable bool m_initialized;
    bool m_factoryBound;
    friend class btPhysXOrdinaryJointFactory;
    btConstraintStatus bindReferences(const btConstraintDescription&, const btPhysXOrdinaryJointFactory&);

    bool rack() const { return getConstraintType() == PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE; }
    void resetPhase();
    void buildRows(const btTransform&, const btTransform&, btPhysXTgsJointRows&) const override;
protected:
    btPhysXCouplingConstraint(btTypedConstraintType type, btRigidBody& a, btRigidBody& b,
        const btTransform& frameA, const btTransform& frameB, btScalar ratio);
    btConstraintStatus setReferences(btTypedConstraint* first, btTypedConstraint* second,
        uint64_t firstId, uint64_t secondId);
public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    // Restore after resolving both stable coordinates in the destination world.
    btConstraintStatus saveCouplingPhase(btAlignedObjectArray<unsigned char>& bytes) const;
    btConstraintStatus restoreCouplingPhase(const btAlignedObjectArray<unsigned char>& bytes);
    bool getPhysXTgsJointRows(btPhysXTgsJointRows& rows) override;
    btConstraintStatus setRatio(btScalar ratio);
    btScalar getRatio() const { return m_ratio; }
    btTypedConstraint* getReference(int slot) const { return slot >= 0 && slot < 2 ? m_references[slot] : nullptr; }
    const btJointFeedback& getCouplingFeedback() const { return m_feedback; }
    btConstraintStatus writeDescription(uint64_t, const btConstraintObjectRef&,
        const btConstraintObjectRef&, btConstraintDescription&) const;
    btConstraintStatus readDescription(const btConstraintDescription&);
    static btConstraintStatus validateDescription(const btConstraintDescription&);
};

class btPhysXGearConstraint : public btPhysXCouplingConstraint
{
public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXGearConstraint(btRigidBody& a,btRigidBody& b,const btTransform& fa,const btTransform& fb)
        :btPhysXCouplingConstraint(PHYSX_GEAR_CONSTRAINT_TYPE,a,b,fa,fb,0) {}
    btPhysXGearConstraint(btRigidBody& a, const btTransform& fa, const btTransform& world)
        : btPhysXGearConstraint(a, getFixedBody(), fa, world)
    { m_frames[1].m_space = BT_CONSTRAINT_WORLD_FRAME; }
    btPhysXGearConstraint(const btTransform& world, btRigidBody& b, const btTransform& fb)
        : btPhysXGearConstraint(getFixedBody(), b, world, fb)
    { m_frames[0].m_space = BT_CONSTRAINT_WORLD_FRAME; }
    btConstraintStatus setHinges(btTypedConstraint* first, btTypedConstraint* second,
        uint64_t firstId = 0, uint64_t secondId = 0)
    { return setReferences(first,second,firstId,secondId); }
    btConstraintStatus setGearRatio(btScalar ratio) { return setRatio(ratio); }
    btScalar getGearRatio() const { return getRatio(); }
};

class btPhysXRackAndPinionConstraint : public btPhysXCouplingConstraint
{
public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXRackAndPinionConstraint(btRigidBody& a,btRigidBody& b,const btTransform& fa,const btTransform& fb)
        :btPhysXCouplingConstraint(PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE,a,b,fa,fb,1) {}
    btPhysXRackAndPinionConstraint(btRigidBody& a, const btTransform& fa, const btTransform& world)
        : btPhysXRackAndPinionConstraint(a, getFixedBody(), fa, world)
    { m_frames[1].m_space = BT_CONSTRAINT_WORLD_FRAME; }
    btPhysXRackAndPinionConstraint(const btTransform& world, btRigidBody& b, const btTransform& fb)
        : btPhysXRackAndPinionConstraint(getFixedBody(), b, world, fb)
    { m_frames[0].m_space = BT_CONSTRAINT_WORLD_FRAME; }
    btConstraintStatus setJoints(btTypedConstraint* hinge, btTypedConstraint* slider,
        uint64_t hingeId = 0, uint64_t sliderId = 0)
    { return setReferences(hinge,slider,hingeId,sliderId); }
    btConstraintStatus setData(unsigned rackTeeth,unsigned pinionTeeth,btScalar rackLength);
};
#endif
