/* Bullet CPU articulation TGS extension. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_TGS_H
#define BT_PHYSX_ARTICULATION_TGS_H

#include "btPhysXArticulation.h"
#include "BulletDynamics/Dynamics/btPhysXTgsStep.h"
#include "LinearMath/btSpatialAlgebra.h"

struct btPhysXArticulationVelocityDelta
{
	btAlignedObjectArray<btSpatialMotionVector> m_links;
	btAlignedObjectArray<btScalar> m_joints;
};

// Frame-start mass response. Inputs name the whole tree in its link/DOF order.
// Linear and angular components are world-space at the link COM.
class btPhysXArticulationResponse
{
	friend class btPhysXArticulationTgs;
	struct LinkFactor
	{
		int m_parent, m_dofOffset, m_dofCount;
		btSpatialTransformationMatrix m_fromParent;
		btSpatialMotionVector m_motion[3];
		btSymmetricSpatialDyad m_reducedInertia;
		btSpatialForceVector m_inertiaMotion[3];
		btMatrix3x3 m_inverseJointInertia;
		btSpatialMotionVector jointMotion(const btAlignedObjectArray<btScalar>& velocities) const;
	};
	btAlignedObjectArray<LinkFactor> m_links;
	int m_dofCount;
	bool m_fixedBase;
	btMatrix3x3 m_inverseLinear, m_inverseAngularSchur, m_forceToTorque;
	btConstraintStatus solve(const btAlignedObjectArray<btSpatialForceVector>& wrenches,
		const btAlignedObjectArray<btScalar>& efforts, const btAlignedObjectArray<btSpatialMotionVector>* bias,
		btPhysXArticulationVelocityDelta& result, const btSpatialForceVector* rootImpulse = 0) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulationResponse() : m_dofCount(0), m_fixedBase(false), m_inverseLinear(btMatrix3x3::getIdentity()),
		m_inverseAngularSchur(btMatrix3x3::getIdentity()), m_forceToTorque(btMatrix3x3::getIdentity()) {}
	// Empty armature means zero. A failed preparation leaves the previous factor intact.
	btConstraintStatus prepare(const btPhysXArticulation& tree,
		const btAlignedObjectArray<btScalar>& armature = btAlignedObjectArray<btScalar>());
	btConstraintStatus computeImpulseResponse(const btAlignedObjectArray<btSpatialForceVector>& linkImpulses,
		const btAlignedObjectArray<btScalar>& jointImpulses, btPhysXArticulationVelocityDelta& result) const;
	// Wrench at the root COM and efforts in DOF order. Uses the same factor as
	// the per-link impulse interface.
	btConstraintStatus computeGeneralizedImpulseResponse(const btSpatialForceVector& rootImpulse,
		const btAlignedObjectArray<btScalar>& jointImpulses, btPhysXArticulationVelocityDelta& result) const;
};

struct btPhysXArticulationTgsInput
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btVector3 m_gravity;
	// Empty arrays mean zero loads or armature. Link wrenches are forces and
	// torques at the COM in world axes. Joint forces and armature follow DOF order.
	btAlignedObjectArray<btSpatialForceVector> m_linkForces;
	btAlignedObjectArray<btScalar> m_jointForces, m_armature;
	int m_positionIterations, m_velocityIterations;
	bool m_externalForcesEveryPositionIteration;
	btPhysXArticulationTgsInput() : m_gravity(0, 0, 0), m_positionIterations(4), m_velocityIterations(1),
		m_externalForcesEveryPositionIteration(false) {}
};

// Staged CPU TGS for one articulation with no internal solver rows yet.
// Through finish/cancel the caller owns and keeps the tree alive. Only finish
// publishes to it. An external state change invalidates the prepared step.
class btPhysXArticulationTgs
{
	btPhysXArticulation* m_tree;
	uint64_t m_stateVersion;
	btPhysXTgsStep m_step;
	int m_iteration;
	bool m_iterationOpen, m_substepForces;
	btPhysXArticulationResponse m_response;
	btPhysXArticulationState m_state;
	btAlignedObjectArray<btPhysXArticulationLinkState> m_initialLinks;
	btAlignedObjectArray<btTransform> m_positionLinkCom;
	btAlignedObjectArray<btSpatialMotionVector> m_linkVelocity;
	btPhysXArticulationVelocityDelta m_externalAcceleration;
	btTransform m_rootComPose, m_comToActor;
	btScalar m_inverseTotalMass;
	btVector3 m_positionComDelta;

	bool current() const;
	btConstraintStatus addVelocity(const btPhysXArticulationVelocityDelta& delta, btScalar scale);
	btConstraintStatus advanceJointPositions(btScalar dt);

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	enum Phase { Idle, Position, Velocity, Writeback };
	btPhysXArticulationTgs();
	btPhysXArticulationTgs(const btPhysXArticulationTgs&) = delete;
	btPhysXArticulationTgs& operator=(const btPhysXArticulationTgs&) = delete;

	static btConstraintStatus validateInput(const btPhysXArticulation& tree, const btPhysXArticulationTgsInput& input);
	btConstraintStatus begin(btPhysXArticulation& tree, btScalar dt, const btPhysXArticulationTgsInput& input);
	// Apply substep loads, then allow solver impulses until endIteration().
	btConstraintStatus startIteration();
	btConstraintStatus applyImpulse(const btAlignedObjectArray<btSpatialForceVector>& linkImpulses,
		const btAlignedObjectArray<btScalar>& jointImpulses);
	// Stage deltas already computed with the prepared response. A later Bullet
	// sweep can change velocity during Writeback before finish() commits the tree.
	btConstraintStatus applyPreparedVelocityDelta(const btSpatialMotionVector& root,
		const btAlignedObjectArray<btScalar>& joints);
	btConstraintStatus endIteration();
	btConstraintStatus finish();
	void cancel();
	btConstraintStatus step(btPhysXArticulation& tree, btScalar dt, const btPhysXArticulationTgsInput& input);

	Phase getPhase() const;
	const btPhysXArticulationState& getWorkingState() const { return m_state; }
	const btSpatialMotionVector* getLinkVelocity(int linkIndex) const;
	const btPhysXArticulationResponse& getResponse() const { return m_response; }
};

#endif
