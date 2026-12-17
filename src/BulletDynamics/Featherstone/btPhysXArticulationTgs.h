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
	friend class btPhysXArticulationDynamics;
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
		btPhysXArticulationVelocityDelta& result, const btSpatialForceVector* rootImpulse = 0,
		btAlignedObjectArray<btSpatialForceVector>* articulatedLoads = 0) const;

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
	// Empty uses the native link CFM scale (0.025). The fixed base contributes zero.
	btAlignedObjectArray<btScalar> m_linkCfmScales;
	btScalar m_lengthScale;
	int m_positionIterations, m_velocityIterations;
	bool m_externalForcesEveryPositionIteration, m_driveLimitsAreForces;
	bool m_enableSolverResidualReporting = false;
	// Match the CPU PxReal position register for prismatic and revolute joints.
	bool m_nativeScalarJointPositions = false;
	bool hasLoads() const;
	btPhysXArticulationTgsInput() : m_gravity(0, 0, 0), m_lengthScale(1), m_positionIterations(4), m_velocityIterations(1),
		m_externalForcesEveryPositionIteration(false), m_driveLimitsAreForces(false) {}
};

// Staged CPU TGS for one articulation, including its internal joint rows.
// Through finish/cancel the caller owns and keeps the tree alive. Only finish
// publishes to it. An external state change invalidates the prepared step.
struct btPhysXCpuResidual;
class btPhysXArticulationTgs
{
	friend class btPhysXArticulationConstraintSolver;
	friend class btPhysXArticulationDynamicsWorld;
	btPhysXCpuResidual* m_sceneResidual = nullptr;
	btPhysXArticulationResidual m_residual;
	bool m_reportResiduals = false;
	btAlignedObjectArray<btScalar> m_initialJointVelocity;
	btAlignedObjectArray<btSpatialForceVector> m_appliedForces, m_externalImpulses, m_substepLoads;
	btAlignedObjectArray<btSpatialMotionVector> m_motionAcceleration, m_solverDeltaVelocity;
	btConstraintStatus collectStepData(btPhysXArticulationStepData& out) const;
	bool m_internalDone = false, m_deferVelocityLimit = false;
	btConstraintStatus solveSceneInternal(bool contactLast, btPhysXCpuResidual* errors);
	friend class btPhysXTgsEndpoint;
	struct SpatialRow
	{
		int m_link, m_parent;
		btSpatialForceVector m_parentJacobian, m_childJacobian;
		btScalar project(const btAlignedObjectArray<btSpatialMotionVector>& motion) const
		{
			return motion[m_link].dot(m_childJacobian) - motion[m_parent].dot(m_parentJacobian);
		}
		void addImpulse(btAlignedObjectArray<btSpatialForceVector>& impulses, btScalar scale) const
		{
			impulses[m_parent] -= m_parentJacobian * scale;
			impulses[m_link] += m_childJacobian * scale;
		}
	};
	struct InternalRow
	{
		SpatialRow m_spatial;
		const btPhysXArticulationJointAxisParameters* m_parameters;
		btScalar m_response, m_inverseResponse;
		btScalar m_errorLow, m_errorHigh, m_lowImpulse, m_highImpulse;
		btScalar m_driveVelocityMultiplier, m_driveBias, m_driveRhs, m_driveElapsedBias;
		btScalar m_maxDriveImpulse, m_driveImpulse, m_externalJointForce;
		btScalar m_legacyFrictionImpulse, m_frictionImpulse;
		bool m_limited;

		btScalar solveLimit(btScalar speed, btScalar positionDelta, btScalar dt, btScalar erp, bool velocityIteration);
		btScalar solveDrive(btScalar speed, btScalar positionDelta, btScalar elapsed, btScalar effectiveDt,
			bool perSubstep, bool velocityIteration);
	};
	struct MimicRow
	{
		int m_a, m_b;
		btScalar m_ratio, m_offset;
		btScalar m_positionVelocityMultiplier, m_positionBias, m_velocityMultiplier;
	};
	struct TendonRow
	{
		SpatialRow m_spatial;
		btScalar m_velocityMultiplier, m_bias, m_limitBias;
		btScalar m_appliedImpulse, m_appliedLimitImpulse;
		btScalar solve(btScalar speed, btScalar error, btScalar limitError, btScalar effortScale);
	};
	struct FixedTendonRow
	{
		TendonRow m_row;
		int m_dof, m_parentLink;
		btScalar m_coefficient, m_recipCoefficient;
	};
	struct FixedTendon
	{
		const btPhysXArticulationFixedTendon* m_definition;
		int m_start, m_end;
	};
	struct SpatialTendonNode
	{
		int m_parent, m_link;
		btVector3 m_offset, m_worldPoint;
		btScalar m_coefficient, m_length;
	};
	struct SpatialTendonRow
	{
		TendonRow m_row;
		int m_leaf;
		const btPhysXArticulationTendonLength* m_length;
	};
	btPhysXArticulation* m_tree;
	uint64_t m_stateVersion, m_stepVersion;
	btPhysXTgsStep m_step;
	int m_iteration;
	bool m_iterationOpen, m_substepForces, m_lateExternalDelta;
	bool m_nativeScalarJointPositions = false;
	btPhysXArticulationResponse m_response;
	btPhysXArticulationState m_state;
	btAlignedObjectArray<btPhysXArticulationLinkState> m_initialLinks;
	btAlignedObjectArray<btTransform> m_positionLinkCom;
	btAlignedObjectArray<btSpatialMotionVector> m_linkVelocity;
	btAlignedObjectArray<btSpatialMotionVector> m_linkDeltaMotion;
	btAlignedObjectArray<InternalRow> m_internalRows;
	btAlignedObjectArray<MimicRow> m_mimicRows;
	btAlignedObjectArray<FixedTendon> m_fixedTendons;
	btAlignedObjectArray<FixedTendonRow> m_fixedTendonRows;
	btAlignedObjectArray<SpatialTendonNode> m_spatialTendonNodes;
	btAlignedObjectArray<SpatialTendonRow> m_spatialTendonRows;
	btAlignedObjectArray<btSpatialForceVector> m_rowLinkImpulses;
	btAlignedObjectArray<btScalar> m_rowJointImpulses;
	btAlignedObjectArray<btScalar> m_linkCfmScales, m_linkCfms;
	btScalar m_lengthScale;
	btPhysXArticulationVelocityDelta m_externalAcceleration;
	btTransform m_rootComPose, m_comToActor;
	btScalar m_inverseTotalMass;
	btVector3 m_positionComDelta;

	bool current() const;
	SpatialRow buildJointSpatialRow(const btPhysXArticulation& tree, int dofIndex) const;
	btConstraintStatus computeRowResponse(const SpatialRow& row, btScalar impulse, btPhysXArticulationVelocityDelta& result);
	btConstraintStatus prepareLinkCfm(const btPhysXArticulation& tree, int link, btScalar& cfm);
	void trackLinkMotion();
	btConstraintStatus computeLinkResponse(int link, const btSpatialForceVector& impulse, btPhysXArticulationVelocityDelta& result,
		int otherLink = -1, const btSpatialForceVector& otherImpulse = btSpatialForceVector());
	btConstraintStatus validateContactDelta(const btPhysXArticulationVelocityDelta& delta) const;
	btConstraintStatus prepareInternalRows(const btPhysXArticulation& tree, const btPhysXArticulationTgsInput& input,
		const btAlignedObjectArray<btSpatialForceVector>& external, const btAlignedObjectArray<btSpatialForceVector>& internal,
		const btPhysXArticulationVelocityDelta& internalAcceleration);
	btConstraintStatus solveInternalRows(bool velocityIteration, bool maxOnly=false);
	btConstraintStatus prepareCoupledConstraints(const btPhysXArticulation& tree);
	btConstraintStatus prepareMimicRows(const btPhysXArticulation& tree);
	btConstraintStatus prepareFixedTendons(const btPhysXArticulation& tree);
	btConstraintStatus prepareSpatialTendons(const btPhysXArticulation& tree);
	btConstraintStatus prepareTendonRow(TendonRow& row, const btPhysXArticulationTendonSpring& spring);
	btConstraintStatus solveTreeConstraints(bool velocityIteration);
	btConstraintStatus solveMimicRows(bool velocityIteration);
	btConstraintStatus solveFixedTendons();
	btConstraintStatus solveSpatialTendons();
	btConstraintStatus updateSpatialTendonLengths();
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
	// Solve a velocity sweep when a Bullet sweep changed this tree during Writeback.
	btConstraintStatus endExternalSweep();
	btConstraintStatus endIteration();
	btConstraintStatus finish(bool sceneManaged = false);
	void cancel();
	btConstraintStatus step(btPhysXArticulation& tree, btScalar dt, const btPhysXArticulationTgsInput& input);

	Phase getPhase() const;
	const btPhysXArticulationState& getWorkingState() const { return m_state; }
	const btSpatialMotionVector* getLinkVelocity(int linkIndex) const;
	const btPhysXArticulationResponse& getResponse() const { return m_response; }
};

#endif
