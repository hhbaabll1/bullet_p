/* Bullet reduced-coordinate articulation extension, 2026. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_H
#define BT_PHYSX_ARTICULATION_H

#include "BulletDynamics/Dynamics/btPhysXRuntimeState.h"
#include "btPhysXArticulationCouplings.h"
#include "btPhysXArticulationCache.h"
#include "LinearMath/btSpatialAlgebra.h"

struct btPhysXArticulationLinkDesc
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	int m_parentIndex;  // Root is link 0 with parent -1. Other parents precede their children.
	btConstraintArticulationJointType m_jointType;  // Inbound joint. Root has none.
	btConstraintMotion m_motion[6];
	btTransform m_parentPose, m_childPose;  // Joint frames in the parent and child actor frames.
	btTransform m_comLocalPose;  // Center-of-mass frame in the link actor frame.
	btScalar m_mass;
	btVector3 m_inertia;  // Principal moments in the COM frame.

	btPhysXArticulationLinkDesc();
};

struct btPhysXArticulationState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTransform m_rootPose;  // Root actor frame in world space.
	btVector3 m_rootLinearVelocity, m_rootAngularVelocity;  // World axes, linear velocity at the COM.
	btAlignedObjectArray<btScalar> m_jointPosition, m_jointVelocity;  // One entry per active joint DOF.
	// Optional per-link locked rotation-vector components of partial spherical joints.
	// Native TGS advances the full relative orientation and publishes only active axes.
	// Empty means zero. The components use the same joint-frame basis as jointPosition.
	btAlignedObjectArray<btVector3> m_sphericalPositionResidual;

	btPhysXArticulationState()
		: m_rootPose(btTransform::getIdentity()), m_rootLinearVelocity(0, 0, 0), m_rootAngularVelocity(0, 0, 0) {}
};

struct btPhysXArticulationLinkState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTransform m_actorWorld, m_comWorld;
	btVector3 m_linearVelocity, m_angularVelocity;  // World axes, linear velocity at the COM.
};

struct btPhysXArticulationDof
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	int m_linkIndex;
	btConstraintAxis m_axis;
	btVector3 m_axisInChildCom;
};

enum btPhysXArticulationDriveType
{
	BT_PHYSX_ART_DRIVE_NONE,
	BT_PHYSX_ART_DRIVE_FORCE,
	BT_PHYSX_ART_DRIVE_ACCELERATION
};

struct btPhysXArticulationDriveEnvelope
{
	btScalar m_maxEffort, m_maxActuatorVelocity, m_speedEffortGradient, m_velocityDependentResistance;
	btPhysXArticulationDriveEnvelope() : m_maxEffort(0), m_maxActuatorVelocity(0),
		m_speedEffortGradient(0), m_velocityDependentResistance(0) {}
};

struct btPhysXArticulationJointAxisParameters
{
	btScalar m_lower, m_upper;  // Position bounds for LIMITED motion only.
	btPhysXArticulationDriveType m_driveType;
	btScalar m_stiffness, m_damping, m_maxForce, m_targetPosition, m_targetVelocity;
	btPhysXArticulationDriveEnvelope m_envelope;
	btScalar m_staticFrictionEffort, m_dynamicFrictionEffort, m_viscousFrictionCoefficient;
	btScalar m_maxVelocity;

	btPhysXArticulationJointAxisParameters() : m_lower(0), m_upper(0), m_driveType(BT_PHYSX_ART_DRIVE_NONE),
		m_stiffness(0), m_damping(0), m_maxForce(0), m_targetPosition(0), m_targetVelocity(0),
		m_staticFrictionEffort(0), m_dynamicFrictionEffort(0), m_viscousFrictionCoefficient(0), m_maxVelocity(100) {}
};

struct btPhysXArticulationJointParameters
{
	btPhysXArticulationJointAxisParameters m_axes[6];  // Indexed by btConstraintAxis.
	btScalar m_frictionCoefficient;  // Legacy transmitted-load friction.
	btPhysXArticulationJointParameters() : m_frictionCoefficient(btScalar(0.05)) {}
};

struct btPhysXArticulationJointData
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTransform m_parentComPose, m_childComPose;
	int m_dofOffset, m_dofCount;
	int m_parametersIndex;
};

// Owns the authoritative tree and step-boundary state, independent of the solver.
// Link and DOF indices are local to this tree, never native PhysX cache indices.
class btPhysXArticulation : public btConstraintCoordinateProvider
{
	friend class btPhysXArticulationTgs;
	friend class btPhysXArticulationDynamics;
	btPhysXArticulationStepData m_lastStep;
	btAlignedObjectArray<btScalar> m_cacheJointForces;
	btAlignedObjectArray<btSpatialForceVector> m_cacheLinkForces;
	btAlignedObjectArray<btPhysXForceState> m_linkLoads;
	uint64_t m_cacheGeneration = 0;
	btConstraintStatus checkCache(const btPhysXArticulationCache&) const;
	bool hasCachedLoads() const;
	void clampJointVelocities(btAlignedObjectArray<btScalar>& velocities) const;
	friend class btPhysXArticulationDynamicsWorld;
	friend class btPhysXConstraintLifecycle;
	btPhysXRuntimeState m_runtime;
	btConstraintStatus commitState(const btPhysXArticulationState& state, bool keepSolverFeedback = false);
	btConstraintStatus prepareLinkChange(int link, const btPhysXArticulationLinkDesc& desc,
		btPhysXArticulation& updated) const;
	void commitLinkChange(int link, const btPhysXArticulation& updated, bool autowake);
	void updateRuntime(btScalar dt, const btAlignedObjectArray<int>* interactions);
	void autoWake(bool reset, bool force);
	uint64_t m_id;
	uint64_t m_stateVersion;
	uint64_t m_frameVersion = 0;
	uint64_t m_definitionVersion;
	bool m_fixedBase;
	bool m_hasPartialSpherical;
	bool m_useNativeJointDefaults;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> m_links;
	btAlignedObjectArray<btPhysXArticulationJointData> m_joints;
	btAlignedObjectArray<btPhysXArticulationDof> m_dofs;
	btAlignedObjectArray<btPhysXArticulationJointParameters> m_jointParameters;
	btPhysXArticulationCouplings m_couplings;
	btPhysXArticulationState m_state;
	btAlignedObjectArray<btPhysXArticulationLinkState> m_linkStates;

	btTransform computeLinkComPose(int linkIndex, const btTransform& parentCom,
		const btPhysXArticulationState& state) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulation() : m_id(0), m_stateVersion(0), m_definitionVersion(0),
		m_fixedBase(false), m_hasPartialSpherical(false), m_useNativeJointDefaults(true) {}
	btPhysXArticulation(const btPhysXArticulation& other) = default;
	btPhysXArticulation& operator=(const btPhysXArticulation& other);

	// Replaces the tree at a step boundary. Failure leaves the old tree and state intact.
	btConstraintStatus initialize(uint64_t id, bool fixedBase,
		const btAlignedObjectArray<btPhysXArticulationLinkDesc>& links,
		const btPhysXArticulationState* initialState = 0);
	// Parent and child actor frames. Updates kinematics without changing
	// DOF layout. For a registered tree use setArticulationJointFrames.
	btConstraintStatus setJointFrames(int link, const btTransform& parentPose, const btTransform& childPose,
		bool autowake = false);
	btConstraintStatus setState(const btPhysXArticulationState& state, bool autowake = true);
	btConstraintStatus setRuntimeSettings(const btPhysXRuntimeSettings& settings, btScalar lengthScale = 1);
	btConstraintStatus setLinkMotionSettings(int link, const btPhysXMotionSettings& settings);
	const btPhysXRuntimeState& getRuntime() const { return m_runtime; }
	btConstraintStatus setWakeCounter(btScalar seconds);
	btConstraintStatus wakeUp();
	btConstraintStatus putToSleep();
	bool isSleeping() const { return m_runtime.m_sleeping; }
	// For a registered tree prefer the world method, which synchronizes all colliders immediately.
	btConstraintStatus setFixedBase(bool fixed, bool autowake = true);
	// Evaluates a candidate state against the same topology without publishing it.
	btConstraintStatus evaluateState(const btPhysXArticulationState& state,
		btAlignedObjectArray<btPhysXArticulationLinkState>& links) const;
	const btPhysXArticulationState& getState() const { return m_state; }
	uint64_t getId() const { return m_id; }
	// Changes on definition replacement (initialize, assignment or readBinary).
	uint64_t getDefinitionVersion() const { return m_definitionVersion; }
	bool hasFixedBase() const { return m_fixedBase; }
	int getLinkCount() const { return m_links.size(); }
	int getDofCount() const { return m_dofs.size(); }  // Excludes the base.
	const btPhysXArticulationLinkDesc* getLink(int linkIndex) const;
	const btPhysXArticulationJointData* getInboundJoint(int linkIndex) const;
	// Unconfigured active inbound joints use the PhysX defaults in new trees.
	// Change the mode at a step boundary. BTPXART1-4 load in legacy mode.
	void setUseNativeJointDefaults(bool enabled);
	bool usesNativeJointDefaults() const { return m_useNativeJointDefaults; }
	// At a step boundary, install or replace the inbound joint's internal parameters.
	btConstraintStatus setJointParameters(int linkIndex, const btPhysXArticulationJointParameters& parameters, bool autowake = true);
	// Effective parameters, including implicit defaults. A null return denotes
	// a link without active DOFs or an unconfigured joint in legacy mode.
	const btPhysXArticulationJointParameters* getJointParameters(int linkIndex) const;
	// Replace the same-tree couplings at a step boundary. Order within each
	// list is solver order. An empty definition removes the couplings.
	btConstraintStatus setCouplings(const btPhysXArticulationCouplings& couplings, bool autowake = true);
	const btPhysXArticulationCouplings& getCouplings() const { return m_couplings; }
	const btPhysXArticulationLinkState* getLinkState(int linkIndex) const;
	const btPhysXArticulationDof* getDof(int dofIndex) const;
	int getDofIndex(int linkIndex, btConstraintAxis axis) const;  // -1 for inactive axes.
	// For a validated state and an inbound joint. The orientation is in joint axes.
	btQuaternion getJointRotation(int linkIndex, const btPhysXArticulationState& state) const;
	// Unit-coordinate spatial motion in world axes at the child COM.
	btSpatialMotionVector getJointMotion(int dofIndex, const btTransform& childCom) const;

	// Extension refs use {getId(), MULTIBODY_LINK, linkIndex - 1}. A link snapshot
	// includes only its own inbound joint DOFs, in the same order as getDof().
	virtual btConstraintStatus read(const btConstraintObjectRef& object, btConstraintCoordinateState& out) const;

	// Cache layout follows this tree's link and reduced DOF indices.
	btConstraintStatus createCache(btPhysXArticulationCache& cache) const;
	uint64_t getCacheDataSize() const;
	btConstraintStatus zeroCache(btPhysXArticulationCache& cache) const;
	btConstraintStatus copyInternalStateToCache(btPhysXArticulationCache& cache,
		unsigned flags = btPhysXArticulationCacheFlag::eALL) const;
	btConstraintStatus applyCache(const btPhysXArticulationCache& cache,
		unsigned flags = btPhysXArticulationCacheFlag::eALL, bool autowake = true);
	btConstraintStatus packJointData(const btAlignedObjectArray<btScalar>& maximum,
		btAlignedObjectArray<btScalar>& reduced) const;
	btConstraintStatus unpackJointData(const btAlignedObjectArray<btScalar>& reduced,
		btAlignedObjectArray<btScalar>& maximum) const;
	const btPhysXArticulationResidual& getSolverResidual() const { return m_lastStep.m_residual; }
	btConstraintStatus getLinkAcceleration(int link, btSpatialMotionVector& value) const;

	// Step-boundary definition and state. Derived link state is rebuilt on load.
	btConstraintStatus writeBinary(btAlignedObjectArray<unsigned char>& bytes) const;
	btConstraintStatus readBinary(const unsigned char* bytes, int size);
};

#endif
