/* Standalone rigid contact TGS interfaces. Bullet zlib license. */
#ifndef BT_PHYSX_HARD_CONTACT_TGS_H
#define BT_PHYSX_HARD_CONTACT_TGS_H

#include "btPhysXContactInput.h"
#include "BulletDynamics/Dynamics/btPhysXTgsStep.h"
#include "LinearMath/btSpatialAlgebra.h"

class btPhysXArticulationTgs;

struct btPhysXTgsRigidBodyState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTransform m_pose;  // World COM pose. Inverse inertia is diagonal in these axes.
	btVector3 m_linearVelocity, m_angularVelocity, m_inverseInertia;
	btScalar m_inverseMass;
	btPhysXTgsRigidBodyState() : m_pose(btTransform::getIdentity()), m_linearVelocity(0, 0, 0),
		m_angularVelocity(0, 0, 0), m_inverseInertia(1, 1, 1), m_inverseMass(1) {}
};

// Frame-start mass and pose are frozen for all contact pairs on this body.
// The input velocity already includes any external forces for this frame.
class btPhysXTgsRigidBody
{
	friend class btPhysXHardContactTgs;
	btConstraintObjectRef m_object;
	btPhysXContactBodyType m_type;
	uint64_t m_step, m_version;
	btPhysXTgsRigidBodyState m_initial;
	btTransform m_pose;
	btMatrix3x3 m_sqrtInverseInertia, m_sqrtInertia;
	btVector3 m_linearVelocity, m_scaledAngularVelocity, m_deltaLinear, m_deltaScaledAngular;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXTgsRigidBody() : m_type(BT_PHYSX_CONTACT_STATIC), m_step(0), m_version(0) {}
	btConstraintStatus initialize(uint64_t step, const btPhysXContactEndpoint& endpoint, const btPhysXTgsRigidBodyState& initial);
	btPhysXTgsRigidBodyState getState() const;
	// Update actual world velocities without changing the frame-start data.
	btConstraintStatus setVelocities(const btVector3& linear, const btVector3& angular);
	// Call once per body after all pairs in a position iteration have been solved.
	btConstraintStatus advance(btScalar positionDt);
};

// A working rigid body or a link in a prepared articulation step. Link indices
// are tree indices (root = 0), while the frame object reference uses root = -1.
class btPhysXTgsContactBody
{
	friend class btPhysXHardContactTgs;
	const btPhysXTgsRigidBody* m_rigid;
	btPhysXArticulationTgs* m_articulation;
	int m_link;

public:
	btPhysXTgsContactBody() : m_rigid(0), m_articulation(0), m_link(-1) {}
	explicit btPhysXTgsContactBody(const btPhysXTgsRigidBody& body) : m_rigid(&body), m_articulation(0), m_link(-1) {}
	btPhysXTgsContactBody(btPhysXArticulationTgs& articulation, int link) : m_rigid(0), m_articulation(&articulation), m_link(link) {}
};

struct btPhysXContactNormalImpulse
{
	int m_sourceIndex, m_patchIndex;
	btScalar m_impulse;
};

struct btPhysXContactFrictionImpulse
{
	btVector3 m_axes[2];
	btScalar m_impulses[2];
	int m_sourceIndex, m_patchIndex, m_anchorIndex;

	// Signed impulse on endpoint 0 in world axes.
	btVector3 getWorldImpulse() const { return m_axes[0] * m_impulses[0] + m_axes[1] * m_impulses[1]; }
};

struct btPhysXContactTorsionalImpulse
{
	btVector3 m_axis;
	btScalar m_effectiveRadius, m_impulse;
	int m_patchIndex;

	// Signed angular impulse on endpoint 0, before inverse inertia scaling.
	btVector3 getWorldAngularImpulse() const { return m_axis * m_impulse; }
};

struct btPhysXPatchContactResult
{
	btAlignedObjectArray<btPhysXContactNormalImpulse> m_normalImpulses;
	btAlignedObjectArray<btPhysXContactFrictionImpulse> m_frictionImpulses;
	btAlignedObjectArray<btPhysXContactPatchState> m_patches;
	btAlignedObjectArray<btPhysXContactTorsionalImpulse> m_torsionalImpulses;
};

// One prepared contact block. Several blocks can share a working rigid body
// or a prepared articulation step. The caller advances bodies and trees once
// per position iteration and publishes their final states.
class btPhysXHardContactTgs
{
	struct Jacobian
	{
		btVector3 m_direction, m_scaledCross[2];
		btScalar m_unitResponse, m_inverseResponse;
		int m_extendedIndex;
		btScalar project(const btVector3& relativeLinear, const btVector3& angularA, const btVector3& angularB) const;
	};
	struct ExtendedResponse
	{
		btSpatialMotionVector m_delta[2];
	};
	struct Row
	{
		Jacobian m_jacobian;
		btScalar m_separation, m_targetVelocity, m_biasCoefficient, m_velocityMultiplier, m_maxImpulse;
		bool prepareSpring(const btPhysXContactMaterial& material, btConstraintSpringMode mode, btScalar dt, bool enableDamping);
	};
	struct Tangent
	{
		Jacobian m_jacobian;
		btScalar m_error, m_targetVelocity;
	};
	struct Anchor
	{
		Tangent m_tangents[2];
	};
	struct Torsion
	{
		Jacobian m_jacobian;
		btScalar m_targetVelocity;
	};
	struct Patch
	{
		int m_firstNormal, m_normalCount, m_firstAnchor, m_anchorCount, m_torsionalIndex;
		btScalar m_staticFriction, m_dynamicFriction, m_maxDepenetrationVelocity, m_minNormalLoad;
	};

	btPhysXTgsContactBody m_bodies[2];
	uint64_t m_bodyVersions[2];
	btPhysXTgsStep m_step;
	int m_iteration;
	btScalar m_inverseMass[2], m_linearScale[2], m_inertiaScale[2];
	btScalar m_frictionScale, m_frictionBias, m_cfm;
	bool m_extended;
	btAlignedObjectArray<Row> m_rows;
	btAlignedObjectArray<Patch> m_patches;
	btAlignedObjectArray<Anchor> m_anchors;
	btAlignedObjectArray<Torsion> m_torsionRows;
	btAlignedObjectArray<ExtendedResponse> m_extendedResponses;
	btAlignedObjectArray<btPhysXContactNormalImpulse> m_impulses;
	btAlignedObjectArray<btPhysXContactFrictionImpulse> m_frictionImpulses;
	btAlignedObjectArray<btPhysXContactTorsionalImpulse> m_torsionalImpulses;
	btAlignedObjectArray<btPhysXContactPatchState> m_patchStates;

	btConstraintStatus prepareBlock(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a, const btPhysXTgsContactBody& b,
		btScalar dt, int positions, int velocities, bool allowCompliant, bool patchFriction, const btPhysXContactPatchCache* cache);
	btConstraintStatus bindEndpoint(int index, const btPhysXTgsContactBody& body, const btPhysXContactEndpoint& endpoint,
		uint64_t serial, btPhysXTgsRigidBodyState& initial);
	btConstraintStatus prepareJacobian(Jacobian& out, const btVector3& direction, const btVector3& crossA,
		const btVector3& crossB, btScalar normalLengthSquared, bool friction = false);
	btConstraintStatus prepareAnchor(const btPhysXContactFrame& frame, const btPhysXContactPatchState& state,
		const btPhysXTgsRigidBodyState (&initial)[2], const btVector3 (&axes)[2], int patch, int anchor,
		int pointIndex, int targetIndex, btScalar normalLengthSquared);
	btConstraintStatus prepareTorsion(const btVector3& normal, btScalar radius, int patch);
	void applyImpulse(const Jacobian& jacobian, btScalar impulse, btVector3 (&linear)[2], btVector3 (&angular)[2],
		btSpatialForceVector (&treeImpulses)[2], bool angularOnly = false) const;
	btConstraintStatus commitTreeImpulses(const btSpatialForceVector (&treeImpulses)[2]) const;

public:
	btPhysXHardContactTgs() : m_step(0, 1, 0), m_iteration(0), m_frictionScale(0), m_frictionBias(0), m_cfm(0), m_extended(false)
	{
		m_bodyVersions[0] = m_bodyVersions[1] = 0;
		m_inverseMass[0] = m_inverseMass[1] = m_inertiaScale[0] = m_inertiaScale[1] = 0;
		m_linearScale[0] = m_linearScale[1] = 0;
	}
	btConstraintStatus prepare(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a, const btPhysXTgsRigidBody& b,
		btScalar dt, int positions, int velocities);
	// Hard and compliant normal rows. No friction rows are prepared here.
	btConstraintStatus prepareNormal(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a, const btPhysXTgsRigidBody& b,
		btScalar dt, int positions, int velocities);
	// Supports either normal mode, plus tangential and eligible torsional rows.
	// The optional cache can be read during preparation and committed after writeback.
	btConstraintStatus preparePatch(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a, const btPhysXTgsRigidBody& b,
		btScalar dt, int positions, int velocities, const btPhysXContactPatchCache* cache = 0);
	// For link endpoints, prepare after the trees begin and before their first
	// position iteration ends. All endpoints use the same step and iteration counts.
	btConstraintStatus prepareNormal(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a, const btPhysXTgsContactBody& b,
		btScalar dt, int positions, int velocities);
	btConstraintStatus preparePatch(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a, const btPhysXTgsContactBody& b,
		btScalar dt, int positions, int velocities, const btPhysXContactPatchCache* cache = 0);
	btConstraintStatus solveIteration(btPhysXTgsRigidBody& a, btPhysXTgsRigidBody& b);
	// Pass null for each bound link. Its tree must have an open iteration.
	btConstraintStatus solveIteration(btPhysXTgsRigidBody* a, btPhysXTgsRigidBody* b);
	// Sparse writeback in solve order. Reset unlisted entries on the input stream.
	const btAlignedObjectArray<btPhysXContactNormalImpulse>& getImpulses() const { return m_impulses; }
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>& getFrictionImpulses() const { return m_frictionImpulses; }
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>& getTorsionalImpulses() const { return m_torsionalImpulses; }
	const btAlignedObjectArray<btPhysXContactPatchState>& getPatchStates() const { return m_patchStates; }
};

// Complete fixed-input CPU TGS step for one pair. Failure leaves both body
// states and the writeback unchanged. This entry point solves hard normals.
btConstraintStatus btStepPhysXHardContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses);

// Complete normal-only step for hard and compliant contacts in the same frame.
btConstraintStatus btStepPhysXNormalContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses);

// Complete fixed-input step with hard or compliant normals and PATCH friction. On success the
// optional cache receives only state eligible for the next step.
btConstraintStatus btStepPhysXPatchContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btPhysXPatchContactResult& result, btPhysXContactPatchCache* cache = 0);

#endif
