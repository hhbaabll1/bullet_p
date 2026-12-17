/* Shared CPU TGS endpoints and motion state. Bullet zlib license. */
#ifndef BT_PHYSX_TGS_BODY_H
#define BT_PHYSX_TGS_BODY_H

#include "BulletDynamics/ConstraintSolver/btConstraintExtension.h"
#include "btPhysXTgsStep.h"
#include "LinearMath/btSpatialAlgebra.h"

class btPhysXArticulationTgs;
class btRigidBody;
struct btPhysXContactEndpoint;

enum btPhysXTgsBodyType
{
	BT_PHYSX_TGS_STATIC, BT_PHYSX_TGS_DYNAMIC, BT_PHYSX_TGS_KINEMATIC, BT_PHYSX_TGS_ARTICULATION,
	BT_PHYSX_CONTACT_STATIC = BT_PHYSX_TGS_STATIC, BT_PHYSX_CONTACT_DYNAMIC = BT_PHYSX_TGS_DYNAMIC,
	BT_PHYSX_CONTACT_KINEMATIC = BT_PHYSX_TGS_KINEMATIC, BT_PHYSX_CONTACT_ARTICULATION = BT_PHYSX_TGS_ARTICULATION
};
typedef btPhysXTgsBodyType btPhysXContactBodyType;

struct btPhysXTgsRigidBodyState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTransform m_pose, m_actorToCom;
	btVector3 m_linearVelocity, m_angularVelocity, m_inverseInertia;
	btVector3 m_linearMask, m_angularMask;
	btScalar m_inverseMass;
	btPhysXTgsRigidBodySettings m_settings;
	btPhysXTgsRigidBodyState() : m_pose(btTransform::getIdentity()), m_actorToCom(btTransform::getIdentity()), m_linearVelocity(0, 0, 0),
		m_angularVelocity(0, 0, 0), m_inverseInertia(1, 1, 1), m_linearMask(1, 1, 1), m_angularMask(1, 1, 1), m_inverseMass(1) {}
};

btPhysXTgsBodyType btPhysXTgsClassifyRigidBody(const btRigidBody& body);
btPhysXTgsRigidBodyState btPhysXTgsReadRigidBody(const btRigidBody& body);
btVector3 btPhysXTgsLimitVelocity(const btVector3& velocity, btScalar limit);
bool btPhysXTgsIsAxisMask(const btVector3& value);

// The frame-start mass and pose describe the shared solver body for one step.
// The caller advances this state once per position iteration.
class btPhysXTgsRigidBody
{
	friend class btPhysXHardContactTgs;
	friend class btPhysXTgsEndpoint;
	btConstraintObjectRef m_object;
	btPhysXTgsBodyType m_type;
	uint64_t m_step, m_version;
	int m_positionSteps;
	btPhysXTgsRigidBodyState m_initial;
	btTransform m_pose;
	btMatrix3x3 m_sqrtInverseInertia, m_sqrtInertia;
	btVector3 m_linearVelocity, m_scaledAngularVelocity, m_deltaLinear, m_deltaScaledAngular;
	btVector3 worldAngular(const btVector3& scaled) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXTgsRigidBody() : m_type(BT_PHYSX_TGS_STATIC), m_step(0), m_version(0), m_positionSteps(0) {}
	btConstraintStatus initialize(uint64_t step, const btConstraintObjectRef& object,
		btPhysXTgsBodyType type, const btPhysXTgsRigidBodyState& initial);
	btConstraintStatus initialize(uint64_t step, const btPhysXContactEndpoint& endpoint, const btPhysXTgsRigidBodyState& initial);
	btPhysXTgsRigidBodyState getState() const;
	btVector3 getIntegratedAngularMotion() const { return worldAngular(m_deltaScaledAngular); }
	// Native 1D rows use inertia-scaled angular Jacobians and motion.
	const btVector3& getIntegratedScaledAngularMotion() const { return m_deltaScaledAngular; }
	btConstraintStatus setVelocities(const btVector3& linear, const btVector3& angular);
	btConstraintStatus advance(btScalar positionDt);
};

struct btPhysXTgsEndpointState
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btConstraintObjectRef m_object;
	btPhysXTgsBodyType m_type;
	btPhysXTgsRigidBodyState m_initial;
	btTransform m_pose, m_actorPose;
	btTransform frameWorld(const btConstraintLocalFrame& frame) const
	{
		btConstraintCoordinateState state;
		state.m_comWorld = m_pose;
		state.m_actorWorld = m_actorPose;
		return btConstraintFrameToWorld(frame, state);
	}
	btSpatialMotionVector m_velocity, m_motion;
	uint64_t m_version;
	int m_positionSteps;
};

// Link indices here follow the tree (root = 0). Object references use Bullet's
// link numbering (root = -1). Endpoints live until the prepared block finishes.
class btPhysXTgsEndpoint
{
	friend class btPhysXHardContactTgs;
	const btPhysXTgsRigidBody* m_rigid;
	btPhysXArticulationTgs* m_articulation;
	int m_link;
	bool m_world;

public:
	btPhysXTgsEndpoint() : m_rigid(0), m_articulation(0), m_link(-1), m_world(false) {}
	explicit btPhysXTgsEndpoint(const btPhysXTgsRigidBody& body) : m_rigid(&body), m_articulation(0), m_link(-1), m_world(false) {}
	btPhysXTgsEndpoint(btPhysXArticulationTgs& tree, int link) : m_rigid(0), m_articulation(&tree), m_link(link), m_world(false) {}
	static btPhysXTgsEndpoint world();
	bool sameTree(const btPhysXTgsEndpoint& other) const { return m_articulation && m_articulation == other.m_articulation; }
	bool isLink() const { return m_articulation != 0; }
	const btPhysXTgsRigidBody* rigidBody() const { return m_rigid; }
	bool sameObject(const btPhysXTgsEndpoint& other) const;
	// A negative iteration samples frame-start preparation. A nonnegative one
	// samples an open iteration. Rigid position advancement is caller-owned.
	btConstraintStatus read(uint64_t serial, const btPhysXTgsStep& step, int iteration, btPhysXTgsEndpointState& out, uint64_t expectedVersion = 0) const;
	btConstraintStatus cfm(btScalar& value) const;
	btSpatialForceVector solverJacobian(const btSpatialForceVector& worldJacobian) const;
	btConstraintStatus checkVelocity(const btPhysXTgsRigidBody* body, const btSpatialMotionVector& velocity) const;
	void writeVelocity(btPhysXTgsRigidBody* body, const btSpatialMotionVector& velocity) const;

	// Responses use scaled angular coordinates for rigid bodies and world
	// angular coordinates for links. Both Jacobians have their final signs.
	static btConstraintStatus computePairResponse(const btPhysXTgsEndpoint (&endpoints)[2],
		const btSpatialForceVector (&jacobians)[2], const btScalar (&linearScales)[2], const btScalar (&angularScales)[2],
		bool coupleSameTree, btSpatialMotionVector (&deltas)[2], btScalar& unitResponse);
	// Impulses are already signed and scaled, in world axes at the link COM.
	static btConstraintStatus applyTreeImpulses(const btPhysXTgsEndpoint (&endpoints)[2], const btSpatialForceVector (&impulses)[2]);
};

typedef btPhysXTgsEndpoint btPhysXTgsContactBody;

#endif
