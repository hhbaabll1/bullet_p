/* World-owned callback and constraint lifecycle. Bullet zlib license. */
#ifndef BT_PHYSX_CONSTRAINT_LIFECYCLE_H
#define BT_PHYSX_CONSTRAINT_LIFECYCLE_H

#include "BulletDynamics/ConstraintSolver/btPhysXCustomConstraint.h"
#include "BulletDynamics/Dynamics/btPhysXRuntimeState.h"

class btPhysXCpuScene;
class btPhysXTgsDynamicsWorld;
class btPhysXArticulationDynamicsWorld;
class btDiscreteDynamicsWorld;
class btPhysXArticulation;
class btMultiBody;
class btMultiBodyConstraint;
class btPhysXOrdinaryJointFactory;

class btPhysXActorTarget
{
	friend class btPhysXConstraintLifecycle;
	btRigidBody* body;
	btPhysXArticulation* tree;
	int link;
public:
	btPhysXActorTarget(btRigidBody& b) : body(&b), tree(nullptr), link(-1) {}
	btPhysXActorTarget(btPhysXArticulation& a, int i) : body(nullptr), tree(&a), link(i) {}
};

using btPhysXForceTarget = btPhysXActorTarget;

enum btPhysXActorNotificationFlag
{
	BT_PHYSX_SEND_SLEEP_NOTIFIES = 1u << 2,  // PxActorFlag
	BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW = 1u << 5  // PxRigidBodyFlag
};

// Exactly one endpoint is populated. Poses are actor frames, not COM frames.
struct btPhysXActorEvent
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	const btRigidBody* m_body;
	const btPhysXArticulation* m_tree;
	int m_link, m_substep;
	btTransform m_actorPose;
};

class btPhysXActorEventListener
{
public:
	virtual ~btPhysXActorEventListener() {}
	// Read only. Advance storage lasts until the next actual physics step.
	virtual void onAdvance(const btPhysXActorEvent*, int) {}
	virtual void onSleep(const btPhysXActorEvent*, int) {}
	virtual void onWake(const btPhysXActorEvent*, int) {}
};

struct btPhysXConstraintBreak
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTypedConstraint* constraint;
	void* externalReference;
	unsigned typeId;
	uint64_t id;
	int substep;  // Zero based within this stepSimulation call.
	btPhysXTgsFeedback feedback;  // Snapshot before the following substep.
};

class btPhysXConstraintBreakListener
{
public:
	virtual ~btPhysXConstraintBreakListener() {}
	// One read-only call per broken constraint after the substep solve,
	// before trigger/contact callbacks. Do not delete actors or joints here.
	virtual void onConstraintBreak(const btPhysXConstraintBreak* events, int count) = 0;
};

class btPhysXConstraintLifecycle
{
	friend class btPhysXTgsDynamicsWorld;
	friend class btPhysXContactRouting;
	friend class btPhysXArticulationDynamicsWorld;
	friend class btPhysXCustomConstraint;
	friend class btPhysXOrdinaryJointFactory;
	btDiscreteDynamicsWorld& m_world;
	btPhysXTgsDynamicsWorld* m_rigid;
	btPhysXArticulationDynamicsWorld* m_art;
	btAlignedObjectArray<btPhysXCustomConstraint*> m_custom;
	btAlignedObjectArray<btTypedConstraint*> m_watched;
	btAlignedObjectArray<btPhysXConstraintBreak> m_events;
	btPhysXConstraintBreakListener* m_listener;
	btConstraintStatus m_status;
	bool m_running, m_changing;
	bool m_reportResiduals = false;
	int m_substep;
	int m_firstBreak = 0;
	btAlignedObjectArray<btTypedConstraint*> m_suspendedCollisionRefs;
	void dispatchBreaks();
	btPhysXActorEventListener* m_actorListener = nullptr;
	btAlignedObjectArray<btPhysXActorEvent> m_advance, m_sleep, m_wake;
	struct LinkNotification
	{
		const btPhysXArticulation* tree;
		int link;
		unsigned flags;
	};
	btAlignedObjectArray<LinkNotification> m_linkNotifications;
	void forgetTree(const btPhysXArticulation& tree);
	void collectActorEvents();
	void dispatchSleepWake();
	static bool sleeping(const btRigidBody& body);
	static void observe(btRigidBody& body);
	// Keep the caller's registration order and backend choices. Only active
	// endpoints are passed to the island manager and the two solvers.
	bool m_filtered = false;
	btAlignedObjectArray<btTypedConstraint*> m_registeredConstraints;
	btAlignedObjectArray<btMultiBodyConstraint*> m_registeredMulti;
	btAlignedObjectArray<btRigidBody*> m_registeredBodies;
	void selectSimulated(bool restore);
	void wakeTouching(const btCollisionObject* object);
	static bool simulated(const btTypedConstraint& joint);
	enum LoadOp { Add, Set, Clear, Retain };
	btConstraintStatus changeLoad(btPhysXForceTarget target, LoadOp op, const btVector3* force,
		const btVector3* torque, btPhysXForceMode::Enum mode, bool flag);

	// Only actors using the optional policy participate in this graph. A tree
	// is one vertex, with separate interaction counts for each link.
	struct RuntimeNode
	{
		BT_DECLARE_ALIGNED_ALLOCATOR();
		btRigidBody* body;
		btPhysXArticulation* tree;
		btMultiBody* view;
		btPhysXRuntimeState* state;
		btTransform start;
		btVector3 force, torque;
		btAlignedObjectArray<int> interactions;
		int parent, flags;
		bool prepared, staticTouch, driven, awake;
		RuntimeNode() : body(0), tree(0), view(0), state(0), start(btTransform::getIdentity()),
			force(0,0,0), torque(0,0,0), parent(-1), flags(0), prepared(false),
			staticTouch(false), driven(false), awake(false) {}
	};
	btConstraintValueArray<RuntimeNode> m_runtimeNodes;
	btAlignedObjectArray<btRigidBody*> m_runtimeBodies, m_kinematics;
	btAlignedObjectArray<int> m_nodeByObject;
	btScalar m_runtimeDt = 0;
	btPhysXCpuScene& cpu() const;
	void beginRuntime(btScalar dt);
	void refreshRuntime();
	void finishRuntime(bool success);
	int runtimeIndex(const btCollisionObject* object, int& link) const;
	int root(int index);
	void connect(const btCollisionObject* a, const btCollisionObject* b);

	explicit btPhysXConstraintLifecycle(btPhysXTgsDynamicsWorld&);
	explicit btPhysXConstraintLifecycle(btPhysXArticulationDynamicsWorld&);
	btPhysXConstraintLifecycle(const btPhysXConstraintLifecycle&) = delete;
	btPhysXConstraintLifecycle& operator=(const btPhysXConstraintLifecycle&) = delete;
	void beginSimulation();
	bool beginSubstep(btScalar dt);
	void endSubstep(bool success);
	void endSimulation();
	void shutdown();
	void forgetting(btTypedConstraint* joint);
	void removeBody(btRigidBody* body);
	btConstraintStatus release(btPhysXCustomConstraint& joint);
	int count() const;
	btTypedConstraint* at(int index) const;
	bool accepts(const btTypedConstraint* joint) const;
	bool contains(const btTypedConstraint& joint) const;
	btCollisionObject* resolve(btRigidBody* body, btTransform& actorToCom) const;
	btConstraintStatus rebind(btTypedConstraint&, btRigidBody*, btRigidBody*, const btTransform*, btPhysXOrdinaryJointFactory*);
public:
    struct TreeImage;

	// Borrowed listener. Install before adding actors for initial state reports.
	btConstraintStatus setActorEventListener(btPhysXActorEventListener* listener);
	btConstraintStatus setActorNotificationFlags(btPhysXActorTarget target, unsigned flags);
	unsigned getActorNotificationFlags(btPhysXActorTarget target) const;
	bool busy() const { return m_running || m_changing; }
	// Keeps the actor in scene queries. Only real rigid actors (including
	// static and kinematic actors) may be suspended, never link proxies.
	btConstraintStatus setSimulationDisabled(btRigidBody& body, bool disabled);
	bool isConstraintInSimulation(const btTypedConstraint& joint) const;
	// Registered dynamic bodies support all modes. Articulation links
	// (including the root) accept eFORCE and eACCELERATION only.
	btConstraintStatus addForce(btPhysXForceTarget target, const btVector3& force,
		btPhysXForceMode::Enum mode = btPhysXForceMode::eFORCE, bool autowake = true);
	btConstraintStatus addTorque(btPhysXForceTarget target, const btVector3& torque,
		btPhysXForceMode::Enum mode = btPhysXForceMode::eFORCE, bool autowake = true);
	btConstraintStatus setForceAndTorque(btPhysXForceTarget target, const btVector3& force,
		const btVector3& torque, btPhysXForceMode::Enum mode = btPhysXForceMode::eFORCE);
	btConstraintStatus clearForce(btPhysXForceTarget target, btPhysXForceMode::Enum mode = btPhysXForceMode::eFORCE);
	btConstraintStatus clearTorque(btPhysXForceTarget target, btPhysXForceMode::Enum mode = btPhysXForceMode::eFORCE);
	btConstraintStatus setRetainAccelerations(btPhysXForceTarget target, bool enabled);
	const btPhysXForceState* getForceState(btPhysXForceTarget target) const;

	btConstraintStatus createConstraint(uint64_t id, btRigidBody* a, btRigidBody* b,
		btPhysXConstraintConnector& connector, const btPhysXConstraintShaderTable& shaders, unsigned dataSize,
		btConstraintSolverBackend backend, btPhysXCustomConstraint*& out);
	btPhysXCustomConstraint* find(uint64_t id) const;
	int getNbConstraints() const { return m_custom.size(); }
	btConstraintStatus setActors(btTypedConstraint& joint, btRigidBody* a, btRigidBody* b)
	{ return rebind(joint,a,b,0,0); }
	// Call after changing COM geometry or shifting the application's world.
	btConstraintStatus notifyComShift(btRigidBody& actor, const btTransform& actorToCom);
	btConstraintStatus notifyOriginShift(const btVector3& shift);
	btConstraintStatus setSolverResidualReporting(bool enabled);
	bool isSolverResidualReportingEnabled() const;
	btConstraintStatus setBreakListener(btPhysXConstraintBreakListener* listener);
	const btAlignedObjectArray<btPhysXConstraintBreak>& getBreakEvents() const { return m_events; }
	const btConstraintStatus& getStatus() const { return m_status; }
};
#endif
