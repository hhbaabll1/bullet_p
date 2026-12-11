/* Bullet CPU articulation hybrid world extension. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_DYNAMICS_WORLD_H
#define BT_PHYSX_ARTICULATION_DYNAMICS_WORLD_H

#include "btMultiBodyDynamicsWorld.h"
#include "btPhysXArticulationTgs.h"
#include "BulletCollision/CollisionShapes/btEmptyShape.h"
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"

class btMultiBodyLinkCollider;
class btPhysXArticulationDynamicsWorld;

// Uses the Bullet Featherstone row builders and contact solver. When attached to
// a hybrid world, exchange velocities with its prepared trees on every sweep.
class btPhysXArticulationConstraintSolver : public btMultiBodyConstraintSolver
{
	friend class btPhysXArticulationDynamicsWorld;
	btPhysXArticulationDynamicsWorld* m_world;

protected:
	void convertContacts(btPersistentManifold** manifolds, int count, const btContactSolverInfo& info) override;
	btScalar solveGroupCacheFriendlyIterations(btCollisionObject** bodies, int numBodies,
		btPersistentManifold** manifolds, int numManifolds, btTypedConstraint** constraints, int numConstraints,
		const btContactSolverInfo& info, btIDebugDraw* debugDrawer) override;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulationConstraintSolver() : m_world(0) {}
};

// Opt-in Bullet world. As in btMultiBodyDynamicsWorld, the solver and scene
// services are caller-owned. Trees and shapes must outlive their registration.
class btPhysXArticulationDynamicsWorld : public btMultiBodyDynamicsWorld
{
	friend class btPhysXArticulationConstraintSolver;
	friend class btPhysXContactRouting;
	struct Binding;
	btAlignedObjectArray<Binding*> m_articulations;
	btPhysXArticulationConstraintSolver& m_hybridSolver;
	btPhysXContactRouting m_contactRouting;
	btEmptyShape m_emptyShape;
	btConstraintStatus m_status;
	int m_contactPositionIterations, m_contactVelocityIterations;
	bool m_stepping;

	Binding* find(const btPhysXArticulation& tree) const;
	Binding* findContactBinding(const btCollisionObject& object, int& link) const;
	btPhysXArticulationTgs* contactTree(const btCollisionObject& object, int& link, uint64_t& treeId) const;
	bool getContactVelocity(const btCollisionObject& object, btVector3& linear, btVector3& angular) const;
	void configureContactStep(btScalar timeStep);
	void remove(Binding& binding);
	void sync(Binding& binding);
	void startArticulationIterations();
	void endArticulationIterations();
	bool hasPendingArticulationIterations() const;
	void publishSolverVelocities(btAlignedObjectArray<btScalar>& deltas) const;
	void importSolverDeltas(const btAlignedObjectArray<btScalar>& deltas, bool warmStart);

protected:
	void predictUnconstraintMotion(btScalar timeStep) override;
	void solveConstraints(btContactSolverInfo& info) override;
	void integrateTransforms(btScalar timeStep) override;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulationDynamicsWorld(btDispatcher* dispatcher, btBroadphaseInterface* pairCache,
		btPhysXArticulationConstraintSolver& solver, btCollisionConfiguration* configuration);
	~btPhysXArticulationDynamicsWorld() override;

	btConstraintStatus addArticulation(btPhysXArticulation& tree,
		const btPhysXArticulationTgsInput& input = btPhysXArticulationTgsInput(), bool useWorldGravity = true);
	btConstraintStatus setArticulationInput(const btPhysXArticulation& tree,
		const btPhysXArticulationTgsInput& input, bool useWorldGravity = true);
	btConstraintStatus removeArticulation(const btPhysXArticulation& tree);

	// The view is a native constraint endpoint and optional force input. Root = -1
	// and tree link i = i - 1. Change poses and velocities through the tree.
	btMultiBody* getArticulationView(const btPhysXArticulation& tree);
	// Frames and indices here are the PhysX tree COM frames and tree indices.
	// A null shape keeps the link available to joints without collision pairs.
	btConstraintStatus setLinkCollisionShape(const btPhysXArticulation& tree, int link,
		btCollisionShape* shape, int group = btBroadphaseProxy::DefaultFilter,
		int mask = btBroadphaseProxy::AllFilter);
	btMultiBodyLinkCollider* getLinkCollider(const btPhysXArticulation& tree, int link);
	btConstraintStatus setArticulationSelfCollision(const btPhysXArticulation& tree, bool enabled);

	void addMultiBody(btMultiBody* body, int group = btBroadphaseProxy::DefaultFilter,
		int mask = btBroadphaseProxy::AllFilter) override;
	void removeMultiBody(btMultiBody* body) override;
	void addMultiBodyConstraint(btMultiBodyConstraint* constraint) override;
	void removeCollisionObject(btCollisionObject* object) override;
	void removeRigidBody(btRigidBody* body) override;
	void performDiscreteCollisionDetection() override;
	btPhysXContactRouting& getContactRouting() { return m_contactRouting; }
	const btPhysXContactRouting& getContactRouting() const { return m_contactRouting; }
	btConstraintStatus setContactTgsIterations(int positions, int velocities);
	void clearForces() override;
	// Use tree archives plus the application scene definition for mixed scenes.
	void serialize(btSerializer* serializer) override;
	int stepSimulation(btScalar timeStep, int maxSubSteps = 1, btScalar fixedTimeStep = btScalar(1.) / btScalar(60.)) override;
	const btConstraintStatus& getArticulationStatus() const { return m_status; }
};

#endif
