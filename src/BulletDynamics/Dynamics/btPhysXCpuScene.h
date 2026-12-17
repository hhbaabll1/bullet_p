/* CPU scene policy shared by both PhysX integration worlds. Bullet zlib license. */
#ifndef BT_PHYSX_CPU_SCENE_H
#define BT_PHYSX_CPU_SCENE_H

#include "btPhysXTgsStep.h"
#include "BulletDynamics/ConstraintSolver/btConstraintExtension.h"
#include <map>
#include <vector>

class btCollisionObject;
class btDiscreteDynamicsWorld;
class btRigidBody;
class btMultiBody;
class btPhysXArticulation;
class btPhysXConstraintLifecycle;
class btPhysXContactRouting;
class btPhysXArticulationDynamicsWorld;
class btPhysXTgsDynamicsWorld;
struct btSolverBody;
struct btPhysXConstraintResidual;

enum btPhysXCpuBroadPhase
{
	BT_PHYSX_CPU_ABP, BT_PHYSX_CPU_PABP, BT_PHYSX_CPU_SAP, BT_PHYSX_CPU_MBP
};
struct btPhysXCpuRegion
{
	btVector3 m_min, m_max;
	btPhysXCpuRegion(const btVector3& lo, const btVector3& hi) : m_min(lo), m_max(hi) {}
};

struct btPhysXCpuSceneSettings
{
	bool m_enabled = false; // Leave the pre-existing world policy untouched by default.
	btPhysXCpuBroadPhase m_broadPhase = BT_PHYSX_CPU_PABP;
	std::vector<btPhysXCpuRegion> m_regions;
	int m_solverBatchSize = 128, m_solverArticulationBatchSize = 16;
	bool m_enhancedDeterminism = false;
	bool m_externalForcesEveryIteration = false;
	bool m_solveArticulationContactLast = false;
	// Enabled CPU policy follows PxReal accumulation in propagateTransform.
	// Turn off for btScalar accumulation of scalar articulation coordinates.
	bool m_nativeScalarJointPositions = true;
	bool m_enableStabilization = false, m_enableAveragePoint = false;
	bool m_enableBodyAccelerations = false, m_enableSolverResidualReporting = false;
	bool m_enableActiveActors = false, m_excludeKinematicsFromActiveActors = false;
};

struct btPhysXCpuResidual
{
	btScalar m_sumSquares = 0, m_maxResidual = 0;
	unsigned m_count = 0;
	btScalar rms() const { return m_count ? btSqrt(m_sumSquares / m_count) : 0; }
	void add(btScalar change, btScalar multiplier);
	void addScalar(btScalar change, btScalar multiplier);
	void combine(const btPhysXCpuResidual& other);
};

struct btPhysXCpuSceneStatistics
{
	int m_islands = 0, m_batches = 0, m_partitions = 0, m_overflow = 0;
	int m_headers = 0, m_fourWideHeaders = 0;
	int m_maxPositionIterations = 0, m_maxVelocityIterations = 0;
	int m_broadPhasePairs = 0, m_outOfBounds = 0;
	int m_jointSweeps = 0, m_contactSweeps = 0, m_forceApplications = 0;
	btPhysXCpuResidual m_position, m_velocity;
};

struct btPhysXCpuBodyInfo
{
	int m_island = -1, m_batch = -1;
	int m_positions = 0, m_velocities = 0;
	btVector3 m_linearAcceleration{0,0,0}, m_angularAcceleration{0,0,0};
};

// Indices, pointers and statistics refer only to the current/last substep.
class btPhysXCpuScene
{
	friend class btPhysXConstraintLifecycle;
	friend class btPhysXContactRouting;
	friend class btPhysXArticulationDynamicsWorld;
	friend class btPhysXArticulationConstraintSolver;
	friend class btPhysXTgsDynamicsWorld;
	friend class btPhysXTgsBulletSolver;
	struct Node
	{
		btPhysXCpuBodyInfo info;
		btRigidBody* body = nullptr;
		btMultiBody* tree = nullptr;
		const btPhysXArticulation* state = nullptr;
		btVector3 linear{0,0,0}, angular{0,0,0}, force{0,0,0}, torque{0,0,0};
		btVector3 linAcc{0,0,0}, angAcc{0,0,0};
		int parent = -1, flags = 0;
		bool held = false;
	};
	struct Task
	{
		int a, b, batch, partition, index, proxyA, proxyB;
		bool contact, extended, staticLink;
	};
	struct Header { int start, count; };
	btPhysXCpuSceneSettings m_options;
	btPhysXCpuSceneStatistics m_stats;
	std::vector<Node> m_nodes;
	std::map<const btCollisionObject*,int> m_lookup;
	std::map<const btMultiBody*,int> m_trees;
	std::map<const btCollisionObject*,btPhysXCpuBodyInfo> m_links;
	std::vector<btPhysXTgsStep> m_steps;
	std::vector<Task> m_tasks;
	std::vector<Header> m_headers;
	std::vector<const btCollisionObject*> m_active;
	btScalar m_dt = 0;
	int m_iterations = 0;
	bool m_running = false;
	void clear();
	void begin(btDiscreteDynamicsWorld&, btScalar dt);
	void addTree(btMultiBody&, const btPhysXArticulation&, int positions, int velocities);
	void connect(const btCollisionObject*, const btCollisionObject*);
	int node(const btCollisionObject*) const;
	int root(int index);
	void plan(int positions, int velocities, btScalar maxLinear = -1, btScalar maxAngular = -1);
	void defer(btRigidBody&, const btVector3&, const btVector3&);
	void applyForces(btAlignedObjectArray<btSolverBody>&, int iteration);
	void finish(btDiscreteDynamicsWorld&, bool success);
	void remove(const btCollisionObject*);
	btPhysXTgsStep step(const btCollisionObject*, const btCollisionObject*, const btPhysXTgsStep&) const;
	btPhysXTgsStep treeStep(const btMultiBody&, const btPhysXTgsStep&) const;
	void task(const btCollisionObject*, const btCollisionObject*, int index, bool contact);
	void partition();
	void includeJoint(const btPhysXConstraintResidual&, const btPhysXTgsStep&);
public:
	bool enabled() const { return m_options.m_enabled; }
	const btPhysXCpuSceneSettings& settings() const { return m_options; }
	const btPhysXCpuSceneStatistics& statistics() const { return m_stats; }
	const std::vector<const btCollisionObject*>& activeActors() const { return m_active; }
	bool getBodyInfo(const btCollisionObject&, btPhysXCpuBodyInfo&) const;
};

#endif
