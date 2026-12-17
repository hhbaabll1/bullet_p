/* World routing for rigid TGS contacts. Bullet zlib license. */
#ifndef BT_PHYSX_CONTACT_ROUTING_H
#define BT_PHYSX_CONTACT_ROUTING_H

#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"
#include "btPhysXContactScene.h"
#include "btPhysXCpuScene.h"
#include <functional>
#include "LinearMath/btHashMap.h"

class btCollisionObject;
class btCollisionShape;
class btDiscreteDynamicsWorld;
class btPersistentManifold;
class btPhysXArticulationConstraintSolver;
class btPhysXArticulationDynamicsWorld;
class btPhysXTgsBulletSolver;
class btPhysXTgsDynamicsWorld;
class btPhysXConstraintLifecycle;
class btRigidBody;
struct btSolverBody;

struct btPhysXContactPairSettings
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	// The world fills shape identity and body type. The remaining fields follow
	// the order of the two objects passed to setPairBackend.
	btPhysXContactEndpoint m_endpoints[2];
	btPhysXContactSolverParameters m_parameters;
	btPhysXContactMaterial m_material;
	btVector3 m_targetVelocity;  // World velocity of endpoint 0 relative to 1.
	bool m_overrideMaterial;    // Set for a PhysX compliant material. Otherwise use the Bullet manifold material.
	bool m_enablePatchFriction;
	bool m_disableStrongFriction, m_hasTargetVelocity;

	btPhysXContactPairSettings() : m_targetVelocity(0, 0, 0), m_overrideMaterial(false), m_enablePatchFriction(false),
		m_disableStrongFriction(false), m_hasTargetVelocity(false) {}
};

// The world owns this object. Configure it between simulation substeps.
class btPhysXContactRouting
{
	friend class btPhysXArticulationConstraintSolver;
	friend class btPhysXArticulationDynamicsWorld;
	friend class btPhysXTgsBulletSolver;
	friend class btPhysXTgsDynamicsWorld;
	friend class btPhysXConstraintLifecycle;

	struct Choice
	{
		const btCollisionObject* m_objects[2];
		btConstraintSolverBackend m_backend;
		btPhysXContactPairSettings m_settings;
	};
	struct Body
	{
		const btCollisionObject* m_object;
		btRigidBody* m_dynamicBody;
		int m_solverIndex;
		btPhysXTgsRigidBody m_working;
		btPhysXArticulationTgs* m_tree;
		int m_link;
		bool m_used, m_advanced, m_seeded;
		Body() : m_object(0), m_dynamicBody(0), m_solverIndex(-1), m_tree(0), m_link(-1), m_used(false), m_advanced(false), m_seeded(false) {}
		btPhysXTgsContactBody endpoint() const { return m_tree ? btPhysXTgsContactBody(*m_tree, m_link) : btPhysXTgsContactBody(m_working); }
		btPhysXTgsRigidBody* rigid() { return m_tree ? 0 : &m_working; }
	};
	struct Block
	{
		btPersistentManifold* m_manifold;
		const btCollisionObject* m_objects[2];
		const btCollisionShape* m_shapes[2];
		int m_bodies[2];
		uint64_t m_manifoldId;
		btPhysXHardContactTgs m_solver;
		btPhysXContactFrame m_patchFrame;
		btPhysXContactPatchCache m_patchCache;
	};
	struct PatchHistory
	{
		const btCollisionShape* m_shapes[2];
		btPhysXContactPatchCache m_cache;
	};
	struct Scene;

	btPhysXCpuScene m_cpu;
	btDiscreteDynamicsWorld& m_world;
	btPhysXArticulationDynamicsWorld* m_articulationWorld;
	btConstraintSolverBackend m_defaultBackend;
	btAlignedObjectArray<Choice> m_choices;
	btAlignedObjectArray<Body> m_bodies;
	btAlignedObjectArray<int> m_bodyIndices;
	btAlignedObjectArray<Block> m_blocks;
	btHashMap<btHashPtr, PatchHistory> m_patchHistory;
	btHashMap<btHashPtr, btTransform> m_reportActorFrames;
	btHashMap<btHashPtr, int> m_dominanceGroups;
	uint32_t m_dominance[32];
	void contactDominance(const btCollisionObject& a, const btCollisionObject& b, int& first, int& second) const;
	btConstraintStatus m_status;
	btPhysXTgsStep m_step;
	uint64_t m_serial, m_nextManifoldId;
	int m_normalRows, m_frictionRows, m_torsionalRows, m_manifoldCount;
	bool m_defaultPatchFriction, m_completed, m_solveFailed;
	Scene* m_scene;
	bool m_reporting = false;
	bool sceneBusy() const;
	void resetSceneReports();
	void setReportActorFrame(const btRigidBody& body, const btTransform& actorToCom);

	explicit btPhysXContactRouting(btDiscreteDynamicsWorld& world, btPhysXArticulationDynamicsWorld* articulationWorld = 0);
	~btPhysXContactRouting();
	btPhysXContactRouting(const btPhysXContactRouting&) = delete;
	btPhysXContactRouting& operator=(const btPhysXContactRouting&) = delete;

	int findChoice(const btCollisionObject* a, const btCollisionObject* b) const;
	bool contains(const btCollisionObject& object) const;
	void removeObject(const btCollisionObject* object);
	void removeSceneObject(const btCollisionObject* object);
	void suspendActor(btRigidBody& body, btPhysXConstraintLifecycle& lifecycle);
	void performCollisionDetection();
	void beginSceneReports(int substep);
	btConstraintStatus solveSceneCcd(btScalar dt);
	void finishSceneReports(btConstraintStatus& stepStatus, btPhysXConstraintLifecycle& lifecycle);
	btConstraintStatus validateShapeSettings(btCollisionObject& object, const btPhysXContactSceneShapeSettings& settings) const;
	void sceneVelocity(const btCollisionObject& object, btVector3& linear, btVector3& angular) const;
	void beginStep();
	bool hasRequests() const;
	bool hasRequestedManifold() const;
	bool requestsTgs(const btPersistentManifold& manifold, int choice) const;
	bool supportedEndpoint(const btCollisionObject& object, bool continuous) const;
	bool supportedManifold(const btPersistentManifold& manifold) const;
	void setEndpoint(btPhysXContactEndpoint& endpoint, const btCollisionObject& object, uint64_t shapeId) const;
	btConstraintStatus buildManifoldFrame(const btPersistentManifold& manifold, const btPhysXContactPairSettings& settings,
		bool reversed, uint64_t serial, uint64_t shapeId, btPhysXContactFrame& frame) const;
	bool usesScenePatchFriction(const btPersistentManifold& manifold) const;
	int bindBody(const btCollisionObject& object, const btPhysXContactEndpoint& endpoint,
		const btAlignedObjectArray<btSolverBody>& solverBodies, btConstraintStatus& status);
	void prepareManifolds(btPersistentManifold** manifolds, int count,
		const btAlignedObjectArray<btSolverBody>& solverBodies, const btPhysXTgsStep& step,
		btAlignedObjectArray<btPersistentManifold*>& bulletManifolds);
	void seedSolverVelocities(btAlignedObjectArray<btSolverBody>& solverBodies);
	btConstraintStatus importSolverVelocities(const btAlignedObjectArray<btSolverBody>& solverBodies);
	void publishSolverVelocities(btAlignedObjectArray<btSolverBody>& solverBodies) const;
	void solveIteration(btAlignedObjectArray<btSolverBody>& solverBodies);
	void advance(btAlignedObjectArray<btSolverBody>& solverBodies, int iteration = -1);
	btConstraintStatus runCpuIteration(btAlignedObjectArray<btSolverBody>&, int iteration,
		const std::function<btConstraintStatus(int,const btPhysXTgsStep&)>& solveJoint,
		const std::function<btConstraintStatus()>& internal);
	void finish();
	const Block* findCompletedPatchBlock(const btPersistentManifold& manifold) const;
	bool advanced(const btRigidBody* body) const;
	bool collectUnadvanced(const btAlignedObjectArray<btRigidBody*>& bodies,
		btAlignedObjectArray<btRigidBody*>& out) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	// Per-actor contact response for TGS only. Groups default to 0 and
	// are cleared on removal. A missing actor reads as -1. Lower groups
	// dominate higher groups by default. A zero suppresses that side's response.
	btConstraintStatus setDominanceGroup(btCollisionObject& object, int group);
	int getDominanceGroup(const btCollisionObject& object) const;
	btConstraintStatus setDominanceGroupPair(int a, int b, int first, int second);
	btConstraintStatus getDominanceGroupPair(int a, int b, int& first, int& second) const;
	btConstraintStatus setCpuSceneSettings(const btPhysXCpuSceneSettings&);
	const btPhysXCpuScene& getCpuScene() const { return m_cpu; }
	// The TGS default applies to eligible pairs. An explicit Bullet
	// override allows selected pairs to keep their native Bullet rows.
	btConstraintStatus setDefaultBackend(btConstraintSolverBackend backend, bool patchFriction = false);
	btConstraintStatus setPairBackend(btCollisionObject& a, btCollisionObject& b,
		btConstraintSolverBackend backend, const btPhysXContactPairSettings& settings = btPhysXContactPairSettings());
	void clearPairBackend(btCollisionObject& a, btCollisionObject& b);
	// Call after in-place shape edits at a step boundary.
	void invalidatePairPatches(const btCollisionObject& a, const btCollisionObject& b);
	btConstraintSolverBackend getDefaultBackend() const { return m_defaultBackend; }
	btConstraintSolverBackend getPairBackend(const btCollisionObject& a, const btCollisionObject& b) const;

	// Enable CPU PCM before stepping. Backend selection stays per object pair.
	// The callbacks, if set, must outlive registration and run on the caller's thread.
	btConstraintStatus setSceneContactGeneration(bool enabled,
		const btPhysXContactSceneParameters& parameters = btPhysXContactSceneParameters());
	bool isSceneContactGenerationEnabled() const { return m_scene != 0; }
	btConstraintStatus setSceneShapeSettings(btCollisionObject& object, const btPhysXContactSceneShapeSettings& settings);
	void clearSceneShapeSettings(btCollisionObject& object);
	// Full replacement for a single flattened leaf. Clearing restores the object defaults.
	btConstraintStatus setSceneShapeSettings(btCollisionObject& object, int leaf, const btPhysXContactSceneShapeSettings& settings);
	btConstraintStatus clearSceneShapeSettings(btCollisionObject& object, int leaf);
	btConstraintStatus getSceneShapeSettings(const btCollisionObject& object, int leaf, btPhysXContactSceneShapeSettings& out) const;
	btConstraintStatus setSceneFilter(btPhysXContactSceneFilter* filter);
	// Drop narrowphase and patch state after e.g. a kinematic teleport.
	// Preserve the shape ID, filter decision and contact pair lifetime.
	btConstraintStatus resetSceneContactCache(btCollisionObject& object, int leaf = -1);
	btConstraintStatus resetSceneFiltering(btCollisionObject& object, int leaf = -1);
	void setSceneCallbacks(btPhysXContactSceneCallbacks* callbacks);
	// Call after modifying cooked vertex data, compound topology, or a link shape.
	void invalidateSceneGeometry(btCollisionObject& object);
	const btAlignedObjectArray<btPhysXContactSceneEvent>& getSceneEvents() const;
	const btAlignedObjectArray<btPhysXContactReport>& getSceneContactReports() const;
	// As in PxScene, the size query returns the configured initial size.
	uint32_t getContactReportStreamBufferSize() const;
	btPhysXContactReportBufferStats getContactReportBufferStats() const;
	btConstraintStatus flushContactReportStream();
	int getSceneFallbackPairCount() const;
	btConstraintStatus setSceneCcdBodySettings(btCollisionObject& object, const btPhysXCcdBodySettings& settings);
	btPhysXCcdBodySettings getSceneCcdBodySettings(const btCollisionObject& object) const;
	const btAlignedObjectArray<btPhysXCcdContact>& getSceneCcdContacts() const;
	btPhysXNarrowPhaseStatistics getSceneNarrowPhaseStatistics() const;
	const btPhysXContactFrame* getSceneContactFrame(const btPersistentManifold& manifold) const;
	const btAlignedObjectArray<btPhysXContactNormalImpulse>* getNormalImpulses(const btPersistentManifold& manifold) const;

	// Status covers stepSimulation; counts describe its most recent substep.
	const btConstraintStatus& getStatus() const { return m_status; }
	int getPreparedManifoldCount() const { return m_manifoldCount; }
	int getPreparedNormalRowCount() const { return m_normalRows; }
	// Total includes both tangential and torsional rows.
	int getPreparedFrictionRowCount() const { return m_frictionRows; }
	int getPreparedTorsionalRowCount() const { return m_torsionalRows; }
	// Copy a completed scene pair's reusable PATCH history. Restore after
	// collision detection, before stepping a newly reconstructed scene with
	// the same ordered endpoints, shape IDs and revisions.
	btConstraintStatus saveScenePatchCache(const btPersistentManifold& manifold, btPhysXContactPatchCache& out) const;
	btConstraintStatus restoreScenePatchCache(const btPersistentManifold& manifold, const btPhysXContactPatchCache& cache);
	// Per-anchor feedback for a PATCH manifold until the next substep.
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>* getFrictionImpulses(const btPersistentManifold& manifold) const;
	// Per-patch torsional feedback in manifold body order, until the next substep.
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* getTorsionalImpulses(const btPersistentManifold& manifold) const;
};

#endif
