/* World routing for rigid TGS contacts. Bullet zlib license. */
#ifndef BT_PHYSX_CONTACT_ROUTING_H
#define BT_PHYSX_CONTACT_ROUTING_H

#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"
#include "btPhysXContactScene.h"
#include "LinearMath/btHashMap.h"

class btCollisionObject;
class btCollisionShape;
class btDiscreteDynamicsWorld;
class btPersistentManifold;
class btPhysXArticulationConstraintSolver;
class btPhysXArticulationDynamicsWorld;
class btPhysXTgsBulletSolver;
class btPhysXTgsDynamicsWorld;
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
		bool m_used, m_advanced;
		Body() : m_object(0), m_dynamicBody(0), m_solverIndex(-1), m_tree(0), m_link(-1), m_used(false), m_advanced(false) {}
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

	btDiscreteDynamicsWorld& m_world;
	btPhysXArticulationDynamicsWorld* m_articulationWorld;
	btConstraintSolverBackend m_defaultBackend;
	btAlignedObjectArray<Choice> m_choices;
	btAlignedObjectArray<Body> m_bodies;
	btAlignedObjectArray<int> m_bodyIndices;
	btAlignedObjectArray<Block> m_blocks;
	btHashMap<btHashPtr, PatchHistory> m_patchHistory;
	btConstraintStatus m_status;
	btPhysXTgsStep m_step;
	uint64_t m_serial, m_nextManifoldId;
	int m_normalRows, m_frictionRows, m_torsionalRows, m_manifoldCount;
	bool m_defaultPatchFriction, m_completed, m_solveFailed;
	Scene* m_scene;

	explicit btPhysXContactRouting(btDiscreteDynamicsWorld& world, btPhysXArticulationDynamicsWorld* articulationWorld = 0);
	~btPhysXContactRouting();
	btPhysXContactRouting(const btPhysXContactRouting&) = delete;
	btPhysXContactRouting& operator=(const btPhysXContactRouting&) = delete;

	int findChoice(const btCollisionObject* a, const btCollisionObject* b) const;
	bool contains(const btCollisionObject& object) const;
	void removeObject(const btCollisionObject* object);
	void removeSceneObject(const btCollisionObject* object);
	void performCollisionDetection();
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
	void solveIteration(btAlignedObjectArray<btSolverBody>& solverBodies);
	void advance(btAlignedObjectArray<btSolverBody>& solverBodies);
	void finish();
	const Block* findCompletedPatchBlock(const btPersistentManifold& manifold) const;
	bool advanced(const btRigidBody* body) const;
	bool collectUnadvanced(const btAlignedObjectArray<btRigidBody*>& bodies,
		btAlignedObjectArray<btRigidBody*>& out) const;

public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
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
	void setSceneCallbacks(btPhysXContactSceneCallbacks* callbacks);
	// Call after modifying cooked vertex data, compound topology, or a link shape.
	void invalidateSceneGeometry(btCollisionObject& object);
	const btAlignedObjectArray<btPhysXContactSceneEvent>& getSceneEvents() const;
	int getSceneFallbackPairCount() const;
	const btPhysXContactFrame* getSceneContactFrame(const btPersistentManifold& manifold) const;
	const btAlignedObjectArray<btPhysXContactNormalImpulse>* getNormalImpulses(const btPersistentManifold& manifold) const;

	// Status covers stepSimulation; counts describe its most recent substep.
	const btConstraintStatus& getStatus() const { return m_status; }
	int getPreparedManifoldCount() const { return m_manifoldCount; }
	int getPreparedNormalRowCount() const { return m_normalRows; }
	// Total includes both tangential and torsional rows.
	int getPreparedFrictionRowCount() const { return m_frictionRows; }
	int getPreparedTorsionalRowCount() const { return m_torsionalRows; }
	// Per-anchor feedback for a PATCH manifold until the next substep.
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>* getFrictionImpulses(const btPersistentManifold& manifold) const;
	// Per-patch torsional feedback in manifold body order, until the next substep.
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* getTorsionalImpulses(const btPersistentManifold& manifold) const;
};

#endif
