/* Scene input for PhysX CPU contacts. Bullet zlib license. */
#include "btPhysXContactRouting.h"
#include "btDiscreteDynamicsWorld.h"
#include "BulletCollision/BroadphaseCollision/btBroadphaseInterface.h"
#include "BulletCollision/BroadphaseCollision/btDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/PhysXGeometry/btPhysXSceneGeometry.h"
#include <algorithm>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace
{
typedef std::pair<int, int> ObjectPair;

ObjectPair objectPair(const btBroadphasePair& pair)
{
	const int a = pair.m_pProxy0->m_uniqueId, b = pair.m_pProxy1->m_uniqueId;
	return a < b ? ObjectPair(a, b) : ObjectPair(b, a);
}

struct Leaf
{
	btPhysXContactSceneShape m_ref;
	btTransform m_localPose;
	btVector3 m_scaling;
	btScalar m_margin;
	btScalar m_inflation;
	btPhysXSceneGeometry m_geometry;
	bool m_built;

	Leaf(const btCollisionObject& object, const btCollisionShape& shape, const btTransform& local)
		: m_ref{&object, &shape, 0, 0}, m_localPose(local), m_scaling(shape.getLocalScaling()),
		  m_margin(shape.getMargin()), m_inflation(0), m_built(false) {}

	bool sameGeometry(const Leaf& other) const
	{
		return m_ref.m_shape == other.m_ref.m_shape && m_scaling == other.m_scaling && m_margin == other.m_margin;
	}
};

void gatherLeaves(const btCollisionObject& object, const btCollisionShape& shape, const btTransform& local,
	std::vector<Leaf>& leaves)
{
	if (shape.isCompound())
	{
		const btCompoundShape& compound = static_cast<const btCompoundShape&>(shape);
		for (int i = 0; i < compound.getNumChildShapes(); ++i)
			gatherLeaves(object, *compound.getChildShape(i), local * compound.getChildTransform(i), leaves);
	}
	else if (shape.getShapeType() != EMPTY_SHAPE_PROXYTYPE)
		leaves.emplace_back(object, shape, local);
}

btConstraintStatus invalid(const char* message)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message);
}

bool nativePositive(btScalar value)
{
	return btConstraintScalarFinite(value) && value > 0 && value <= FLT_MAX && float(value) > 0;
}
}

struct btPhysXContactRouting::Scene
{
	struct ShapeObject
	{
		btPhysXContactSceneShapeSettings m_settings;
		std::vector<Leaf> m_leaves;
		bool m_authored = false;
		uint64_t m_refresh = 0;
	};

	struct Pair
	{
		btPhysXContactSceneShape m_shapes[2] = {};
		btPhysXSceneGeometryCache m_pcm;
		btPhysXContactFrame m_frame;
		btPersistentManifold* m_manifold = 0;
		unsigned int m_flags = 0;
		uint64_t m_pass = 0;
		bool m_touch = false, m_trigger = false, m_patch = false, m_frameValid = false;
	};

	typedef std::tuple<int, int, int, int> Key;
	btPhysXContactRouting& m_routing;
	btPhysXContactSceneParameters m_parameters;
	btPhysXContactSceneCallbacks* m_callbacks;
	std::map<const btCollisionObject*, ShapeObject> m_objects;
	std::map<Key, Pair> m_pairs;
	std::map<const btPersistentManifold*, Pair*> m_frames;
	std::set<ObjectPair> m_owned;
	btAlignedObjectArray<btPhysXContactSceneEvent> m_events;
	uint64_t m_pass, m_nextShape;
	int m_fallbacks;

	Scene(btPhysXContactRouting& routing, const btPhysXContactSceneParameters& parameters)
		: m_routing(routing), m_parameters(parameters), m_callbacks(0), m_pass(0), m_nextShape(0), m_fallbacks(0) {}
	~Scene()
	{
		resetPairs();
	}

	btDiscreteDynamicsWorld& world() const { return m_routing.m_world; }
	btDispatcher& dispatcher() const { return *world().getDispatcher(); }

	static bool skipPair(const btBroadphasePair& pair, const void* context)
	{
		const Scene& self = *static_cast<const Scene*>(context);
		return self.m_owned.find(objectPair(pair)) != self.m_owned.end();
	}

	void release(Pair& pair)
	{
		if (!pair.m_manifold) return;
		for (int i = 0; i < m_routing.m_blocks.size(); ++i)
			if (m_routing.m_blocks[i].m_manifold == pair.m_manifold)
				m_routing.m_blocks[i].m_manifold = 0;
		m_frames.erase(pair.m_manifold);
		dispatcher().releaseManifold(pair.m_manifold);
		pair.m_manifold = 0;
	}

	void resetPairs()
	{
		m_events.resize(0);
		for (auto& entry : m_pairs) release(entry.second);
		m_pairs.clear();
	}

	void forgetPairs(const btCollisionObject* object)
	{
		for (auto i = m_pairs.begin(); i != m_pairs.end();)
		{
			Pair& pair = i->second;
			if (pair.m_shapes[0].m_object == object || pair.m_shapes[1].m_object == object)
			{
				release(pair);
				i = m_pairs.erase(i);
			}
			else
				++i;
		}
		for (int i = m_events.size() - 1; i >= 0; --i)
			if (m_events[i].m_shapes[0].m_object == object || m_events[i].m_shapes[1].m_object == object)
				m_events.removeAtIndex(i);
	}

	const Pair* find(const btPersistentManifold& manifold) const
	{
		const auto i = m_frames.find(&manifold);
		return i == m_frames.end() ? 0 : i->second;
	}

	btPhysXContactSceneShapeSettings shapeSettings(const btCollisionObject& object) const
	{
		const auto entry = m_objects.find(&object);
		if (entry != m_objects.end() && entry->second.m_authored) return entry->second.m_settings;
		btPhysXContactSceneShapeSettings settings;
		settings.m_endpoint.m_contactOffset *= m_parameters.m_lengthScale;
		settings.m_material.m_values.m_staticFriction = settings.m_material.m_values.m_dynamicFriction =
			btMax(btScalar(0), object.getFriction());
		settings.m_material.m_values.m_restitution = btClamped(object.getRestitution(), btScalar(0), btScalar(1));
		return settings;
	}

	void expandBounds()
	{
		btBroadphaseInterface& broadphase = *world().getBroadphase();
		for (int i = 0; i < world().getNumCollisionObjects(); ++i)
		{
			btCollisionObject& object = *world().getCollisionObjectArray()[i];
			btBroadphaseProxy* proxy = object.getBroadphaseHandle();
			if (!proxy || object.getActivationState() == DISABLE_SIMULATION) continue;
			const btCollisionShape& shape = *object.getCollisionShape();
			if (!shape.isCompound() && !btPhysXSceneGeometry::supports(shape)) continue;
			const btPhysXContactSceneShapeSettings settings = shapeSettings(object);
			btScalar inflation = 0;
			if (settings.m_speculativeCcd)
				for (const Leaf& leaf : shapes(object)) inflation = btMax(inflation, leaf.m_inflation);
			const btScalar offset = settings.m_endpoint.m_contactOffset + inflation;
			const btVector3 pad(offset, offset, offset);
			btVector3 lo, hi, oldLo, oldHi;
			shape.getAabb(object.getWorldTransform(), lo, hi);
			lo -= pad;
			hi += pad;
			broadphase.getAabb(proxy, oldLo, oldHi);
			lo.setMin(oldLo);
			hi.setMax(oldHi);
			if (lo != oldLo || hi != oldHi)
				broadphase.setAabb(proxy, lo, hi, &dispatcher());
		}
	}

	const std::vector<Leaf>& shapes(const btCollisionObject& object)
	{
		ShapeObject& entry = m_objects[&object];
		if (entry.m_refresh == m_pass) return entry.m_leaves;
		entry.m_refresh = m_pass;
		std::vector<Leaf> next;
		gatherLeaves(object, *object.getCollisionShape(), btTransform::getIdentity(), next);
		bool topologyChanged = next.size() != entry.m_leaves.size();
		for (size_t i = 0; !topologyChanged && i < next.size(); ++i)
			topologyChanged = !next[i].sameGeometry(entry.m_leaves[i]);
		if (topologyChanged) forgetPairs(&object);
		for (size_t i = 0; i < next.size(); ++i)
		{
			Leaf& leaf = next[i];
			leaf.m_ref.m_leaf = int(i);
			if (topologyChanged)
			{
				if (++m_nextShape == 0) ++m_nextShape;
				leaf.m_ref.m_id = m_nextShape;
				leaf.m_built = leaf.m_geometry.build(*leaf.m_ref.m_shape);
			}
			else
			{
				const Leaf& previous = entry.m_leaves[i];
				leaf.m_ref.m_id = previous.m_ref.m_id;
				leaf.m_geometry = previous.m_geometry;
				leaf.m_built = previous.m_built;
			}
		}
		const auto settings = shapeSettings(object);
		const btScalar dt = world().getDispatchInfo().m_timeStep;
		const bool swept = world().getDispatchInfo().m_useContinuous && object.getCcdSquareMotionThreshold() != 0;
		if (settings.m_speculativeCcd && !settings.m_trigger && !object.isStaticObject() && object.isActive() && !swept && dt > 0)
		{
			btVector3 linear, angular;
			m_routing.sceneVelocity(object, linear, angular);
			for (Leaf& leaf : next)
				if (leaf.m_built)
				{
					// Sc::BodySim::updateContactDistance uses the world bounds extent norm.
					const btScalar radius = leaf.m_geometry.boundsRadius(object.getWorldTransform() * leaf.m_localPose);
					const btScalar inflation = (linear.length() + angular.length() * radius) * dt;
					if (btConstraintScalarFinite(inflation) && inflation <= FLT_MAX * btScalar(.25))
						leaf.m_inflation = inflation;
				}
		}
		entry.m_leaves.swap(next);
		return entry.m_leaves;
	}

	void event(const Pair& pair, btPhysXContactSceneEventType type, int points)
	{
		const btPhysXContactSceneEvent entry = {{pair.m_shapes[0], pair.m_shapes[1]},
			type, pair.m_trigger, points, pair.m_manifold, type != BT_PHYSX_SCENE_TOUCH_LOST && pair.m_frameValid ? &pair.m_frame : 0};
		m_events.push_back(entry);
	}

	bool setManifold(Pair& pair)
	{
		const btCollisionObject* a = pair.m_shapes[0].m_object;
		const btCollisionObject* b = pair.m_shapes[1].m_object;
		if (!pair.m_manifold)
		{
			pair.m_manifold = dispatcher().getNewManifold(a, b);
			if (!pair.m_manifold) return false;
			if (++m_routing.m_nextManifoldId == 0) ++m_routing.m_nextManifoldId;
			pair.m_manifold->setContactSolverCacheId(m_routing.m_nextManifoldId);
			m_frames.emplace(pair.m_manifold, &pair);
		}
		btPersistentManifold& manifold = *pair.m_manifold;
		const btPhysXContactPairInput& input = pair.m_frame.m_input;
		const int size = btMin(int(MANIFOLD_CACHE_SIZE), input.m_points.size());
		manifold.setNumContacts(size);
		for (int i = 0; i < size; ++i)
		{
			const btPhysXContactPoint& point = input.m_points[i];
			const btVector3 half = point.m_normal * (point.m_separation * btScalar(.5));
			const btVector3 worldA = point.m_position + half, worldB = point.m_position - half;
			btManifoldPoint marker(a->getWorldTransform().invXform(worldA), b->getWorldTransform().invXform(worldB),
				point.m_normal, point.m_separation);
			marker.m_positionWorldOnA = worldA;
			marker.m_positionWorldOnB = worldB;
			marker.m_combinedFriction = point.m_material.m_dynamicFriction;
			marker.m_combinedRestitution = point.m_material.m_restitution;
			marker.m_index0 = point.m_faceIndex[0] == UINT32_MAX ? -1 : int(point.m_faceIndex[0]);
			marker.m_index1 = point.m_faceIndex[1] == UINT32_MAX ? -1 : int(point.m_faceIndex[1]);
			manifold.getContactPoint(i) = marker;
		}
		return true;
	}

	btConstraintStatus makeFrame(Pair& pair, const Leaf& a, const Leaf& b,
		const btPhysXContactSceneShapeSettings (&settings)[2], const Choice* choice,
		unsigned int flags, bool canSolve, const btAlignedObjectArray<btPhysXSceneGeometryPoint>& raw)
	{
		const bool reversed = choice && choice->m_objects[0] != a.m_ref.m_object;
		const btPhysXContactPairSettings* pairSettings = choice ? &choice->m_settings : 0;
		btPhysXContactPairInput input;
		input.m_step = btMax(m_routing.m_serial, uint64_t(1));
		input.m_speculativeInflation = a.m_inflation + b.m_inflation;
		input.m_parameters = pairSettings ? pairSettings->m_parameters : m_parameters.m_solver;
		input.m_hasTargetVelocity = pairSettings && pairSettings->m_hasTargetVelocity;
		input.m_disableStrongFriction = pairSettings && pairSettings->m_disableStrongFriction;
		for (int i = 0; i < 2; ++i)
		{
			auto& endpoint = input.m_endpoints[i];
			endpoint = settings[i].m_endpoint;
			m_routing.setEndpoint(endpoint, *pair.m_shapes[i].m_object, pair.m_shapes[i].m_id);
			if (pairSettings)
			{
				const auto& local = pairSettings->m_endpoints[reversed ? 1 - i : i];
				endpoint.m_inverseMassScale *= local.m_inverseMassScale;
				endpoint.m_inverseInertiaScale *= local.m_inverseInertiaScale;
			}
		}
		for (int i = 0; i < raw.size(); ++i)
		{
			const btPhysXSceneGeometryPoint& source = raw[i];
			btPhysXContactPoint point;
			point.m_position = source.m_position;
			point.m_normal = source.m_normal;
			point.m_separation = source.m_separation;
			point.m_faceIndex[0] = uint32_t(source.m_face[0]);
			point.m_faceIndex[1] = uint32_t(source.m_face[1]);
			if (pairSettings) point.m_targetVelocity = reversed ? -pairSettings->m_targetVelocity : pairSettings->m_targetVelocity;
			if (pairSettings && pairSettings->m_overrideMaterial)
				point.m_material = pairSettings->m_material;
			else
			{
				btPhysXContactShapeMaterial material[2] = {settings[0].m_material, settings[1].m_material};
				if (m_callbacks)
					for (int slot = 0; slot < 2; ++slot)
						m_callbacks->sampleMaterial(pair.m_shapes[slot], source.m_part[slot], source.m_face[slot], material[slot]);
				const btConstraintStatus status = btCombinePhysXContactMaterials(material[0], material[1], point.m_material);
				if (!status.isOk()) return status;
			}
			input.m_points.push_back(point);
		}
		if (m_callbacks && (flags & BT_PHYSX_SCENE_MODIFY) && input.m_points.size())
		{
			btPhysXContactSceneEdit edit = {&input.m_points[0], input.m_points.size(),
				{input.m_endpoints[0].m_inverseMassScale, input.m_endpoints[1].m_inverseMassScale},
				{input.m_endpoints[0].m_inverseInertiaScale, input.m_endpoints[1].m_inverseInertiaScale}, input.m_hasTargetVelocity};
			m_callbacks->modifyContacts(a.m_ref, b.m_ref, edit);
			for (int i = 0; i < 2; ++i)
			{
				input.m_endpoints[i].m_inverseMassScale = edit.m_inverseMassScale[i];
				input.m_endpoints[i].m_inverseInertiaScale = edit.m_inverseInertiaScale[i];
			}
			input.m_hasTargetVelocity = edit.m_hasTargetVelocity;
			for (int i = 0; i < input.m_points.size(); ++i)
				for (int slot = 0; slot < 2; ++slot)
					input.m_points[i].m_faceIndex[slot] = uint32_t(raw[i].m_face[slot]);
		}
		const btConstraintStatus status = btBuildPhysXContactFrame(input, pair.m_frame);
		pair.m_frameValid = status.isOk();
		if (status.isOk() && canSolve && pair.m_frame.m_input.m_points.size())
		{
			pair.m_patch = pairSettings ? pairSettings->m_enablePatchFriction : m_routing.m_defaultPatchFriction;
			if (!setManifold(pair))
				return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "native contact island marker allocation failed");
		}
		else
			release(pair);
		return status;
	}

	void updateLeaf(const Key& key, const Leaf& a, const Leaf& b, const btPhysXContactSceneShapeSettings (&settings)[2],
		const Choice* choice, bool canSolve, bool trigger)
	{
		Pair& pair = m_pairs[key];
		pair.m_pass = m_pass;
		pair.m_shapes[0] = a.m_ref;
		pair.m_shapes[1] = b.m_ref;
		const unsigned int flags = m_callbacks ? m_callbacks->filterPair(a.m_ref, b.m_ref, trigger)
			: BT_PHYSX_SCENE_DETECT | (trigger ? 0 : BT_PHYSX_SCENE_SOLVE);
		const bool wasTouching = pair.m_touch;
		const bool wasTrigger = pair.m_trigger;
		pair.m_touch = false;
		pair.m_frameValid = false;
		btAlignedObjectArray<btPhysXSceneGeometryPoint> raw;
		if (flags & BT_PHYSX_SCENE_DETECT)
		{
			const btTransform poseA = a.m_ref.m_object->getWorldTransform() * a.m_localPose;
			const btTransform poseB = b.m_ref.m_object->getWorldTransform() * b.m_localPose;
			if (trigger)
			{
				pair.m_pcm.reset();
				pair.m_touch = a.m_geometry.overlap(b.m_geometry, poseA, poseB);
			}
			else
			{
				const btScalar distance = settings[0].m_endpoint.m_contactOffset + settings[1].m_endpoint.m_contactOffset +
					a.m_inflation + b.m_inflation;
				if (!btConstraintScalarFinite(distance) || distance > FLT_MAX)
				{
					release(pair);
					if (m_routing.m_status.isOk()) m_routing.m_status = invalid("native contact distance overflow");
					return;
				}
				a.m_geometry.generate(b.m_geometry, poseA, poseB, distance, m_parameters.m_lengthScale,
					m_parameters.m_meshContactMargin, pair.m_pcm, raw);
				pair.m_touch = raw.size() != 0;
				if (pair.m_touch)
				{
					const btConstraintStatus status = makeFrame(pair, a, b, settings, choice, flags,
						canSolve && (flags & BT_PHYSX_SCENE_SOLVE), raw);
					if (!status.isOk())
					{
						release(pair);
						if (m_routing.m_status.isOk()) m_routing.m_status = status;
					}
				}
			}
		}
		else
			pair.m_pcm.reset();
		if (trigger || !pair.m_touch) release(pair);
		if (wasTouching && (!pair.m_touch || wasTrigger != trigger) && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
		{
			btPhysXContactSceneEvent lost = {{pair.m_shapes[0], pair.m_shapes[1]},
				BT_PHYSX_SCENE_TOUCH_LOST, wasTrigger, 0, 0, 0};
			m_events.push_back(lost);
		}
		pair.m_trigger = trigger;
		if (pair.m_touch)
		{
			if ((!wasTouching || wasTrigger != trigger) && (flags & BT_PHYSX_SCENE_NOTIFY_FOUND))
				event(pair, BT_PHYSX_SCENE_TOUCH_FOUND, raw.size());
			else if (wasTouching && wasTrigger == trigger && !trigger && (flags & BT_PHYSX_SCENE_NOTIFY_PERSISTS))
				event(pair, BT_PHYSX_SCENE_TOUCH_PERSISTS, raw.size());
		}
		pair.m_flags = flags;
	}

	bool process(btBroadphasePair& broadphasePair)
	{
		const bool reverse = broadphasePair.m_pProxy0->m_uniqueId > broadphasePair.m_pProxy1->m_uniqueId;
		const btCollisionObject& a = *static_cast<const btCollisionObject*>((reverse ? broadphasePair.m_pProxy1 : broadphasePair.m_pProxy0)->m_clientObject);
		const btCollisionObject& b = *static_cast<const btCollisionObject*>((reverse ? broadphasePair.m_pProxy0 : broadphasePair.m_pProxy1)->m_clientObject);
		if (m_routing.getPairBackend(a, b) != BT_CONSTRAINT_BACKEND_PHYSX_TGS) return false;
		if (a.getActivationState() == DISABLE_SIMULATION || b.getActivationState() == DISABLE_SIMULATION ||
			!a.checkCollideWith(&b) || !b.checkCollideWith(&a)) return true;
		const btPhysXContactSceneShapeSettings settings[2] = {shapeSettings(a), shapeSettings(b)};
		const bool trigger = settings[0].m_trigger || settings[1].m_trigger;
		if (settings[0].m_trigger && settings[1].m_trigger) return true;
		const bool continuous = world().getDispatchInfo().m_useContinuous;
		const bool canSolve = dispatcher().needsResponse(&a, &b);
		if (!trigger && (!m_routing.supportedEndpoint(a, continuous) || !m_routing.supportedEndpoint(b, continuous)))
		{
			++m_fallbacks;
			return false;
		}
		const auto& aa = shapes(a);
		const auto& bb = shapes(b);
		for (const Leaf& x : aa)
			for (const Leaf& y : bb)
				if (!x.m_built || !y.m_built || !x.m_geometry.supportsPair(y.m_geometry))
				{
					if (trigger)
					{
						if (m_routing.m_status.isOk())
							m_routing.m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "unsupported native trigger geometry pair");
						return true;
					}
					++m_fallbacks;
					return false;
				}
		const ObjectPair ids = objectPair(broadphasePair);
		const int index = m_routing.findChoice(&a, &b);
		const Choice* choice = index < 0 ? 0 : &m_routing.m_choices[index];
		for (const Leaf& x : aa)
			for (const Leaf& y : bb)
				updateLeaf(Key(ids.first, ids.second, x.m_ref.m_leaf, y.m_ref.m_leaf), x, y, settings, choice, canSolve, trigger);
		return true;
	}

	void detect()
	{
		++m_pass;
		m_owned.clear();
		m_events.resize(0);
		m_fallbacks = 0;
		world().updateAabbs();
		expandBounds();
		world().computeOverlappingPairs();
		btOverlappingPairCache& cache = *world().getPairCache();
		std::vector<btBroadphasePair*> candidates;
		for (int i = 0; i < cache.getNumOverlappingPairs(); ++i)
		{
			btBroadphasePair& pair = cache.getOverlappingPairArray()[i];
			if (pair.m_pProxy0 && pair.m_pProxy1) candidates.push_back(&pair);
		}
		std::sort(candidates.begin(), candidates.end(), [](const btBroadphasePair* a, const btBroadphasePair* b) {
			return objectPair(*a) < objectPair(*b);
		});
		for (btBroadphasePair* pair : candidates)
		{
			const ObjectPair ids = objectPair(*pair);
			if (m_owned.find(ids) != m_owned.end() || process(*pair))
			{
				m_owned.insert(ids);
				cache.cleanOverlappingPair(*pair, &dispatcher());
			}
		}
		for (auto i = m_pairs.begin(); i != m_pairs.end();)
		{
			Pair& pair = i->second;
			if (pair.m_pass == m_pass)
			{
				++i;
				continue;
			}
			release(pair);
			if (pair.m_touch && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
				event(pair, BT_PHYSX_SCENE_TOUCH_LOST, 0);
			i = m_pairs.erase(i);
		}
		btDispatcherInfo info = world().getDispatchInfo();
		info.m_skipDiscretePair = skipPair;
		info.m_skipDiscretePairContext = this;
		dispatcher().dispatchAllCollisionPairs(&cache, info, &dispatcher());
		world().getDispatchInfo().m_timeOfImpact = info.m_timeOfImpact;
	}
};

btPhysXContactRouting::~btPhysXContactRouting() { delete m_scene; }

btConstraintStatus btPhysXContactRouting::setSceneContactGeneration(bool enabled, const btPhysXContactSceneParameters& parameters)
{
	if (!enabled)
	{
		if (!m_scene) return btConstraintStatus();
		delete m_scene;
		m_scene = 0;
		for (int i = 0; i < m_world.getNumCollisionObjects(); ++i)
			m_world.updateSingleAabb(m_world.getCollisionObjectArray()[i]);
		return btConstraintStatus();
	}
	if (!btPhysXSceneGeometry::available() || !m_world.getDispatcher()->supportsDiscretePairSkipping())
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "CPU scene generation requires native geometry and a supporting dispatcher");
	if (!nativePositive(parameters.m_lengthScale) || !nativePositive(parameters.m_meshContactMargin) ||
		btScalar(.04) * parameters.m_lengthScale > FLT_MAX)
		return invalid("invalid native geometry scale or mesh margin");
	btPhysXContactPairInput probe;
	probe.m_step = 1;
	probe.m_parameters = parameters.m_solver;
	probe.m_endpoints[0].m_shape.m_shapeId = 1;
	probe.m_endpoints[1].m_shape.m_shapeId = 2;
	btPhysXContactFrame frame;
	const btConstraintStatus status = btBuildPhysXContactFrame(probe, frame);
	if (!status.isOk()) return status;
	if (m_scene)
	{
		m_scene->m_parameters = parameters;
		for (auto& entry : m_scene->m_pairs) entry.second.m_pcm.reset();
	}
	else
		m_scene = new Scene(*this, parameters);
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::setSceneShapeSettings(btCollisionObject& object, const btPhysXContactSceneShapeSettings& settings)
{
	if (!m_scene || !contains(object)) return invalid("scene shape settings require an enabled world and registered object");
	btPhysXContactPairInput probe;
	probe.m_step = 1;
	probe.m_endpoints[0] = settings.m_endpoint;
	setEndpoint(probe.m_endpoints[0], object, 1);
	probe.m_endpoints[1].m_shape.m_shapeId = 2;
	btPhysXContactFrame frame;
	const btConstraintStatus status = btBuildPhysXContactFrame(probe, frame);
	if (!status.isOk()) return status;
	if (settings.m_endpoint.m_contactOffset > FLT_MAX * btScalar(.5))
		return invalid("scene contact offset exceeds native range");
	btPhysXContactMaterial material;
	const btConstraintStatus materialStatus = btCombinePhysXContactMaterials(settings.m_material, btPhysXContactShapeMaterial(), material);
	if (!materialStatus.isOk()) return materialStatus;
	auto& entry = m_scene->m_objects[&object];
	entry.m_settings = settings;
	entry.m_authored = true;
	m_world.updateSingleAabb(&object);
	object.activate();
	return btConstraintStatus();
}

void btPhysXContactRouting::clearSceneShapeSettings(btCollisionObject& object)
{
	if (!m_scene || !contains(object)) return;
	const auto entry = m_scene->m_objects.find(&object);
	if (entry != m_scene->m_objects.end()) entry->second.m_authored = false;
	m_world.updateSingleAabb(&object);
	object.activate();
}

void btPhysXContactRouting::setSceneCallbacks(btPhysXContactSceneCallbacks* callbacks)
{
	if (m_scene) m_scene->m_callbacks = callbacks;
}

void btPhysXContactRouting::invalidateSceneGeometry(btCollisionObject& object)
{
	if (!m_scene || !contains(object)) return;
	m_scene->forgetPairs(&object);
	const auto entry = m_scene->m_objects.find(&object);
	if (entry != m_scene->m_objects.end())
	{
		entry->second.m_leaves.clear();
		entry->second.m_refresh = 0;
	}
	m_world.updateSingleAabb(&object);
	object.activate();
}

void btPhysXContactRouting::removeSceneObject(const btCollisionObject* object)
{
	if (!m_scene) return;
	m_scene->forgetPairs(object);
	m_scene->m_objects.erase(object);
}

void btPhysXContactRouting::performCollisionDetection()
{
	if (m_scene && m_world.getDispatchInfo().m_dispatchFunc == btDispatcherInfo::DISPATCH_DISCRETE)
		m_scene->detect();
	else
	{
		if (m_scene) m_scene->resetPairs();
		m_world.btCollisionWorld::performDiscreteCollisionDetection();
	}
}

const btAlignedObjectArray<btPhysXContactSceneEvent>& btPhysXContactRouting::getSceneEvents() const
{
	static const btAlignedObjectArray<btPhysXContactSceneEvent> empty;
	return m_scene ? m_scene->m_events : empty;
}

int btPhysXContactRouting::getSceneFallbackPairCount() const { return m_scene ? m_scene->m_fallbacks : 0; }

const btPhysXContactFrame* btPhysXContactRouting::getSceneContactFrame(const btPersistentManifold& manifold) const
{
	const Scene::Pair* pair = m_scene ? m_scene->find(manifold) : 0;
	return pair ? &pair->m_frame : 0;
}

bool btPhysXContactRouting::usesScenePatchFriction(const btPersistentManifold& manifold) const
{
	const Scene::Pair* pair = m_scene ? m_scene->find(manifold) : 0;
	return pair && pair->m_patch;
}
