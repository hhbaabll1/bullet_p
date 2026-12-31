#include "attempt.hpp"
/* Scene input for PhysX CPU contacts. Bullet zlib license. */
#include "btPhysXContactRouting.h"
#include "btDiscreteDynamicsWorld.h"
#include "btRigidBody.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "BulletCollision/BroadphaseCollision/btBroadphaseInterface.h"
#include "BulletCollision/BroadphaseCollision/btDispatcher.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/PhysXGeometry/btPhysXSceneGeometry.h"
#include "LinearMath/btAabbUtil2.h"
#include "BulletDynamics/PhysXGeometry/btPhysXCpuBroadPhase.h"
#include <algorithm>
#include <map>
#include <set>
#include <tuple>
#include <vector>

bool btPhysXContactSceneShapeSettings::setMeshMaterials(const MeshMaterials& materials)
{
	if (materials.size() > UINT16_MAX) return false;
	btPhysXContactMaterial combined;
	for (int i=0; i<materials.size(); ++i)
		if (!btCombinePhysXContactMaterials(materials[i],btPhysXContactShapeMaterial(),combined).isOk()) return false;
	if (materials.size()) m_meshMaterials = std::make_shared<MeshMaterials>(materials);
	else m_meshMaterials.reset();
	return true;
}

bool btPhysXCustomContactBuffer::add(const btVector3& p, const btVector3& n, btScalar separation, int face)
{
	if (!m_valid || m_points.size() >= 256 || face < -1 || !btConstraintVectorFinite(p) ||
		!btConstraintVectorFinite(n) || !btConstraintScalarFinite(separation) ||
		btFabs(n.length2()-1) > btScalar(1e-4) || btFabs(separation)>FLT_MAX ||
		btFabs(p.x())>FLT_MAX || btFabs(p.y())>FLT_MAX || btFabs(p.z())>FLT_MAX)
	{
		m_valid = false;
		return false;
	}
	btPhysXSceneGeometryPoint point = {p,n,separation,{-1,-1},{-1,face}};
	m_points.push_back(point);
	return true;
}

// The out-of-line CCD proxy stores a Leaf pointer. Give both types
// compatible linkage while keeping helper functions local to this file.
namespace btPhysXContactSceneDetail
{
struct Leaf
{
	btPhysXContactSceneShape m_ref;
	btTransform m_localPose;
	btVector3 m_scaling;
	btScalar m_margin;
	btScalar m_inflation;
	btPhysXContactSceneShapeSettings m_settings;
	btVector3 m_min, m_max;
	btPhysXSceneGeometry m_geometry;
	bool m_built;
	bool m_poseChanged = false;

	Leaf(const btCollisionObject& object, const btCollisionShape& shape, const btTransform& local)
		: m_ref{&object, &shape, 0, 0, btPhysXSceneFilterData(), 0, btPhysXSceneGeometry::Empty}, m_localPose(local), m_scaling(shape.getLocalScaling()),
		  m_margin(shape.getMargin()), m_inflation(0), m_built(false) {}

	bool sameGeometry(const Leaf& other) const
	{
		return m_ref.m_shape == other.m_ref.m_shape && m_scaling == other.m_scaling && m_margin == other.m_margin;
	}
};
}

namespace
{
using btPhysXContactSceneDetail::Leaf;
typedef std::pair<int, int> ObjectPair;

ObjectPair objectPair(const btBroadphasePair& pair)
{
	const int a = pair.m_pProxy0->m_uniqueId, b = pair.m_pProxy1->m_uniqueId;
	return a < b ? ObjectPair(a, b) : ObjectPair(b, a);
}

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

const btCollisionShape* leafAt(const btCollisionObject& object, int index)
{
	if (index < 0 || !object.getCollisionShape()) return 0;
	std::vector<Leaf> leaves;
	gatherLeaves(object,*object.getCollisionShape(),btTransform::getIdentity(),leaves);
	return size_t(index) < leaves.size() ? leaves[index].m_ref.m_shape : 0;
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
	struct Override
	{
		const btCollisionShape* m_shape;
		btPhysXContactSceneShapeSettings m_settings;
	};
	struct ShapeObject
	{
		btPhysXCcdBodySettings m_ccd;
		uint64_t m_actorId = 0;
		btTransform m_actorToCom = btTransform::getIdentity();
		btPhysXContactSceneShapeSettings m_settings;
		std::vector<Leaf> m_leaves;
		std::map<int, Override> m_overrides;
		bool m_authored = false;
		uint64_t m_refresh = 0, m_samplePass = 0;
		btTransform m_lastPose = btTransform::getIdentity();
		btVector3 m_initialLinear, m_initialAngular;
	};

	struct Pair
	{
		btPhysXContactSceneShape m_shapes[2] = {};
		btPhysXSceneGeometryCache m_geometryCache;
		bool m_cacheReversed = false;
		btPhysXContactFrame m_frame;
		btPersistentManifold* m_manifold = 0;
		unsigned int m_flags = 0;
		uint64_t m_pass = 0, m_id = 0;
		unsigned int m_filter = 0, m_decision = 0;
		bool m_tracked = false, m_dirty = true;
		bool m_first = false, m_last = false, m_counted = false;
		bool m_touch = false, m_trigger = false, m_patch = false, m_frameValid = false;
	};

	typedef std::tuple<int, int, int, int> Key;
	btPhysXContactRouting& m_routing;
	btPhysXContactSceneParameters m_parameters;
	btPhysXContactSceneCallbacks* m_callbacks;
	btPhysXContactSceneFilter* m_filter = 0;
	std::map<uint64_t, Pair*> m_tracked;
	typedef std::pair<uintptr_t,uintptr_t> ActorKey;
	std::map<ActorKey,int> m_actorTouches;
	bool m_collectingTouches = false;
	std::set<ActorKey> m_discreteLost;
	uint64_t m_nextPair = 0;
	bool m_busy = false, m_simulating = false;
	btAlignedObjectArray<btPhysXContactSceneEvent> m_pending;
	std::map<const btCollisionObject*, ShapeObject> m_objects;
	std::map<Key, Pair> m_pairs;
	std::map<const btPersistentManifold*, Pair*> m_frames;
	std::set<ObjectPair> m_owned;
	std::unique_ptr<btPhysXCpuBroadPhaseState> m_cpuBroadPhase;
	std::set<Key> m_cpuPairs;
	btAlignedObjectArray<btPhysXContactSceneEvent> m_events;
	uint64_t m_pass, m_nextShape;
	int m_fallbacks;
	btPhysXNarrowPhaseStatistics m_statistics;
	btAlignedObjectArray<btPhysXCcdContact> m_ccdContacts;
	std::map<btPhysXArticulation*,btPhysXArticulationState> m_ccdStart;
	struct Sweep;
	void solveCcd(btScalar dt);

	Scene(btPhysXContactRouting& routing, const btPhysXContactSceneParameters& parameters)
		: m_routing(routing), m_parameters(parameters), m_callbacks(0), m_pass(0), m_nextShape(0), m_fallbacks(0) { resetBuffer(); }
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
		m_routing.m_patchHistory.remove(btHashPtr(pair.m_manifold));
		m_frames.erase(pair.m_manifold);
		dispatcher().releaseManifold(pair.m_manifold);
		pair.m_manifold = 0;
	}

	void resetPairs()
	{
		clearReports();
		for (auto& entry : m_pairs) release(entry.second);
		m_pairs.clear();
		m_tracked.clear();
		m_actorTouches.clear();
		m_estimates.clear();
	}

	static int slot(const btPhysXContactSceneShape* shapes, const btCollisionObject* object, int leaf)
	{
		for (int i = 0; i < 2; ++i)
			if (shapes[i].m_object == object && (leaf < 0 || shapes[i].m_leaf == leaf)) return i;
		return -1;
	}

	static void markRemoved(btPhysXContactSceneEvent& report, int side, bool actor)
	{
		report.m_removedShapeMask |= 1u << side;
		report.m_shapes[side].m_shape = 0;
		if (actor)
		{
			report.m_removedActorMask |= 1u << side;
			report.m_shapes[side].m_object = 0;
		}
	}

	// ScShapeInteraction::CONTACT_REPORT_EVENTS excludes the CCD bit.
	static bool reportsTouch(unsigned int flags)
	{
		return (flags & (BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST)) != 0;
	}

	static ActorKey actorKey(const btPhysXContactSceneShape* shapes)
	{
		return ActorKey(reinterpret_cast<uintptr_t>(shapes[0].m_object),reinterpret_cast<uintptr_t>(shapes[1].m_object));
	}

	void changeTouchCount(Pair& pair, bool touching)
	{
		if (pair.m_counted==touching) return;
		pair.m_counted = touching;
		const auto key = actorKey(pair.m_shapes);
		if (touching)
			pair.m_first = ++m_actorTouches[key] == 1 && !m_discreteLost.count(key);
		else
		{
			const auto it = m_actorTouches.find(key);
			btAssert(it != m_actorTouches.end());
			if (it != m_actorTouches.end() && --it->second == 0)
			{
				pair.m_last = true;
				if (m_collectingTouches) m_discreteLost.insert(key);
				m_actorTouches.erase(it);
			}
		}
	}

	void untrack(Pair& pair, bool lost, bool removed = false)
	{
		if (!pair.m_tracked) return;
		m_tracked.erase(pair.m_id);
		pair.m_tracked = false;
		if (lost) m_filter->pairLost(pair.m_id, pair.m_shapes[0], pair.m_shapes[1], removed);
	}

	void forgetPairs(const btCollisionObject* object, int leaf, bool removed, bool actor)
	{
		// Step-boundary removals are reported by the next detection. Two
		// removals in the same interval must invalidate both borrowed slots.
		const bool wasBusy = m_busy;
		m_busy = true;
		clearViews();
		for (int i = 0; i < m_ccdContacts.size(); ++i)
		{
			auto& c = m_ccdContacts[i];
			const int side = slot(c.m_shapes,object,leaf);
			if (side < 0) continue;
			if (removed) c.m_shapes[side].m_shape = nullptr;
			if (actor) c.m_shapes[side].m_object = nullptr;
		}
		for (int i = 0; i < m_pending.size(); ++i)
		{
			const int side = slot(m_pending[i].m_shapes,object,leaf);
			if (side >= 0 && removed) markRemoved(m_pending[i],side,actor);
		}
		for (int i = m_events.size()-1; i >= 0; --i)
		{
			const int side = slot(m_events[i].m_shapes,object,leaf);
			if (side < 0) continue;
			if (m_events[i].m_type != BT_PHYSX_SCENE_TOUCH_LOST) m_events.removeAtIndex(i);
			else if (removed) markRemoved(m_events[i],side,actor);
		}
		for (auto i = m_pairs.begin(); i != m_pairs.end();)
		{
			Pair& pair = i->second;
			const int side = slot(pair.m_shapes,object,leaf);
			if (side < 0) { ++i; continue; }
			release(pair);
			if (pair.m_touch && !pair.m_trigger) changeTouchCount(pair,false);
			if (pair.m_touch && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
			{
				auto report = makeEvent(pair,BT_PHYSX_SCENE_TOUCH_LOST,0);
				if (removed) markRemoved(report,side,actor);
				if (wasBusy) appendReport(report);
				else m_pending.push_back(report);
			}
			if (removed) pair.m_shapes[side].m_shape = 0;
			if (actor) pair.m_shapes[side].m_object = 0;
			untrack(pair,true,removed);
			i = m_pairs.erase(i);
		}
		m_busy = wasBusy;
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

	btPhysXContactSceneShapeSettings settingsFor(const btCollisionObject& object, int leaf, const btCollisionShape* shape) const
	{
		auto it = m_objects.find(&object);
		if (it != m_objects.end())
		{
			auto item = it->second.m_overrides.find(leaf);
			if (item != it->second.m_overrides.end() && item->second.m_shape == shape) return item->second.m_settings;
		}
		return shapeSettings(object);
	}

	void resetCache(Pair& pair)
	{
		pair.m_geometryCache.reset();
		if (!pair.m_manifold) return;
		m_routing.m_patchHistory.remove(btHashPtr(pair.m_manifold));
		for (int i=0; i<m_routing.m_blocks.size(); ++i)
			if (m_routing.m_blocks[i].m_manifold == pair.m_manifold)
				m_routing.m_blocks[i].m_patchCache.invalidate();
	}

	void settingsChanged(btCollisionObject& object,int leaf)
	{
		ShapeObject& entry = m_objects[&object];
		for (const Leaf& old : entry.m_leaves)
		{
			const int index = old.m_ref.m_leaf;
			if (leaf >= 0 && index != leaf) continue;
			if (leaf < 0 && entry.m_overrides.count(index)) continue;
			const auto now = settingsFor(object,index,old.m_ref.m_shape);
			const auto& before = old.m_settings;
			if (!now.m_geometry.sameResource(before.m_geometry))
			{
				forgetPairs(&object,index,true,false);
				continue;
			}
			if (now.m_trigger != before.m_trigger || now.m_enabled != before.m_enabled)
			{
				forgetPairs(&object,index,false,false);
				continue;
			}
			for (auto& item : m_pairs)
			{
				Pair& pair = item.second;
				if (slot(pair.m_shapes,&object,index) < 0) continue;
				if (now.m_forceStaticKinematic != before.m_forceStaticKinematic ||
					now.m_forceKinematicKinematic != before.m_forceKinematicKinematic) pair.m_dirty = true;
				resetCache(pair);
			}
		}
		world().updateSingleAabb(&object);
		object.activate();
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
			if (!shape.isCompound() && !btPhysXSceneGeometry::supports(shape) && !m_objects.count(&object)) continue;
			btVector3 lo, hi, oldLo, oldHi;
			shape.getAabb(object.getWorldTransform(),lo,hi);
			// A native leaf can extend beyond its Bullet proxy in either direction.
			for (const Leaf& leaf : shapes(object))
				if (leaf.m_settings.m_enabled)
				{
					lo.setMin(leaf.m_min);
					hi.setMax(leaf.m_max);
				}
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
		// ScShapeSimBase resets the manager on an external pose edit. Integrated
		// motion is expected and is recorded separately at the end of the step.
		// Standalone performDiscreteCollisionDetection is also used as an
		// immediate-mode pose stream. Its caller controls cache resets.
		const bool moved = m_simulating && entry.m_refresh && !object.isKinematicObject() &&
			!(entry.m_lastPose == object.getWorldTransform());
		if (!entry.m_actorId) entry.m_actorId = ++m_nextActor;
		if (const auto* frame = m_routing.m_reportActorFrames.find(btHashPtr(&object))) entry.m_actorToCom = *frame;
		if (m_routing.m_articulationWorld)
		{
			int link;
			const btAlignedObjectArray<btScalar>* armature;
			auto* tree = m_routing.m_articulationWorld->ccdTree(object,link,armature);
			if (tree)
			{
				entry.m_actorToCom = tree->getLink(link)->m_comLocalPose;
			}
		}
		entry.m_lastPose = object.getWorldTransform();
		entry.m_refresh = m_pass;
		std::vector<Leaf> next;
		gatherLeaves(object, *object.getCollisionShape(), btTransform::getIdentity(), next);
		bool topologyChanged = next.size() != entry.m_leaves.size();
		for (size_t i = 0; !topologyChanged && i < next.size(); ++i)
			topologyChanged = !next[i].sameGeometry(entry.m_leaves[i]);
		if (topologyChanged)
		{
			forgetPairs(&object,-1,true,false);
			for (auto j = entry.m_overrides.begin(); j != entry.m_overrides.end();)
				if (size_t(j->first) >= next.size() || next[j->first].m_ref.m_shape != j->second.m_shape)
					j = entry.m_overrides.erase(j);
				else ++j;
		}
		for (size_t i = 0; i < next.size(); ++i)
		{
			Leaf& leaf = next[i];
			leaf.m_ref.m_leaf = int(i);
			leaf.m_settings = settingsFor(object,int(i),leaf.m_ref.m_shape);
			const auto& geometry = leaf.m_settings.m_geometry;
			if (topologyChanged || !geometry.sameResource(entry.m_leaves[i].m_settings.m_geometry))
			{
				if (++m_nextShape == 0) ++m_nextShape;
				leaf.m_ref.m_id = m_nextShape;
				if (geometry.empty()) leaf.m_built = leaf.m_geometry.build(*leaf.m_ref.m_shape);
				else
				{
					leaf.m_geometry = geometry;
					leaf.m_built = true;
				}
			}
			else
			{
				const Leaf& previous = entry.m_leaves[i];
				leaf.m_ref.m_id = previous.m_ref.m_id;
				leaf.m_geometry = previous.m_geometry;
				leaf.m_built = previous.m_built;
			}
			leaf.m_ref.m_geometryType = leaf.m_geometry.type();
			if (!geometry.empty()) leaf.m_localPose *= leaf.m_settings.m_geometryPose;
			leaf.m_poseChanged = moved || (!topologyChanged && !(leaf.m_localPose == entry.m_leaves[i].m_localPose));
		}
		const btScalar dt = world().getDispatchInfo().m_timeStep;
		const bool swept = world().getDispatchInfo().m_useContinuous && object.getCcdSquareMotionThreshold() != 0;
		btVector3 linear, angular;
		bool sampled = false;
		for (Leaf& leaf : next)
		{
			const auto& settings = leaf.m_settings;
			leaf.m_ref.m_filterData = settings.m_filterData;
			btPhysXContactEndpoint endpoint;
			m_routing.setEndpoint(endpoint,object,leaf.m_ref.m_id);
			leaf.m_ref.m_attributes = endpoint.m_type == BT_PHYSX_CONTACT_ARTICULATION ? BT_PHYSX_SCENE_LINK :
				(object.isStaticObject() && !object.isKinematicObject() ? BT_PHYSX_SCENE_STATIC : BT_PHYSX_SCENE_DYNAMIC);
			if (object.isKinematicObject()) leaf.m_ref.m_attributes |= BT_PHYSX_SCENE_KINEMATIC;
			if (leaf.m_geometry.type() == btPhysXSceneGeometry::Custom) leaf.m_ref.m_attributes |= BT_PHYSX_SCENE_CUSTOM;
			if (settings.m_trigger) leaf.m_ref.m_attributes |= BT_PHYSX_SCENE_TRIGGER;
			const btTransform pose = object.getWorldTransform() * leaf.m_localPose;
			if (settings.m_speculativeCcd && !settings.m_trigger && !object.isStaticObject() &&
				object.isActive() && !swept && dt > 0 && leaf.m_built)
			{
				if (!sampled) m_routing.sceneVelocity(object,linear,angular);
				sampled = true;
				const btScalar radius = leaf.m_geometry.boundsRadius(pose);
				const btScalar inflation = ((entry.m_ccd.m_enableCcd ? btScalar(0) : linear.length())+angular.length()*radius)*dt;
				if (btConstraintScalarFinite(inflation) && inflation <= FLT_MAX*btScalar(.25)) leaf.m_inflation = inflation;
			}
			// A Bullet plane has infinite extent on both sides. Use Gu's half-space
			// bound to avoid seeding a cached empty result outside the contact band.
			if (settings.m_geometry.empty() && leaf.m_geometry.type() != btPhysXSceneGeometry::Plane)
				leaf.m_ref.m_shape->getAabb(pose,leaf.m_min,leaf.m_max);
			else if (!leaf.m_geometry.bounds(pose,leaf.m_min,leaf.m_max))
			{
				error("invalid native geometry bounds");
				leaf.m_built = false;
				leaf.m_min.setZero();
				leaf.m_max.setZero();
			}
			const btScalar d = settings.m_endpoint.m_contactOffset + leaf.m_inflation;
			const btVector3 pad(d,d,d);
			leaf.m_min -= pad;
			leaf.m_max += pad;
		}
		entry.m_leaves.swap(next);
		return entry.m_leaves;
	}

	btPhysXContactSceneEvent makeEvent(const Pair& pair, btPhysXContactSceneEventType type, int points) const
	{
		btPhysXContactSceneEvent report = {};
		report.m_pairId = pair.m_id;
		report.m_substep = m_substep;
		report.m_pairFlags = pair.m_flags;
		report.m_eventFlags = type==BT_PHYSX_SCENE_TOUCH_FOUND ? BT_PHYSX_SCENE_NOTIFY_FOUND :
			(type==BT_PHYSX_SCENE_TOUCH_LOST ? BT_PHYSX_SCENE_NOTIFY_LOST :
			(type==BT_PHYSX_SCENE_TOUCH_PERSISTS ? BT_PHYSX_SCENE_NOTIFY_PERSISTS : BT_PHYSX_SCENE_NOTIFY_CCD));
		report.m_type = type;
		report.m_actorPairFirstTouch = type == BT_PHYSX_SCENE_TOUCH_FOUND && pair.m_first;
		report.m_actorPairLostTouch = type == BT_PHYSX_SCENE_TOUCH_LOST && pair.m_last;
		report.m_trigger = pair.m_trigger;
		report.m_detectedPoints = points;
		const bool live = type != BT_PHYSX_SCENE_TOUCH_LOST && !pair.m_trigger;
		report.m_manifold = live ? pair.m_manifold : 0;
		report.m_frame = live && pair.m_frameValid ? &pair.m_frame : 0;
		if (live) report.m_extraData = pair.m_flags & (BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_CONTACT_EVENT_POSE);
		for (int i = 0; i < 2; ++i)
		{
			report.m_shapes[i] = pair.m_shapes[i];
			auto actor = m_objects.find(pair.m_shapes[i].m_object);
			if (actor!=m_objects.end()) report.m_actorIds[i] = actor->second.m_actorId;
			report.m_eventPose[i].setIdentity();
			report.m_actorPose[i].setIdentity();
			report.m_preLinear[i].setZero();
			report.m_preAngular[i].setZero();
			report.m_postLinear[i].setZero();
			report.m_postAngular[i].setZero();
			if (report.m_extraData & BT_PHYSX_SCENE_CONTACT_EVENT_POSE)
			{
				report.m_eventPose[i] = pair.m_shapes[i].m_object->getWorldTransform();
				report.m_actorPose[i] = actor==m_objects.end() ? report.m_eventPose[i] :
					report.m_eventPose[i]*actor->second.m_actorToCom.inverse();
			}
			if (report.m_extraData & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY)
			{
				const btCollisionObject& object = *pair.m_shapes[i].m_object;
				if (actor != m_objects.end() && actor->second.m_samplePass == m_pass)
				{
					report.m_preLinear[i] = actor->second.m_initialLinear;
					report.m_preAngular[i] = actor->second.m_initialAngular;
				}
				else if (!object.isStaticObject() || object.isKinematicObject())
					m_routing.sceneVelocity(object,report.m_preLinear[i],report.m_preAngular[i]);
			}
		}
		return report;
	}

	// Keep the leaf stream as the compatibility view. The ordered report
	// stream has one header per actor pair and one extra sample per pass.
	int m_substep = -1;
	uint64_t m_nextActor = 0;
	bool m_postBeforeCcd = false;
	btAlignedObjectArray<btPhysXContactReportPoint> m_reportPoints;
	btAlignedObjectArray<btPhysXContactSceneEvent> m_triggers, m_stream;
	btAlignedObjectArray<btPhysXContactReport> m_reports;
	btAlignedObjectArray<int> m_extraIndices;

	// ScContactReportBuffer + ScContactStream. Charge the pinned Linux64
	// PxReal ABI, independent of Bullet precision. The typed arrays below
	// own the admitted data. Point/impulse payloads live outside this stream.
	using Actors=std::pair<uint64_t,uint64_t>;
	struct Estimate { uint32_t pairs=2, extra=0; };
	struct Allocation
	{
		Estimate reserved;
		uint32_t offset=0, count=0, extra=0;
		int pass=-1;
		bool invalid=false, incomplete=false;
	};
	std::map<Actors,Estimate> m_estimates;
	std::map<Actors,Allocation> m_allocations;
	btPhysXContactReportBufferStats m_buffer;

	void resetBuffer(bool flush=false)
	{
		const auto capacity=m_buffer.m_capacityBytes;
		m_buffer=btPhysXContactReportBufferStats();
		m_buffer.m_capacityBytes=flush || !capacity ? m_parameters.m_contactReportStreamBufferSize : capacity;
		m_allocations.clear();
	}

	static uint64_t align16(uint64_t n) { return (n+15u)&~uint64_t(15); }

	bool allocate(Allocation& a, uint32_t pairs, uint32_t extra, bool resize)
	{
		// Six 64-bit pointers and the fixed fields of PxContactPair.
		const uint64_t bytesPerPair=72;
		const uint64_t block=align16(extra);
		if (block>0xfff0u) return false;  // 12 bits of 16-byte blocks in ScContactStream.
		const uint64_t end=uint64_t(a.offset)+a.reserved.extra+bytesPerPair*a.reserved.pairs;
		const uint64_t offset=resize && end==m_buffer.m_usedBytes ? a.offset : align16(m_buffer.m_usedBytes);
		const uint64_t required=offset+block+bytesPerPair*pairs;
		if (required>UINT32_MAX) return false;
		if (m_parameters.m_disableContactReportBufferResize && required>m_buffer.m_capacityBytes) return false;
		while (required>m_buffer.m_capacityBytes)
		{
			m_buffer.m_capacityBytes=uint32_t(std::min<uint64_t>(UINT32_MAX,2ull*m_buffer.m_capacityBytes));
			++m_buffer.m_growthCount;
		}
		// Publish only a successful reservation. Failed extension leaves
		// the prior records readable and cannot overlap a later actor pair.
		m_buffer.m_usedBytes=uint32_t(required);
		a.offset=uint32_t(offset);
		a.reserved.pairs=pairs;
		a.reserved.extra=uint32_t(block);
		return true;
	}

	static uint32_t extraBytes(const btPhysXContactSceneEvent& e)
	{
		if (e.m_type==BT_PHYSX_SCENE_TOUCH_LOST) return 0;
		const unsigned f=e.m_pairFlags;
		const unsigned bytes=((f & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY)?52:0) +
			((f & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY)?52:0) +
			((f & BT_PHYSX_SCENE_CONTACT_EVENT_POSE)?60:0);
		return bytes ? 4+bytes : 0;  // PxContactPairIndex
	}

	void incomplete(Allocation& a)
	{
		if (!a.incomplete) ++m_buffer.m_incompleteActorPairs;
		a.incomplete=true;
	}

	void appendReport(btPhysXContactSceneEvent e)
	{
		if (e.m_trigger) { m_events.push_back(e); return; }
		const Actors key(e.m_actorIds[0],e.m_actorIds[1]);
		auto item=m_allocations.emplace(key,Allocation());
		auto& a=item.first->second;
		const uint32_t extra=extraBytes(e);
		if (item.second)
		{
			const auto hint=m_estimates.find(key);
			const Estimate estimate=hint==m_estimates.end() ? Estimate() : hint->second;
			const uint32_t needed=extra ? extra+4 : 0;  // ContactStreamHeader
			if (!allocate(a,estimate.pairs,extra ? std::max(estimate.extra,needed) : 0,false))
			{
				a.invalid=true;
				++m_buffer.m_invalidActorPairs;
			}
			else if (extra) { a.extra=needed; a.pass=e.m_contactPass; }
		}
		if (a.invalid) { ++m_buffer.m_droppedPairs; return; }
		if (extra && e.m_contactPass>a.pass)
		{
			const uint32_t needed=(a.extra ? a.extra : 4)+extra;
			if (needed<=a.reserved.extra || allocate(a,std::max(a.count+1,a.reserved.pairs),needed,true))
			{
				a.extra=needed;
				a.pass=e.m_contactPass;
			}
			else
			{
				// A CCD sample can fail while the pair itself still fits.
				incomplete(a);
				++m_buffer.m_droppedExtraData;
				e.m_extraDataDropped=true;
				e.m_extraData=0;
				for (int i=0;i<2;++i)
				{
					e.m_actorPose[i].setIdentity(); e.m_eventPose[i].setIdentity();
					e.m_preLinear[i].setZero(); e.m_postLinear[i].setZero();
					e.m_preAngular[i].setZero(); e.m_postAngular[i].setZero();
				}
			}
		}
		if (a.count==a.reserved.pairs && !allocate(a,a.count+(a.count>>1)+1,a.reserved.extra,true))
		{
			incomplete(a);
			++m_buffer.m_droppedPairs;
			return;
		}
		++a.count;
		m_events.push_back(e);
	}

	void updateEstimates()
	{
		// ScScene estimates the next allocation from delivered pair counts.
		// Keep history only for actor pairs which still share a contact.
		if (m_estimates.empty() && m_allocations.empty()) return;
		std::map<Actors,Estimate> next;
		for (const auto& entry : m_actorTouches)
		{
			const auto a=m_objects.find(reinterpret_cast<const btCollisionObject*>(entry.first.first));
			const auto b=m_objects.find(reinterpret_cast<const btCollisionObject*>(entry.first.second));
			if (a==m_objects.end() || b==m_objects.end()) continue;
			const Actors key(a->second.m_actorId,b->second.m_actorId);
			const auto item=m_allocations.find(key);
			if (item!=m_allocations.end() && !item->second.invalid)
			{
				auto& hint=next[key];
				hint.pairs=item->second.count;
				hint.extra=uint32_t(align16(item->second.extra));
			}
			else
			{
				auto prior=m_estimates.find(key);
				if (prior!=m_estimates.end()) next.insert(*prior);
			}
		}
		m_estimates.swap(next);
	}

	void clearViews()
	{
		m_reports.resize(0);
		m_stream.resize(0);
		m_extraIndices.resize(0);
		m_triggers.resize(0);
	}

	void clearReports()
	{
		clearViews();
		resetBuffer();
		m_events.resize(0);
		m_reportPoints.resize(0);
		m_ccdContacts.resize(0);
		m_postBeforeCcd = false;
	}

	void event(const Pair& pair, btPhysXContactSceneEventType type, int points)
	{
		appendReport(makeEvent(pair,type,points));
		if (!pair.m_trigger && type != BT_PHYSX_SCENE_TOUCH_LOST &&
			(pair.m_flags & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) && (pair.m_flags & BT_PHYSX_SCENE_DETECT_CCD))
			m_postBeforeCcd = true;
	}

	void collectPostSolverVelocities()
	{
		for (int i=0; i<m_events.size(); ++i)
		{
			auto& e = m_events[i];
			if (e.m_trigger || e.m_extraDataDropped || e.m_ccdContact>=0 || e.m_type==BT_PHYSX_SCENE_TOUCH_LOST ||
				!(e.m_pairFlags & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) ||
				(e.m_extraData & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY)) continue;
			for (int side=0; side<2; ++side)
				if (!(e.m_shapes[side].m_attributes & BT_PHYSX_SCENE_STATIC))
					m_routing.sceneVelocity(*e.m_shapes[side].m_object,e.m_postLinear[side],e.m_postAngular[side]);
			e.m_extraData |= BT_PHYSX_SCENE_POST_SOLVER_VELOCITY;
		}
	}

	void collectPoints()
	{
		// Copy before statusChange can destroy the island marker. Preserve the
		// full stream (also contacts beyond Bullet's four marker points).
		int total = 0;
		for (int i=0; i<m_events.size(); ++i)
		{
			auto& e = m_events[i];
			if (!(e.m_pairFlags & BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS)) continue;
			e.m_reportPointCount = e.m_ccdContact>=0 ? 1 : (e.m_frame ? e.m_frame->m_input.m_points.size() : 0);
			total += e.m_reportPointCount;
		}
		m_reportPoints.resize(total);
		int offset = 0;
		for (int i=0; i<m_events.size(); ++i)
		{
			auto& e = m_events[i];
			if (!e.m_reportPointCount) continue;
			e.m_reportPoints = &m_reportPoints[offset];
			const auto* impulses = e.m_manifold ? m_routing.getNormalImpulses(*e.m_manifold) : nullptr;
			const auto* ccd = e.m_ccdContact>=0 ? &m_ccdContacts[e.m_ccdContact] : nullptr;
			for (int j=0; j<e.m_reportPointCount; ++j)
			{
				const auto& point = ccd ? ccd->m_point : e.m_frame->m_input.m_points[j];
				auto& sample = m_reportPoints[offset++];
				sample.m_sourceIndex = ccd ? 0 : e.m_frame->m_sourceIndices[j];
				sample.m_position = point.m_position;
				sample.m_normal = point.m_normal;
				sample.m_separation = point.m_separation;
				sample.m_faceIndex[0] = point.m_faceIndex[0];
				sample.m_faceIndex[1] = point.m_faceIndex[1];
				btScalar impulse = ccd ? ccd->m_normalImpulse : 0;
				if (impulses)
					for (int k=0; k<impulses->size(); ++k)
						if ((*impulses)[k].m_sourceIndex == sample.m_sourceIndex)
						{
							impulse = (*impulses)[k].m_impulse;
							break;
						}
				sample.m_impulse = sample.m_normal * impulse;
			}
		}
	}

	void buildReports()
	{
		std::map<Actors,size_t> keys;
		std::vector<std::vector<int> > groups;
		for (int i=0; i<m_events.size(); ++i)
		{
			auto& e = m_events[i];
			e.m_substep = m_substep;
			if (e.m_trigger)
			{
				auto trigger = e;
				if (trigger.m_shapes[1].m_attributes & BT_PHYSX_SCENE_TRIGGER)
				{
					std::swap(trigger.m_shapes[0],trigger.m_shapes[1]);
					std::swap(trigger.m_actorIds[0],trigger.m_actorIds[1]);
					for (auto* mask : {&trigger.m_removedActorMask,&trigger.m_removedShapeMask})
						*mask = ((*mask&1u)<<1) | ((*mask&2u)>>1);
				}
				m_triggers.push_back(trigger);
				continue;
			}
			const Actors key(e.m_actorIds[0],e.m_actorIds[1]);
			const auto item = keys.emplace(key,groups.size());
			if (item.second) groups.emplace_back();
			groups[item.first->second].push_back(i);
		}
		m_stream.reserve(m_events.size());
		m_extraIndices.reserve(m_events.size());
		for (auto& group : groups)
		{
			// Preserve the original flat log, including deferred removal events.
			// Only reorder discrete gains vs losses within this actor header.
			const auto rank = [this](int index)
			{
				const auto& e = m_events[index];
				if (e.m_removedShapeMask) return 0;
				if (e.m_contactPass) return 3;
				return e.m_type==BT_PHYSX_SCENE_TOUCH_FOUND ? 1 : 2;
			};
			if (group.size()>1)
				std::stable_sort(group.begin(),group.end(),[&rank](int i,int j) { return rank(i)<rank(j); });
			const int start = m_stream.size(), firstExtra = m_extraIndices.size();
			int lastPass = -1;
			btPhysXContactReport header = {};
			header.m_substep = m_substep;
			for (const int index : group)
			{
				const auto& e = m_events[index];
				if (e.m_extraData && e.m_contactPass>lastPass)
				{
					m_extraIndices.push_back(m_stream.size()-start);
					lastPass = e.m_contactPass;
				}
				header.m_removedActorMask |= e.m_removedActorMask;
				m_stream.push_back(e);
				if (e.m_contactPass>0 && e.m_contactPass==m_parameters.m_ccdMaxPasses &&
					(e.m_extraData & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY))
				{
					// PxsCCDContext::updateCCDEnd clears body->mCCD before the
					// final postCCDPass reads getPreSolverVelocities(). Keep the
					// actual impact velocities in the original hit/leaf stream.
					auto& copy = m_stream[m_stream.size()-1];
					for (int i=0; i<2; ++i)
					{
						copy.m_preLinear[i].setZero();
						copy.m_preAngular[i].setZero();
					}
				}
			}
			header.m_pairs = &m_stream[start];
			const Actors key(header.m_pairs->m_actorIds[0],header.m_pairs->m_actorIds[1]);
			header.m_incomplete = m_allocations.at(key).incomplete;
			header.m_pairCount = m_stream.size()-start;
			for (int i=0; i<2; ++i)
				header.m_actors[i] = (header.m_removedActorMask & (1u<<i)) ? nullptr : header.m_pairs[0].m_shapes[i].m_object;
			header.m_extraDataCount = m_extraIndices.size()-firstExtra;
			if (header.m_extraDataCount) header.m_extraDataIndices = &m_extraIndices[firstExtra];
			m_reports.push_back(header);
		}
	}

	void prepareReports()
	{
		for (auto& item : m_objects)
			if (item.second.m_refresh==m_pass) item.second.m_lastPose = item.first->getWorldTransform();
		collectPostSolverVelocities();
		collectPoints();
		pollChanges();
		buildReports();
		updateEstimates();
	}

	void dispatchReports()
	{
		if (!m_callbacks) return;
		if (m_triggers.size()) m_callbacks->onTrigger(&m_triggers[0],m_triggers.size());
		for (int i=0; i<m_reports.size(); ++i) m_callbacks->onContact(m_reports[i]);
		if (m_events.size()) m_callbacks->onSceneEvents(&m_events[0],m_events.size());
	}

	void error(const char* reason)
	{
		if (m_routing.m_status.isOk()) m_routing.m_status = invalid(reason);
	}

	void decision(Pair& pair, unsigned int flags, unsigned int result)
	{
		if ((result & ~15u) || (flags & ~4095u) || ((result & 8u) && !(result & BT_PHYSX_FILTER_CALLBACK)))
		{
			error("invalid scene filter flags");
			result = BT_PHYSX_FILTER_SUPPRESS;
			flags = 0;
		}
		if (result & BT_PHYSX_FILTER_SUPPRESS) result &= ~BT_PHYSX_FILTER_KILL;
		const bool notify = (result & BT_PHYSX_FILTER_NOTIFY) == BT_PHYSX_FILTER_NOTIFY;
		if (notify && !pair.m_tracked)
		{
			m_tracked[pair.m_id] = &pair;
			pair.m_tracked = true;
		}
		if (result & BT_PHYSX_FILTER_KILL) untrack(pair,notify);
		else if (!notify) untrack(pair,false);
		pair.m_filter = result;
		pair.m_decision = flags;
		pair.m_dirty = false;
	}

	void pollChanges()
	{
		if (!m_filter) return;
		uint64_t id = 0;
		unsigned int flags = 0, result = 0;
		while (m_filter->statusChange(id,flags,result))
		{
			auto entry = m_tracked.find(id);
			if (entry == m_tracked.end())
			{
				error("statusChange requires a live tracked pair");
				break;
			}
			Pair& pair = *entry->second;
			decision(pair,flags,result);
			// ScScene::endSimulation polls after the current solve. A persist
			// report and a lost report can therefore share the same step.
			if (pair.m_filter & (BT_PHYSX_FILTER_SUPPRESS | BT_PHYSX_FILTER_KILL))
			{
				if (pair.m_touch && !pair.m_trigger) changeTouchCount(pair,false);
				if (pair.m_touch && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
					event(pair,BT_PHYSX_SCENE_TOUCH_LOST,0);
				pair.m_touch = false;
				pair.m_geometryCache.reset();
				for (int i = 0; i < m_events.size(); ++i)
					if (m_events[i].m_pairId == pair.m_id) m_events[i].m_manifold = 0;
				release(pair);
			}
		}
	}

	unsigned int filter(Pair& pair, const Leaf& a, const Leaf& b, bool trigger)
	{
		const bool changed = !(pair.m_shapes[0].m_filterData == a.m_ref.m_filterData) ||
			!(pair.m_shapes[1].m_filterData == b.m_ref.m_filterData) ||
			pair.m_shapes[0].m_attributes != a.m_ref.m_attributes || pair.m_shapes[1].m_attributes != b.m_ref.m_attributes;
		// Killed pairs are retained as tombstones until separation or resetFiltering.
		if (pair.m_filter & BT_PHYSX_FILTER_KILL) return 0;
		const bool fresh = !pair.m_id;
		if (fresh)
		{
			if (++m_nextPair == 0) ++m_nextPair;
			pair.m_id = m_nextPair;
		}
		if (changed || pair.m_dirty) untrack(pair,true);
		pair.m_shapes[0] = a.m_ref;
		pair.m_shapes[1] = b.m_ref;
		const auto& x = *a.m_ref.m_object;
		const auto& y = *b.m_ref.m_object;
		unsigned int flags = trigger ? BT_PHYSX_SCENE_TRIGGER_DEFAULT : (BT_PHYSX_SCENE_CONTACT_DEFAULT | (m_filter ? 0u : m_parameters.m_ccdPairFlags));
		if (fresh || changed || pair.m_dirty)
		{
			btPhysXScenePairFilteringMode mode = BT_PHYSX_PAIR_KEEP;
			const bool k0 = x.isKinematicObject(), k1 = y.isKinematicObject();
			if (!trigger && k0 && k1 && !a.m_settings.m_forceKinematicKinematic && !b.m_settings.m_forceKinematicKinematic)
				mode = m_parameters.m_kinematicKinematic;
			else if (!trigger && ((k0 && y.isStaticObject() && !k1) || (k1 && x.isStaticObject() && !k0)) &&
				!(k0 ? a.m_settings.m_forceStaticKinematic : b.m_settings.m_forceStaticKinematic))
				mode = m_parameters.m_staticKinematic;
			unsigned int result = BT_PHYSX_FILTER_DEFAULT;
			if (mode != BT_PHYSX_PAIR_KEEP)
				result = mode == BT_PHYSX_PAIR_KILL ? BT_PHYSX_FILTER_KILL : BT_PHYSX_FILTER_SUPPRESS;
			else if (m_filter)
			{
				result = m_filter->filterShader(a.m_ref,b.m_ref,flags);
				// ScFiltering creates initial trigger interactions with runCallbacks=false.
				if (fresh && trigger) result &= ~BT_PHYSX_FILTER_NOTIFY;
				else if (result & BT_PHYSX_FILTER_CALLBACK)
					result = m_filter->pairFound(pair.m_id,a.m_ref,b.m_ref,flags);
			}
			decision(pair,flags,result);
		}
		if (pair.m_filter & (BT_PHYSX_FILTER_SUPPRESS | BT_PHYSX_FILTER_KILL)) return 0;
		// Keep the overlap tracked even while a kinematic pair is inactive.
		if (!trigger && x.isStaticOrKinematicObject() && y.isStaticOrKinematicObject())
		{
			bool active = false;
			for (const auto* object : {&x,&y})
				if (object->isKinematicObject())
				{
					btVector3 linear, angular;
					m_routing.sceneVelocity(*object,linear,angular);
					const btRigidBody* kinematic = btRigidBody::upcast(object);
					btTransform target;
					active |= !linear.isZero() || !angular.isZero() || (kinematic && kinematic->getPhysXKinematicTarget(target));
				}
			if (!active && !pair.m_touch) return 0;
		}
		// Preserve the legacy stateless callback for existing applications.
		return !m_filter && m_callbacks ? m_callbacks->filterPair(a.m_ref,b.m_ref,trigger) : pair.m_decision;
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

	btConstraintStatus resolveMaterial(const Pair& pair, const Leaf& a, const Leaf& b,
		const btPhysXContactPairSettings* pairSettings, const int* part, const int* face, btPhysXContactPoint& point)
	{
		if (pairSettings && pairSettings->m_overrideMaterial)
			point.m_material = pairSettings->m_material;
		else
		{
			btPhysXContactShapeMaterial material[2] = {a.m_settings.m_material, b.m_settings.m_material};
			const Leaf* leaves[2] = {&a,&b};
			for (int slot=0; slot<2; ++slot)
			{
				const Leaf& leaf = *leaves[slot];
				const auto* table = leaf.m_settings.getMeshMaterials();
				if (!table) leaf.m_geometry.getHeightFieldMaterial(face[slot],material[slot]);
				else
				{
					// The single-material path ignores triangle indices (PxcGetMaterialMesh).
					const int index = table->size()>1 ? leaf.m_geometry.getTriangleMaterialIndex(face[slot]) : 0;
					material[slot] = (*table)[btMax(index,0)];
				}
			}
			if (m_callbacks)
				for (int slot = 0; slot < 2; ++slot)
					m_callbacks->sampleMaterial(pair.m_shapes[slot], part[slot], face[slot], material[slot]);
			const btConstraintStatus status = btCombinePhysXContactMaterials(material[0], material[1], point.m_material);
			if (!status.isOk()) return status;
		}
		return btConstraintStatus();
	}

	// PxcNpContactPrepShared groups co-normal contacts by the pair of
	// materials before contact modification. We own resolved material values.
	btConstraintStatus averagePoints(btPhysXContactPairInput& input)
	{
		auto& points=input.m_points;
		std::vector<std::vector<int> > patches;
		for (int i=0;i<points.size();++i)
		{
			const auto& pt=points[i];
			auto it=std::find_if(patches.begin(),patches.end(),[&](const std::vector<int>& group) {
				const auto& root=points[group.front()];
				const auto& x=pt.m_material;
				const auto& y=root.m_material;
				return pt.m_normal.dot(root.m_normal)>=btScalar(.999f) && x.m_flags==y.m_flags &&
					x.m_staticFriction==y.m_staticFriction && x.m_dynamicFriction==y.m_dynamicFriction &&
					x.m_restitution==y.m_restitution && x.m_damping==y.m_damping;
			});
			if (it==patches.end()) patches.push_back({i});
			else it->push_back(i);
		}
		btAlignedObjectArray<btPhysXContactPoint> result;
		for (const auto& group : patches)
		{
			if (group.size()>1)
			{
				auto avg=points[group.front()];
				avg.m_position.setZero();
				avg.m_separation=0;
				for (int i:group)
				{
					avg.m_position+=points[i].m_position;
					avg.m_separation+=points[i].m_separation;
				}
				avg.m_position/=btScalar(group.size());
				avg.m_separation/=btScalar(group.size());
				result.push_back(avg);
			}
			for (int i:group) result.push_back(points[i]);
		}
		if (result.size()>BT_PHYSX_CONTACT_MAX_POINTS) return invalid("average points exceed the contact frame capacity");
		points=result;
		return btConstraintStatus();
	}

	btConstraintStatus makeFrame(Pair& pair, const Leaf& a, const Leaf& b,
		const btPhysXContactSceneShapeSettings (&settings)[2], const Choice* choice,
		unsigned int flags, bool canSolve, const btAlignedObjectArray<btPhysXSceneGeometryPoint>& raw)
	{
		const bool reversed = choice && choice->m_objects[0] != a.m_ref.m_object;
		const btPhysXContactPairSettings* pairSettings = choice ? &choice->m_settings : 0;
		btPhysXContactPairInput input;
		input.m_step = btMax(m_routing.m_serial, uint64_t(1));
		if (m_parameters.m_enableCcd && (m_objects[a.m_ref.m_object].m_ccd.m_enableCcd ||
			m_objects[b.m_ref.m_object].m_ccd.m_enableCcd))
			input.m_maxCCDSeparation = m_parameters.m_ccdMaxSeparation;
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
			const auto status = resolveMaterial(pair,a,b,pairSettings,source.m_part,source.m_face,point);
			if (!status.isOk()) return status;
			input.m_points.push_back(point);
		}
		if (m_routing.m_cpu.enabled() && m_routing.m_cpu.settings().m_enableAveragePoint && input.m_points.size()>1)
		{
			const auto status=averagePoints(input);
			if (!status.isOk()) return status;
		}
		if (m_callbacks && (flags & BT_PHYSX_SCENE_MODIFY) && input.m_points.size())
		{
			std::vector<uint32_t> faces;
			for (int i=0; i<input.m_points.size(); ++i)
				for (int slot=0; slot<2; ++slot) faces.push_back(input.m_points[i].m_faceIndex[slot]);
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
					input.m_points[i].m_faceIndex[slot] = faces[i*2+slot];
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

	// ScNPhaseCore::shouldSwapBodies puts a dynamic actor before a static one.
	// PxGenerateContacts sorts different geometry types itself, but for equal
	// types (notably SDF vs mesh) the order affects contact reduction.
	bool reverseGeometry(const Leaf& a, const Leaf& b) const
	{
		if (a.m_ref.m_geometryType != b.m_ref.m_geometryType ||
			(m_parameters.m_narrowPhase.m_enablePcm && a.m_settings.m_geometry.empty() && b.m_settings.m_geometry.empty())) return false;
		const auto& x = *a.m_ref.m_object;
		const auto& y = *b.m_ref.m_object;
		const bool linkA = (a.m_ref.m_attributes & BT_PHYSX_SCENE_LINK) != 0;
		const bool linkB = (b.m_ref.m_attributes & BT_PHYSX_SCENE_LINK) != 0;
		if (x.isStaticObject() && !x.isKinematicObject()) return true;
		if (y.isStaticObject() && !y.isKinematicObject()) return false;
		if (linkA != linkB) return linkB;
		if (x.isKinematicObject()) return true;
		if (y.isKinematicObject()) return false;
		// Bullet proxy IDs give a stable order in the absence of PxActor IDs.
		return x.getBroadphaseHandle()->m_uniqueId < y.getBroadphaseHandle()->m_uniqueId;
	}

	void updateLeaf(const Key& key, const Leaf& a, const Leaf& b, const btPhysXContactSceneShapeSettings (&settings)[2],
		const Choice* choice, bool canSolve, bool trigger)
	{
		Pair& pair = m_pairs[key];
		if (a.m_poseChanged || b.m_poseChanged) resetCache(pair);
		pair.m_pass = m_pass;
		const unsigned int flags = filter(pair,a,b,trigger);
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
				pair.m_geometryCache.reset();
				pair.m_touch = settings[0].m_trigger ? a.m_geometry.overlap(b.m_geometry, poseA, poseB) :
					b.m_geometry.overlap(a.m_geometry, poseB, poseA);
			}
			else
			{
				const btScalar distance = settings[0].m_endpoint.m_contactOffset + settings[1].m_endpoint.m_contactOffset +
					a.m_inflation + b.m_inflation;
				if (!btConstraintScalarFinite(distance) || distance > FLT_MAX)
					error("native contact distance overflow");
				else
				{
					const bool reverse = reverseGeometry(a,b);
					if (reverse != pair.m_cacheReversed) pair.m_geometryCache.reset();
					pair.m_cacheReversed = reverse;
					const auto& first = reverse ? b.m_geometry : a.m_geometry;
					const auto& second = reverse ? a.m_geometry : b.m_geometry;
					if (!first.generate(second, reverse ? poseB : poseA, reverse ? poseA : poseB, distance,
						m_parameters.m_lengthScale, m_parameters.m_meshContactMargin, pair.m_geometryCache, raw, m_parameters.m_narrowPhase))
						error("invalid native contact generation or custom contact buffer");
					else
					{
						const auto result = pair.m_geometryCache.lastResult();
						if (result == btPhysXSceneGeometryCache::Pcm) ++m_statistics.m_pcmPairs;
						else ++m_statistics.m_legacyPairs;
						if (result == btPhysXSceneGeometryCache::LegacyHit) ++m_statistics.m_contactCacheHits;
						if (result == btPhysXSceneGeometryCache::LegacyMiss) ++m_statistics.m_contactCacheMisses;
					}
					// Keep caller-visible endpoints, callbacks and impulse slots in routing order.
					if (reverse)
						for (int i=0; i<raw.size(); ++i)
						{
							raw[i].m_normal = -raw[i].m_normal;
							std::swap(raw[i].m_part[0],raw[i].m_part[1]);
							std::swap(raw[i].m_face[0],raw[i].m_face[1]);
						}
				}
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
			pair.m_geometryCache.reset();
		if (trigger || !pair.m_touch) release(pair);
		pair.m_first = pair.m_last = false;
		changeTouchCount(pair,pair.m_touch && !trigger && reportsTouch(flags));
		if (wasTouching && (!pair.m_touch || wasTrigger != trigger) && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
		{
			event(pair,BT_PHYSX_SCENE_TOUCH_LOST,0);
		}
		pair.m_trigger = trigger;
		pair.m_flags = flags;
		const bool averaged=m_routing.m_cpu.enabled() && m_routing.m_cpu.settings().m_enableAveragePoint;
		const int detected=averaged && pair.m_frameValid && !trigger ? pair.m_frame.m_input.m_points.size() : raw.size();
		if (pair.m_touch)
		{
			if ((!wasTouching || wasTrigger != trigger) && (flags & BT_PHYSX_SCENE_NOTIFY_FOUND))
				event(pair, BT_PHYSX_SCENE_TOUCH_FOUND, detected);
			else if (wasTouching && wasTrigger == trigger && !trigger && (flags & BT_PHYSX_SCENE_NOTIFY_PERSISTS) &&
				(a.m_ref.m_object->isActive() || b.m_ref.m_object->isActive()))
				event(pair, BT_PHYSX_SCENE_TOUCH_PERSISTS, detected);
		}
	}

	void nativeCandidates(btOverlappingPairCache& cache)
	{
		auto& cpu=m_routing.m_cpu;
		m_cpuPairs.clear();
		std::map<int,btBroadphaseProxy*> proxies;
		for (int i=0; i<world().getNumCollisionObjects(); ++i)
		{
			btCollisionObject* object=world().getCollisionObjectArray()[i];
			auto* proxy=object->getBroadphaseHandle();
			if (proxy && object->getActivationState()!=DISABLE_SIMULATION)
				proxies[proxy->getUid()]=proxy;
		}
		std::vector<btPhysXCpuBounds> input;
		for (const auto& it : proxies)
		{
			const auto& obj=*static_cast<const btCollisionObject*>(it.second->m_clientObject);
			for (const auto& leaf : shapes(obj))
				if (leaf.m_settings.m_enabled)
					input.push_back({leaf.m_min,leaf.m_max,it.first,int(leaf.m_ref.m_leaf),
						obj.isStaticObject() && !obj.isKinematicObject(),obj.isKinematicObject()});
		}
		if (!m_cpuBroadPhase) m_cpuBroadPhase.reset(btPhysXCpuBroadPhaseState::create(cpu.settings()));
		std::set<ObjectPair> indices, candidates;
		if (!m_cpuBroadPhase || !m_cpuBroadPhase->update(input,indices,cpu.m_stats.m_outOfBounds))
		{
			error("native CPU broad phase update failed");
			m_cpuBroadPhase.reset();
			return;
		}
		cpu.m_stats.m_broadPhasePairs=int(indices.size());
		for (const auto& p : indices)
		{
			const auto& x=input[p.first];
			const auto& y=input[p.second];
			if (x.proxy==y.proxy) continue;
			m_cpuPairs.emplace(x.proxy,y.proxy,x.leaf,y.leaf);
			candidates.emplace(x.proxy,y.proxy);
		}
		for (const auto& pair : candidates)
		{
			auto* x=proxies[pair.first];
			auto* y=proxies[pair.second];
			auto* filter=cache.getOverlapFilterCallback();
			if (filter ? !filter->needBroadphaseCollision(x,y) :
				(!(x->m_collisionFilterGroup & y->m_collisionFilterMask) || !(y->m_collisionFilterGroup & x->m_collisionFilterMask))) continue;
			btBroadphasePair item(*x,*y);
			if (process(item)) m_owned.insert(pair);
			else m_cpuFallback.insert(pair);
		}
	}
	std::set<ObjectPair> m_cpuFallback;

	bool process(btBroadphasePair& broadphasePair)
	{
		const bool reverse = broadphasePair.m_pProxy0->m_uniqueId > broadphasePair.m_pProxy1->m_uniqueId;
		const btCollisionObject& a = *static_cast<const btCollisionObject*>((reverse ? broadphasePair.m_pProxy1 : broadphasePair.m_pProxy0)->m_clientObject);
		const btCollisionObject& b = *static_cast<const btCollisionObject*>((reverse ? broadphasePair.m_pProxy0 : broadphasePair.m_pProxy1)->m_clientObject);
		if (m_routing.getPairBackend(a, b) != BT_CONSTRAINT_BACKEND_PHYSX_TGS) return false;
		if (a.getActivationState() == DISABLE_SIMULATION || b.getActivationState() == DISABLE_SIMULATION ||
			!a.checkCollideWith(&b) || !b.checkCollideWith(&a)) return true;
		const bool continuous = world().getDispatchInfo().m_useContinuous;
		const bool canSolve = dispatcher().needsResponse(&a, &b);
		const bool eligible = m_routing.supportedEndpoint(a,continuous) && m_routing.supportedEndpoint(b,continuous);
		const auto& aa = shapes(a);
		const auto& bb = shapes(b);
		bool protectedLeaves = m_filter != 0;
		for (const auto* leaves : {&aa,&bb})
			for (const Leaf& leaf : *leaves)
				protectedLeaves |= leaf.m_settings.m_trigger || !leaf.m_settings.m_enabled || !leaf.m_settings.m_geometry.empty();
		const ObjectPair ids = objectPair(broadphasePair);
		const int index = m_routing.findChoice(&a, &b);
		const Choice* choice = index < 0 ? 0 : &m_routing.m_choices[index];
		// Bullet fallback is object-wide. Never silently turn a trigger,
		// disabled leaf or filtered pair into a responding Bullet contact.
		for (const Leaf& x : aa)
			for (const Leaf& y : bb)
			{
				if (m_routing.m_cpu.enabled() && !m_cpuPairs.count(Key(ids.first,ids.second,x.m_ref.m_leaf,y.m_ref.m_leaf))) continue;
				if (!x.m_settings.m_enabled || !y.m_settings.m_enabled || (x.m_settings.m_trigger && y.m_settings.m_trigger)) continue;
				const bool trigger = x.m_settings.m_trigger || y.m_settings.m_trigger;
				if (protectedLeaves && !TestAabbAgainstAabb2(x.m_min,x.m_max,y.m_min,y.m_max)) continue;
				const bool supported = trigger ? x.m_geometry.supportsOverlap(y.m_geometry) : x.m_geometry.supportsPair(y.m_geometry);
				if ((!trigger && !eligible) || !x.m_built || !y.m_built || !supported)
				{
					if (!protectedLeaves) { ++m_fallbacks; return false; }
					if (m_routing.m_status.isOk())
						m_routing.m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "unsupported native leaf pair cannot fall back to Bullet");
					return true;
				}
			}
		for (const Leaf& x : aa)
			for (const Leaf& y : bb)
			{
				if (m_routing.m_cpu.enabled() && !m_cpuPairs.count(Key(ids.first,ids.second,x.m_ref.m_leaf,y.m_ref.m_leaf))) continue;
				if (!x.m_settings.m_enabled || !y.m_settings.m_enabled || (x.m_settings.m_trigger && y.m_settings.m_trigger)) continue;
				if (!TestAabbAgainstAabb2(x.m_min,x.m_max,y.m_min,y.m_max)) continue;
				const btPhysXContactSceneShapeSettings settings[2] = {x.m_settings,y.m_settings};
				const bool trigger = settings[0].m_trigger || settings[1].m_trigger;
				updateLeaf(Key(ids.first,ids.second,x.m_ref.m_leaf,y.m_ref.m_leaf),x,y,settings,choice,canSolve,trigger);
			}
		return true;
	}

	void detect()
	{
		if (m_busy) { error("recursive scene detection"); return; }
		m_busy = true;
		++m_pass;
		m_owned.clear();
		clearReports();
		for (int i=0;i<m_pending.size();++i) appendReport(m_pending[i]);
		m_pending.resize(0);
		m_fallbacks = 0;
		m_statistics = btPhysXNarrowPhaseStatistics();
		m_ccdStart.clear();
		if (m_parameters.m_enableCcd && m_routing.m_articulationWorld && m_simulating)
			for (int i = 0; i < world().getNumCollisionObjects(); ++i)
			{
				int link;
				const btAlignedObjectArray<btScalar>* armature;
				auto* tree = m_routing.m_articulationWorld->ccdTree(*world().getCollisionObjectArray()[i],link,armature);
				if (tree && !m_ccdStart.count(tree)) m_ccdStart[tree] = tree->getState();
			}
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
		const int firstDiscrete = m_events.size();
		m_collectingTouches = true;
		m_cpuFallback.clear();
		if (m_routing.m_cpu.enabled()) nativeCandidates(cache);
		for (btBroadphasePair* pair : candidates)
		{
			const ObjectPair ids = objectPair(*pair);
			// The Bullet cache remains authoritative only for Bullet pairs and
			// explicit geometry fallbacks. A native MBP exclusion must stay excluded.
			bool native=m_owned.count(ids)!=0;
			if (m_routing.m_cpu.enabled())
			{
				auto& a=*static_cast<const btCollisionObject*>(pair->m_pProxy0->m_clientObject);
				auto& b=*static_cast<const btCollisionObject*>(pair->m_pProxy1->m_clientObject);
				native |= !m_cpuFallback.count(ids) && m_routing.getPairBackend(a,b)==BT_CONSTRAINT_BACKEND_PHYSX_TGS;
			}
			else native = native || process(*pair);
			if (native)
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
			if (pair.m_touch && !pair.m_trigger) changeTouchCount(pair,false);
			if (pair.m_touch && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_LOST))
				event(pair, BT_PHYSX_SCENE_TOUCH_LOST, 0);
			untrack(pair,true);
			i = m_pairs.erase(i);
		}
		// PhysX accounts for new touches before lost touches. A change of
		// contacting leaf must not split one continuing actor-pair touch.
		m_collectingTouches = false;
		if (!m_discreteLost.empty())
		{
			for (int i=firstDiscrete; i<m_events.size(); ++i)
			{
				auto& e = m_events[i];
				if (e.m_actorPairLostTouch && m_actorTouches.count(actorKey(e.m_shapes)))
					e.m_actorPairLostTouch = false;
			}
			m_discreteLost.clear();
		}
		btDispatcherInfo info = world().getDispatchInfo();
		info.m_skipDiscretePair = skipPair;
		info.m_skipDiscretePairContext = this;
		dispatcher().dispatchAllCollisionPairs(&cache, info, &dispatcher());
		world().getDispatchInfo().m_timeOfImpact = info.m_timeOfImpact;
		m_busy = false;
	}
};

#include "btPhysXSceneCcd.inl"

btConstraintStatus btPhysXContactRouting::setCpuSceneSettings(const btPhysXCpuSceneSettings& s)
{
	if (sceneBusy() || m_cpu.m_running) return invalid("change CPU policy between steps");
	if (s.m_solverBatchSize<=0 || s.m_solverArticulationBatchSize<=0 ||
		s.m_broadPhase<BT_PHYSX_CPU_ABP || s.m_broadPhase>BT_PHYSX_CPU_MBP ||
		s.m_regions.size()>256 || (s.m_broadPhase!=BT_PHYSX_CPU_MBP && !s.m_regions.empty()))
		return invalid("invalid CPU batch size or broad phase");
	for (const auto& r:s.m_regions)
		for (int i=0;i<3;++i)
			if (!btConstraintScalarFinite(r.m_min[i]) || !btConstraintScalarFinite(r.m_max[i]) ||
				btFabs(r.m_min[i])>FLT_MAX || btFabs(r.m_max[i])>FLT_MAX || !(float(r.m_min[i])<float(r.m_max[i])))
				return invalid("invalid MBP region");
	if (m_scene) m_scene->m_cpuBroadPhase.reset();
	m_cpu.m_options=s;
	m_cpu.clear();
	return btConstraintStatus();
}

btPhysXContactRouting::~btPhysXContactRouting() { delete m_scene; }

btConstraintStatus btPhysXContactRouting::setSceneContactGeneration(bool enabled, const btPhysXContactSceneParameters& parameters)
{
	if (sceneBusy() || m_cpu.m_running) return invalid("configure scene generation between steps");
	if (!enabled)
	{
		if (!m_scene) return btConstraintStatus();
		setSceneFilter(0);
		delete m_scene;
		m_scene = 0;
		for (int i = 0; i < m_world.getNumCollisionObjects(); ++i)
			m_world.updateSingleAabb(m_world.getCollisionObjectArray()[i]);
		return btConstraintStatus();
	}
	if (!btPhysXSceneGeometry::available() || !m_world.getDispatcher()->supportsDiscretePairSkipping())
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "CPU scene generation requires native geometry and a supporting dispatcher");
	if (!parameters.m_contactReportStreamBufferSize) return invalid("contact report capacity must be positive");
	if (m_scene && (m_scene->m_parameters.m_contactReportStreamBufferSize!=parameters.m_contactReportStreamBufferSize ||
		m_scene->m_parameters.m_disableContactReportBufferResize!=parameters.m_disableContactReportBufferResize))
		return invalid("select contact report capacity and growth at scene creation");
	if (parameters.m_ccdMaxPasses < 1 || !nativePositive(parameters.m_ccdThreshold) ||
		!(parameters.m_ccdMaxSeparation >= 0 && parameters.m_ccdMaxSeparation <= FLT_MAX) ||
		(parameters.m_ccdPairFlags & ~(BT_PHYSX_SCENE_DETECT_CCD | BT_PHYSX_SCENE_NOTIFY_CCD |
			BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST |
			BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS | BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY |
			BT_PHYSX_SCENE_POST_SOLVER_VELOCITY | BT_PHYSX_SCENE_CONTACT_EVENT_POSE)))
		return invalid("invalid CCD scene parameters");
	if (parameters.m_staticKinematic < BT_PHYSX_PAIR_KEEP || parameters.m_staticKinematic > BT_PHYSX_PAIR_KILL ||
		parameters.m_kinematicKinematic < BT_PHYSX_PAIR_KEEP || parameters.m_kinematicKinematic > BT_PHYSX_PAIR_KILL)
		return invalid("invalid kinematic pair mode");
	if (m_scene && (parameters.m_narrowPhase.m_enablePcm != m_scene->m_parameters.m_narrowPhase.m_enablePcm ||
		parameters.m_narrowPhase.m_disableContactCache != m_scene->m_parameters.m_narrowPhase.m_disableContactCache))
		return invalid("PCM and contact cache flags must be selected at scene creation");
	if (m_scene && (parameters.m_staticKinematic != m_scene->m_parameters.m_staticKinematic ||
		parameters.m_kinematicKinematic != m_scene->m_parameters.m_kinematicKinematic))
		return invalid("kinematic filtering modes must be selected at scene creation");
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
		if (m_scene->m_parameters.m_ccdPairFlags != parameters.m_ccdPairFlags)
			for (auto& item : m_scene->m_pairs) item.second.m_dirty = true;
		m_scene->m_parameters = parameters;
		for (auto& entry : m_scene->m_pairs) entry.second.m_geometryCache.reset();
	}
	else
		m_scene = new Scene(*this, parameters);
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::validateShapeSettings(btCollisionObject& object, const btPhysXContactSceneShapeSettings& settings) const
{
	if (!m_scene || m_scene->m_busy || !contains(object)) return invalid("scene shape settings require an enabled world and registered object");
	if (const auto* table = settings.getMeshMaterials())
	{
		const int required = settings.m_geometry.getRequiredMeshMaterialCount();
		if (!required || (table->size()>1 && table->size()<required))
			return invalid("mesh material table requires a triangle mesh and valid triangle indices");
	}
	if (!settings.m_geometry.empty())
	{
		const auto type = settings.m_geometry.type();
		if (settings.m_trigger && (type==btPhysXSceneGeometry::HeightField || type==btPhysXSceneGeometry::TriangleMesh))
			return invalid("height field and mesh leaves cannot be triggers");
		if (!settings.m_trigger && !object.isStaticOrKinematicObject())
		{
			unsigned int x,y,z;
			if (type==btPhysXSceneGeometry::HeightField || type==btPhysXSceneGeometry::Plane ||
				(type==btPhysXSceneGeometry::TriangleMesh && !settings.m_geometry.getSdfDimensions(x,y,z)))
				return invalid("a plane, height field or non-SDF mesh requires a static or kinematic actor");
		}
		const auto& pose = settings.m_geometryPose;
		btVector3 lo,hi;
		if (!settings.m_geometry.bounds(pose,lo,hi)) return invalid("invalid contact geometry bounds");
	}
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
	return materialStatus;
}

btConstraintStatus btPhysXContactRouting::setSceneShapeSettings(btCollisionObject& object, const btPhysXContactSceneShapeSettings& settings)
{
	const btConstraintStatus status = validateShapeSettings(object,settings);
	if (!status.isOk()) return status;
	auto& entry = m_scene->m_objects[&object];
	entry.m_settings = settings;
	entry.m_authored = true;
	m_scene->settingsChanged(object,-1);
	return btConstraintStatus();
}

void btPhysXContactRouting::clearSceneShapeSettings(btCollisionObject& object)
{
	if (!m_scene || m_scene->m_busy || !contains(object)) return;
	const auto entry = m_scene->m_objects.find(&object);
	if (entry != m_scene->m_objects.end()) entry->second.m_authored = false;
	m_scene->settingsChanged(object,-1);
}

btConstraintStatus btPhysXContactRouting::getSceneShapeSettings(const btCollisionObject& object, int leaf,
	btPhysXContactSceneShapeSettings& out) const
{
	if (!m_scene || !contains(object)) return invalid("shape query requires a registered object");
	const btCollisionShape* shape = leafAt(object,leaf);
	if (!shape) return invalid("invalid scene leaf index");
	out = m_scene->settingsFor(object,leaf,shape);
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::setSceneShapeSettings(btCollisionObject& object, int leaf,
	const btPhysXContactSceneShapeSettings& settings)
{
	const btConstraintStatus status = validateShapeSettings(object,settings);
	if (!status.isOk()) return status;
	const btCollisionShape* shape = leafAt(object,leaf);
	if (!shape) return invalid("invalid scene leaf index");
	m_scene->m_objects[&object].m_overrides[leaf] = Scene::Override{shape,settings};
	m_scene->settingsChanged(object,leaf);
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::clearSceneShapeSettings(btCollisionObject& object, int leaf)
{
	if (!m_scene || m_scene->m_busy || !contains(object) || !leafAt(object,leaf)) return invalid("invalid scene leaf");
	m_scene->m_objects[&object].m_overrides.erase(leaf);
	m_scene->settingsChanged(object,leaf);
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::setSceneFilter(btPhysXContactSceneFilter* filter)
{
	if (!m_scene || m_scene->m_busy) return invalid("set the scene filter between steps");
	if (m_scene->m_filter == filter) return btConstraintStatus();
	m_scene->m_busy = true;
	for (auto& entry : m_scene->m_pairs)
	{
		Scene::Pair& pair = entry.second;
		m_scene->untrack(pair,true);
		pair.m_dirty = true;
		pair.m_filter = 0;
	}
	m_scene->m_filter = filter;
	m_scene->m_busy = false;
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::resetSceneContactCache(btCollisionObject& object, int leaf)
{
	if (!m_scene || m_scene->m_busy || !contains(object) || leaf < -1 || (leaf >= 0 && !leafAt(object,leaf)))
		return invalid("cache reset requires a registered scene shape");
	for (auto& item : m_scene->m_pairs)
		if (Scene::slot(item.second.m_shapes,&object,leaf) >= 0) m_scene->resetCache(item.second);
	m_world.updateSingleAabb(&object);
	object.activate();
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::resetSceneFiltering(btCollisionObject& object, int leaf)
{
	if (!m_scene || m_scene->m_busy || !contains(object) || object.getActivationState() == DISABLE_SIMULATION ||
		leaf < -1 || (leaf >= 0 && !leafAt(object,leaf))) return invalid("reset requires a registered, enabled scene shape");
	m_scene->forgetPairs(&object,leaf,false,false);
	m_world.updateSingleAabb(&object);
	object.activate();
	return btConstraintStatus();
}

bool btPhysXContactRouting::sceneBusy() const
{
	return m_reporting || (m_scene && m_scene->m_busy);
}

void btPhysXContactRouting::resetSceneReports()
{
	if (m_scene) m_scene->clearReports();
}

void btPhysXContactRouting::setReportActorFrame(const btRigidBody& body, const btTransform& actorToCom)
{
	if (contains(body)) m_reportActorFrames.insert(btHashPtr(&body),actorToCom);
}

void btPhysXContactRouting::beginSceneReports(int substep)
{
	if (!m_scene) return;
    if(auto* a=d6lr::current; a && a->route==this && !a->scene){
        auto& scene=*m_scene;
        // Keep semantic identity and touch counts. A manifold is owned by
        // the dispatcher. Never retain a pointer to its speculative version.
        auto pairs=std::make_shared<decltype(scene.m_pairs)>();
        for(const auto& e:scene.m_pairs){
            auto& v=(*pairs)[e.first]; const auto& p=e.second;
            v.m_shapes[0]=p.m_shapes[0];v.m_shapes[1]=p.m_shapes[1];
            v.m_flags=p.m_flags;v.m_pass=p.m_pass;v.m_id=p.m_id;
            v.m_filter=p.m_filter;v.m_decision=p.m_decision;
            v.m_tracked=p.m_tracked;v.m_dirty=p.m_dirty;
            v.m_first=p.m_first;v.m_last=p.m_last;v.m_counted=p.m_counted;
            v.m_touch=p.m_touch;v.m_trigger=p.m_trigger;v.m_patch=p.m_patch;
        }
        auto pending=std::make_shared<decltype(scene.m_pending)>();
        pending->copyFromArray(scene.m_pending);
        a->scene=[this,pairs,pending,objects=scene.m_objects,touches=scene.m_actorTouches,
                  estimates=scene.m_estimates,pass=scene.m_pass,next=scene.m_nextPair,
                  shape=scene.m_nextShape,actor=scene.m_nextActor,stats=scene.m_statistics,
                  capacity=scene.m_buffer.m_capacityBytes,serial=m_serial,mid=m_nextManifoldId]() mutable {
            auto& s=*m_scene;
            s.m_busy=s.m_simulating=s.m_collectingTouches=false;
            s.m_substep=-1;s.resetPairs();s.m_frames.clear();
            s.m_cpuBroadPhase.reset();s.m_cpuPairs.clear();s.m_owned.clear();
            s.m_discreteLost.clear();s.m_ccdStart.clear();
            s.m_buffer.m_capacityBytes=capacity;s.m_pending.copyFromArray(*pending);
            s.m_objects.swap(objects);s.m_pairs.swap(*pairs);
            s.m_actorTouches.swap(touches);s.m_estimates.swap(estimates);
            s.m_pass=pass;s.m_nextPair=next;s.m_nextShape=shape;s.m_nextActor=actor;
            s.m_statistics=stats;
            m_serial=serial;m_nextManifoldId=mid;
            for(auto& e:s.m_pairs)if(e.second.m_tracked)s.m_tracked.emplace(e.second.m_id,&e.second);
        };
    }
	m_scene->m_substep = substep;
	m_scene->m_simulating = true;
	if (!m_scene->m_callbacks && !m_scene->m_filter &&
		!(m_scene->m_parameters.m_ccdPairFlags & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY)) return;
	// ScShapeInteraction samples the body core before unconstrained motion.
	// Links still expose that state at detection. Rigid runtime preparation
	// can already have applied gravity, external forces and damping by then.
	for (int i = 0; i < m_world.getNumCollisionObjects(); ++i)
	{
		const auto* body = btRigidBody::upcast(m_world.getCollisionObjectArray()[i]);
		if (!body || body->isStaticOrKinematicObject()) continue;
		auto& actor = m_scene->m_objects[body];
		actor.m_samplePass = m_scene->m_pass + 1;
		actor.m_initialLinear = body->getLinearVelocity();
		actor.m_initialAngular = body->getAngularVelocity();
	}
}

void btPhysXContactRouting::finishSceneReports(btConstraintStatus& stepStatus, btPhysXConstraintLifecycle& lifecycle)
{
	// A rejected imported manifold can still have been solved by Bullet.
	// Preserve its routing diagnostic without rejecting the whole substep.
	// Native scene generation has no such fallback.
	if (stepStatus.isOk() && (m_scene || m_solveFailed)) stepStatus = m_status;
	const bool success = stepStatus.isOk();
	lifecycle.endSubstep(success);

	// NpSceneFetchResults: endSimulation (filter updates), individual
	// break callbacks, trigger batch, contact headers. No new detection here.
	m_reporting = true;
	if (m_scene) m_scene->m_busy = true;
	if (success) lifecycle.collectActorEvents();  // ScPipeline finalization, after CCD.
	if (m_scene)
	{
		if (success) m_scene->prepareReports();
		else m_scene->clearReports();
	}
	if (success)
	{
		lifecycle.dispatchBreaks();
		if (m_scene) m_scene->dispatchReports();
		lifecycle.dispatchSleepWake();  // ScScene::fireCallbacksPostSync
	}
	if (m_scene)
	{
		m_scene->m_busy = false;
		m_scene->m_simulating = false;
		m_scene->m_substep = -1;
	}
	m_reporting = false;
}

const btAlignedObjectArray<btPhysXContactReport>& btPhysXContactRouting::getSceneContactReports() const
{
	static const btAlignedObjectArray<btPhysXContactReport> empty;
	return m_scene ? m_scene->m_reports : empty;
}

void btPhysXContactRouting::setSceneCallbacks(btPhysXContactSceneCallbacks* callbacks)
{
	if (m_scene && !m_scene->m_busy) m_scene->m_callbacks = callbacks;
}

void btPhysXContactRouting::invalidateSceneGeometry(btCollisionObject& object)
{
	if (!m_scene || m_scene->m_busy || !contains(object)) return;
	m_scene->forgetPairs(&object,-1,true,false);
	const auto entry = m_scene->m_objects.find(&object);
	if (entry != m_scene->m_objects.end())
	{
		entry->second.m_overrides.clear();
		entry->second.m_leaves.clear();
		entry->second.m_refresh = 0;
	}
	m_world.updateSingleAabb(&object);
	object.activate();
}

void btPhysXContactRouting::suspendActor(btRigidBody& body, btPhysXConstraintLifecycle& lifecycle)
{
	m_cpu.remove(&body);
	for (int i=0; i<m_blocks.size(); ++i)
		if (m_blocks[i].m_objects[0]==&body || m_blocks[i].m_objects[1]==&body)
			m_blocks[i].m_manifold=nullptr;
	if (!m_scene) return;
	for (const auto& item : m_scene->m_pairs)
	{
		const auto& pair=item.second;
		if (!pair.m_touch || pair.m_trigger || !(pair.m_flags & BT_PHYSX_SCENE_SOLVE)) continue;
		const int side=Scene::slot(pair.m_shapes,&body,-1);
		if (side>=0) lifecycle.wakeTouching(pair.m_shapes[1-side].m_object);
	}
	// Losing simulation membership does not destroy either actor or shape.
	// Preserve leaf settings, backend choices, CCD configuration and stable IDs.
	m_scene->forgetPairs(&body,-1,false,false);
}

void btPhysXContactRouting::removeSceneObject(const btCollisionObject* object)
{
	m_reportActorFrames.remove(btHashPtr(object));
	if (!m_scene) return;
	m_scene->forgetPairs(object,-1,true,true);
	m_scene->m_objects.erase(object);
}

void btPhysXContactRouting::performCollisionDetection()
{
	if (m_reporting) return;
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

btPhysXNarrowPhaseStatistics btPhysXContactRouting::getSceneNarrowPhaseStatistics() const
{
	return m_scene ? m_scene->m_statistics : btPhysXNarrowPhaseStatistics();
}

uint32_t btPhysXContactRouting::getContactReportStreamBufferSize() const
{
	return m_scene ? m_scene->m_parameters.m_contactReportStreamBufferSize : 0;
}

btPhysXContactReportBufferStats btPhysXContactRouting::getContactReportBufferStats() const
{
	return m_scene ? m_scene->m_buffer : btPhysXContactReportBufferStats();
}

btConstraintStatus btPhysXContactRouting::flushContactReportStream()
{
	if (!m_scene || sceneBusy() || m_cpu.m_running || m_scene->m_simulating)
		return invalid("flush an enabled report stream between steps");
	// Release report storage, leaving collision caches, queued removals
	// and CCD hit diagnostics untouched.
	m_scene->m_reports.clear();
	m_scene->m_stream.clear();
	m_scene->m_extraIndices.clear();
	m_scene->m_triggers.clear();
	m_scene->m_events.clear();
	m_scene->m_reportPoints.clear();
	m_scene->resetBuffer(true);
	return btConstraintStatus();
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
