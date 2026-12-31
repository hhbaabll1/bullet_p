// D6Adapter special-contact-v2 private derivative
#include "special.hpp"
/* World routing for rigid TGS contacts. Bullet zlib license. */
#include "btPhysXContactRouting.h"
#include "btDiscreteDynamicsWorld.h"
#include "btRigidBody.h"
#include "BulletCollision/BroadphaseCollision/btDispatcher.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/ConstraintSolver/btSolverBody.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "LinearMath/btMinMax.h"

namespace
{
bool validBackend(btConstraintSolverBackend backend)
{
	return backend == BT_CONSTRAINT_BACKEND_BULLET || backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS;
}

btConstraintStatus invalid(const char* message)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message);
}

bool dynamic(const btCollisionObject& object)
{
	return !object.isStaticOrKinematicObject();
}

bool supportedRigidEndpoint(const btCollisionObject& object, bool continuous)
{
	const btRigidBody* body = btRigidBody::upcast(&object);
	if (!body)
		return object.getInternalType() == btCollisionObject::CO_COLLISION_OBJECT && object.isStaticObject();
	if (!dynamic(object)) return true;
	return btPhysXTgsIsAxisMask(body->getLinearFactor()) && btPhysXTgsIsAxisMask(body->getAngularFactor()) &&
		(!continuous || body->getCcdSquareMotionThreshold() == 0);
}

void clearImpulses(btPersistentManifold& manifold)
{
	for (int i = 0; i < manifold.getNumContacts(); ++i)
	{
		btManifoldPoint& point = manifold.getContactPoint(i);
		point.m_appliedImpulse = point.m_appliedImpulseLateral1 = point.m_appliedImpulseLateral2 = point.m_prevRHS = 0;
	}
}
}

bool btPhysXContactRouting::contains(const btCollisionObject& object) const
{
	const int index = object.getWorldArrayIndex();
	return index >= 0 && index < m_world.getNumCollisionObjects() &&
		m_world.getCollisionObjectArray()[index] == &object;
}

bool btPhysXContactRouting::supportedEndpoint(const btCollisionObject& object, bool continuous) const
{
	if (m_articulationWorld)
	{
		int link;
		uint64_t treeId;
		if (m_articulationWorld->contactTree(object, link, treeId))
			return !continuous || object.getCcdSquareMotionThreshold() == 0;
	}
	return supportedRigidEndpoint(object, continuous);
}

bool btPhysXContactRouting::supportedManifold(const btPersistentManifold& manifold) const
{
	const bool continuous = m_world.getDispatchInfo().m_useContinuous;
	if (!supportedEndpoint(*manifold.getBody0(), continuous) || !supportedEndpoint(*manifold.getBody1(), continuous)) return false;
	for (int p = 0; p < manifold.getNumContacts(); ++p)
		if (manifold.getContactPoint(p).m_contactPointFlags &
			(BT_CONTACT_FLAG_CONTACT_STIFFNESS_DAMPING | BT_CONTACT_FLAG_HAS_CONTACT_CFM | BT_CONTACT_FLAG_HAS_CONTACT_ERP)) return false;
	return true;
}

void btPhysXContactRouting::sceneVelocity(const btCollisionObject& object, btVector3& linear, btVector3& angular) const
{
	linear.setZero();
	angular.setZero();
	if (m_articulationWorld && m_articulationWorld->getContactVelocity(object, linear, angular)) return;
	if (const btRigidBody* body = btRigidBody::upcast(&object))
	{
		linear = body->getLinearVelocity();
		angular = body->getAngularVelocity();
	}
}

void btPhysXContactRouting::setEndpoint(btPhysXContactEndpoint& endpoint, const btCollisionObject& object, uint64_t shapeId) const
{
	if (m_articulationWorld)
	{
		int link;
		uint64_t treeId;
		if (m_articulationWorld->contactTree(object, link, treeId))
		{
			endpoint.m_type = BT_PHYSX_CONTACT_ARTICULATION;
			endpoint.m_shape = btPhysXContactShapeRef(shapeId, btConstraintObjectRef(treeId, BT_CONSTRAINT_MULTIBODY_LINK, link - 1),
				endpoint.m_shape.m_revision);
			return;
		}
	}
	endpoint.m_type = dynamic(object) ? BT_PHYSX_CONTACT_DYNAMIC :
		(object.isKinematicObject() ? BT_PHYSX_CONTACT_KINEMATIC : BT_PHYSX_CONTACT_STATIC);
	const btBroadphaseProxy* proxy = object.getBroadphaseHandle();
	const uint64_t id = proxy ? uint64_t(uint32_t(proxy->m_uniqueId)) + 1 : uint64_t(object.getWorldArrayIndex()) + 1;
	endpoint.m_shape = btPhysXContactShapeRef(shapeId,
		btConstraintObjectRef(id, BT_CONSTRAINT_RIGID_BODY), endpoint.m_shape.m_revision);
}

btConstraintStatus btPhysXContactRouting::buildManifoldFrame(const btPersistentManifold& manifold, const btPhysXContactPairSettings& settings,
	bool reversed, uint64_t serial, uint64_t shapeId, btPhysXContactFrame& frame) const
{
	btPhysXContactPairInput input;
	input.m_step = serial;
	input.m_parameters = settings.m_parameters;
	input.m_disableStrongFriction = settings.m_disableStrongFriction;
	input.m_hasTargetVelocity = settings.m_hasTargetVelocity;
	input.m_endpoints[0] = settings.m_endpoints[reversed ? 1 : 0];
	input.m_endpoints[1] = settings.m_endpoints[reversed ? 0 : 1];
	setEndpoint(input.m_endpoints[0], *manifold.getBody0(), shapeId);
	setEndpoint(input.m_endpoints[1], *manifold.getBody1(), shapeId);
	const btScalar distance = btMin(manifold.getContactProcessingThreshold(),
		input.m_endpoints[0].m_contactOffset + input.m_endpoints[1].m_contactOffset);
	const btVector3 target = reversed ? -settings.m_targetVelocity : settings.m_targetVelocity;

	for (int i = 0; i < manifold.getNumContacts(); ++i)
	{
		const btManifoldPoint& point = manifold.getContactPoint(i);
		btPhysXContactPoint p;
		p.m_position = (point.getPositionWorldOnA() + point.getPositionWorldOnB()) * btScalar(.5);
		p.m_normal = point.m_normalWorldOnB;
		p.m_separation = point.getDistance();
		p.m_targetVelocity = target;
		p.m_faceIndex[0] = uint32_t(point.m_index0);
		p.m_faceIndex[1] = uint32_t(point.m_index1);
		p.m_hasMaxImpulse = p.m_separation > distance;
		if (p.m_hasMaxImpulse) p.m_maxImpulse = 0;
		if (settings.m_overrideMaterial)
			p.m_material = settings.m_material;
		else
		{
			p.m_material.m_restitution = point.m_combinedRestitution;
			p.m_material.m_staticFriction = p.m_material.m_dynamicFriction = btMax(btScalar(0), point.m_combinedFriction);
		}
		input.m_points.push_back(p);
	}
	const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
	if (status.isOk() && !settings.m_overrideMaterial)
		for (int i = 0; i < frame.m_input.m_points.size(); ++i)
			if (frame.m_input.m_points[i].m_material.m_restitution < 0)
				return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "PhysX compliant contact requires an explicit pair material",
					frame.m_sourceIndices[i]);
	return status;
}

btPhysXContactRouting::btPhysXContactRouting(btDiscreteDynamicsWorld& world, btPhysXArticulationDynamicsWorld* articulationWorld)
	: m_world(world), m_articulationWorld(articulationWorld), m_defaultBackend(BT_CONSTRAINT_BACKEND_BULLET), m_step(0, 1, 0),
	  m_serial(0), m_nextManifoldId(0), m_normalRows(0), m_frictionRows(0), m_torsionalRows(0), m_manifoldCount(0),
	  m_defaultPatchFriction(false), m_completed(false), m_solveFailed(false), m_scene(0)
{
	for (int i = 0; i < 32; ++i) m_dominance[i] = ~uint32_t(0) >> (31 - i);
}

int btPhysXContactRouting::findChoice(const btCollisionObject* a, const btCollisionObject* b) const
{
	for (int i = 0; i < m_choices.size(); ++i)
	{
		const btCollisionObject* const* objects = m_choices[i].m_objects;
		if ((objects[0] == a && objects[1] == b) || (objects[0] == b && objects[1] == a)) return i;
	}
	return -1;
}

btConstraintStatus btPhysXContactRouting::setDominanceGroup(btCollisionObject& object, int group)
{
	if (sceneBusy() || m_cpu.m_running || !contains(object) || group < 0 || group >= 32)
		return invalid("dominance requires an idle world, a registered actor and group 0..31");
	if (group) m_dominanceGroups.insert(btHashPtr(&object), group);
	else m_dominanceGroups.remove(btHashPtr(&object));
	// PxActor does not wake a sleeping body on a group change.
	return btConstraintStatus();
}

int btPhysXContactRouting::getDominanceGroup(const btCollisionObject& object) const
{
	if (!contains(object)) return -1;
	const int* group = m_dominanceGroups.find(btHashPtr(&object));
	return group ? *group : 0;
}

btConstraintStatus btPhysXContactRouting::setDominanceGroupPair(int a, int b, int first, int second)
{
	if (sceneBusy() || m_cpu.m_running || a < 0 || a >= 32 || b < 0 || b >= 32 || a == b ||
		(first != 0 && first != 1) || (second != 0 && second != 1) || !(first || second))
		return invalid("distinct dominance groups and response (1,1), (1,0) or (0,1) required");
	const uint32_t bitA = uint32_t(1) << a, bitB = uint32_t(1) << b;
	if (first) m_dominance[a] |= bitB;
	else m_dominance[a] &= ~bitB;
	if (second) m_dominance[b] |= bitA;
	else m_dominance[b] &= ~bitA;
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::getDominanceGroupPair(int a, int b, int& first, int& second) const
{
	if (a < 0 || a >= 32 || b < 0 || b >= 32) return invalid("invalid dominance group");
	first = int((m_dominance[a] >> b) & 1u);
	second = int((m_dominance[b] >> a) & 1u);
	return btConstraintStatus();
}

void btPhysXContactRouting::contactDominance(const btCollisionObject& a, const btCollisionObject& b,
	int& first, int& second) const
{
	first = second = 1;
	if (!m_dominanceGroups.size()) return;
	// Static geometry uses group zero. Kinematics and articulation links
	// have actor groups even if their own velocity response is zero.
	const auto group = [this](const btCollisionObject& actor) {
		if (actor.isStaticObject() && !actor.isKinematicObject())
		{
			int link;
			uint64_t id;
			if (!m_articulationWorld || !m_articulationWorld->contactTree(actor, link, id)) return 0;
		}
		return getDominanceGroup(actor);
	};
	getDominanceGroupPair(group(a), group(b), first, second);
}

btConstraintStatus btPhysXContactRouting::setDefaultBackend(btConstraintSolverBackend backend, bool patchFriction)
{
	if (sceneBusy() || !validBackend(backend)) return invalid("invalid contact backend or active scene callback");
	const bool usePatch = backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS && patchFriction;
	if (backend == m_defaultBackend && usePatch == m_defaultPatchFriction) return btConstraintStatus();
	m_defaultBackend = backend;
	m_defaultPatchFriction = usePatch;
	if (!m_serial) m_patchHistory.clear();
	for (int i = 0; i < m_blocks.size(); ++i)
		if (findChoice(m_blocks[i].m_objects[0], m_blocks[i].m_objects[1]) < 0)
			m_blocks[i].m_patchCache.invalidate();
	for (int i = 0; i < m_world.getNumCollisionObjects(); ++i)
		m_world.getCollisionObjectArray()[i]->activate();
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::setPairBackend(btCollisionObject& a, btCollisionObject& b,
	btConstraintSolverBackend backend, const btPhysXContactPairSettings& settings)
{
	if (sceneBusy() || !validBackend(backend) || &a == &b || !contains(a) || !contains(b))
		return invalid("contact backend requires two distinct objects in this world");
	if (backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS)
	{
		const bool continuous = m_world.getDispatchInfo().m_useContinuous;
		if ((!m_scene && !dynamic(a) && !dynamic(b)) || !supportedEndpoint(a, continuous) || !supportedEndpoint(b, continuous))
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "TGS contact backend requires eligible discrete endpoints");
		btPhysXContactPairInput input;
		input.m_step = 1;
		input.m_parameters = settings.m_parameters;
		input.m_endpoints[0] = settings.m_endpoints[0];
		input.m_endpoints[1] = settings.m_endpoints[1];
		setEndpoint(input.m_endpoints[0], a, 1);
		setEndpoint(input.m_endpoints[1], b, 1);
		btPhysXContactPoint point;
		point.m_hasMaxImpulse = true;
		point.m_maxImpulse = 1;
		point.m_targetVelocity = settings.m_targetVelocity;
		if (settings.m_overrideMaterial) point.m_material = settings.m_material;
		input.m_points.push_back(point);
		btPhysXContactFrame frame;
		const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
		if (!status.isOk()) return status;
	}
	const int index = findChoice(&a, &b);
	const Choice choice = {{&a, &b}, backend, settings};
	if (index >= 0) m_choices[index] = choice;
	else m_choices.push_back(choice);
	invalidatePairPatches(a, b);
	a.activate();
	b.activate();
	return btConstraintStatus();
}

void btPhysXContactRouting::clearPairBackend(btCollisionObject& a, btCollisionObject& b)
{
	if (sceneBusy()) return;
	const int index = findChoice(&a, &b);
	if (index < 0) return;
	m_choices.removeAtIndex(index);
	invalidatePairPatches(a, b);
	a.activate();
	b.activate();
}

void btPhysXContactRouting::invalidatePairPatches(const btCollisionObject& a, const btCollisionObject& b)
{
	if (!m_serial && m_patchHistory.size())
	{
		btDispatcher& dispatcher = *m_world.getDispatcher();
		for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
		{
			const auto* m = dispatcher.getManifoldByIndexInternal(i);
			if ((m->getBody0() == &a && m->getBody1() == &b) || (m->getBody0() == &b && m->getBody1() == &a))
				m_patchHistory.remove(btHashPtr(m));
		}
	}
	for (int i = 0; i < m_blocks.size(); ++i)
	{
		Block& block = m_blocks[i];
		if ((block.m_objects[0] == &a && block.m_objects[1] == &b) ||
			(block.m_objects[0] == &b && block.m_objects[1] == &a))
			block.m_patchCache.invalidate();
	}
}

btConstraintSolverBackend btPhysXContactRouting::getPairBackend(const btCollisionObject& a, const btCollisionObject& b) const
{
	const int index = findChoice(&a, &b);
	return index < 0 ? m_defaultBackend : m_choices[index].m_backend;
}

void btPhysXContactRouting::removeObject(const btCollisionObject* object)
{
	m_dominanceGroups.remove(btHashPtr(object));
	m_cpu.remove(object);
	removeSceneObject(object);
	for (int i = m_choices.size() - 1; i >= 0; --i)
		if (m_choices[i].m_objects[0] == object || m_choices[i].m_objects[1] == object)
			m_choices.removeAtIndex(i);
	for (int i = 0; i < m_blocks.size(); ++i)
		if (m_blocks[i].m_objects[0] == object || m_blocks[i].m_objects[1] == object)
			m_blocks[i].m_manifold = 0;
}

void btPhysXContactRouting::beginStep()
{
	btDispatcher& dispatcher = *m_world.getDispatcher();
	// The first step can have explicit history from a restored scene.
	if (m_serial) m_patchHistory.clear();
	if (m_completed && m_blocks.size())
	{
		btHashMap<btHashPtr, int> previous;
		for (int i = 0; i < m_blocks.size(); ++i)
			if (m_blocks[i].m_manifold) previous.insert(btHashPtr(m_blocks[i].m_manifold), i);
		for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
		{
			btPersistentManifold* manifold = dispatcher.getManifoldByIndexInternal(i);
			const int* index = previous.find(btHashPtr(manifold));
			if (index)
			{
				const Block& block = m_blocks[*index];
				if (block.m_manifoldId == manifold->getContactSolverCacheId() &&
					block.m_objects[0] == manifold->getBody0() && block.m_objects[1] == manifold->getBody1())
				{
					clearImpulses(*manifold);
					if (!m_solveFailed && block.m_patchFrame.m_input.m_step && manifold->getNumContacts())
					{
						const PatchHistory previous = {{block.m_shapes[0], block.m_shapes[1]}, block.m_patchCache};
						m_patchHistory.insert(btHashPtr(manifold), previous);
					}
				}
			}
		}
	}
	m_blocks.resize(0);
	m_bodies.resize(0);
	m_bodyIndices.resize(0);
	m_normalRows = m_frictionRows = m_torsionalRows = m_manifoldCount = 0;
	m_completed = m_solveFailed = false;
	if (++m_serial == 0) ++m_serial;
}

bool btPhysXContactRouting::hasRequests() const
{
	if (m_defaultBackend == BT_CONSTRAINT_BACKEND_PHYSX_TGS) return true;
	for (int i = 0; i < m_choices.size(); ++i)
		if (m_choices[i].m_backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS) return true;
	return false;
}

bool btPhysXContactRouting::requestsTgs(const btPersistentManifold& manifold, int choice) const
{
	const btConstraintSolverBackend backend = choice < 0 ? m_defaultBackend : m_choices[choice].m_backend;
	return backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS && manifold.getNumContacts() > 0 &&
		(!m_scene || getSceneContactFrame(manifold)) &&
		contains(*manifold.getBody0()) && contains(*manifold.getBody1()) &&
		m_world.getDispatcher()->needsResponse(manifold.getBody0(), manifold.getBody1());
}

bool btPhysXContactRouting::hasRequestedManifold() const
{
	if (!hasRequests()) return false;
	btDispatcher& dispatcher = *m_world.getDispatcher();
	for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
	{
		const btPersistentManifold& manifold = *dispatcher.getManifoldByIndexInternal(i);
		const int choice = findChoice(manifold.getBody0(), manifold.getBody1());
		if (requestsTgs(manifold, choice) &&
			(choice >= 0 || (supportedEndpoint(*manifold.getBody0(), m_world.getDispatchInfo().m_useContinuous) &&
							supportedEndpoint(*manifold.getBody1(), m_world.getDispatchInfo().m_useContinuous))))
			return true;
	}
	return false;
}

int btPhysXContactRouting::bindBody(const btCollisionObject& object, const btPhysXContactEndpoint& endpoint,
	const btAlignedObjectArray<btSolverBody>& solverBodies, btConstraintStatus& status)
{
	const int objectIndex = object.getWorldArrayIndex();
	const int existing = m_bodyIndices[objectIndex];
	if (existing >= 0) return existing;
	if (endpoint.m_type == BT_PHYSX_CONTACT_ARTICULATION)
	{
		int link;
		uint64_t treeId;
		btPhysXArticulationTgs* tree = m_articulationWorld ? m_articulationWorld->contactTree(object, link, treeId) : 0;
		if (!tree || treeId != endpoint.m_shape.m_object.m_id || link - 1 != endpoint.m_shape.m_object.m_link)
		{
			status = btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "missing prepared articulation contact endpoint");
			return -1;
		}
		Body& entry = m_bodies.expand();
		entry.m_object = &object;
		entry.m_tree = tree;
		entry.m_link = link;
		m_bodyIndices[objectIndex] = m_bodies.size() - 1;
		return m_bodyIndices[objectIndex];
	}

	btPhysXTgsRigidBodyState initial;
	initial.m_pose = object.getWorldTransform();
	const btRigidBody* body = btRigidBody::upcast(&object);
	if (body)
		initial = btPhysXTgsReadRigidBody(*body);
	int solverIndex = -1;
	if (endpoint.m_type == BT_PHYSX_CONTACT_DYNAMIC)
	{
		solverIndex = object.getCompanionId();
		if (solverIndex < 0 || solverIndex >= solverBodies.size() || solverBodies[solverIndex].m_originalBody != body)
		{
			status = btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "contact body is missing from the Bullet solver batch");
			return -1;
		}
		const btSolverBody& solver = solverBodies[solverIndex];
		initial.m_linearVelocity = solver.m_linearVelocity + solver.m_externalForceImpulse;
		initial.m_angularVelocity = solver.m_angularVelocity + solver.m_externalTorqueImpulse;
	}
	Body& entry = m_bodies.expand();
	entry.m_object = &object;
	entry.m_solverIndex = solverIndex;
	entry.m_dynamicBody = solverIndex >= 0 ? solverBodies[solverIndex].m_originalBody : 0;
	status = entry.m_working.initialize(m_serial, endpoint, initial);
	if (!status.isOk())
	{
		m_bodies.pop_back();
		return -1;
	}
	m_bodyIndices[objectIndex] = m_bodies.size() - 1;
	return m_bodyIndices[objectIndex];
}

void btPhysXContactRouting::prepareManifolds(btPersistentManifold** manifolds, int count,
	const btAlignedObjectArray<btSolverBody>& solverBodies, const btPhysXTgsStep& step,
	btAlignedObjectArray<btPersistentManifold*>& bulletManifolds)
{
	m_step = step;
	// The prepared blocks reference these bodies for the lifetime of this batch.
	m_bodies.reserve(m_world.getNumCollisionObjects());
	m_bodyIndices.resize(m_world.getNumCollisionObjects(), -1);
	m_blocks.reserve(count);
	if (m_cpu.enabled())
		for (int i=0; i<solverBodies.size(); ++i)
		{
			auto* b=solverBodies[i].m_originalBody;
			if (!b || m_cpu.node(b)<0 || b->getWorldArrayIndex()<0) continue;
			btPhysXContactEndpoint endpoint;
			setEndpoint(endpoint,*b,0);
			btConstraintStatus status;
			const int slot=bindBody(*b,endpoint,solverBodies,status);
			if (!status.isOk()) { m_solveFailed=true; m_status=status; return; }
			m_bodies[slot].m_used=true;
		}
	btPhysXContactPairSettings defaults;
	defaults.m_enablePatchFriction = m_defaultPatchFriction;
	for (int i = 0; i < count; ++i)
	{
		btPersistentManifold& manifold = *manifolds[i];
		const btCollisionObject& a = *manifold.getBody0();
		const btCollisionObject& b = *manifold.getBody1();
		const int index = findChoice(&a, &b);
		if (!requestsTgs(manifold, index))
		{
			bulletManifolds.push_back(&manifold);
			continue;
		}
		const btPhysXContactFrame* sceneFrame = getSceneContactFrame(manifold);
		if (!sceneFrame && !supportedManifold(manifold))
		{
            if(d6s::active)d6s::reject(D6S_ENDPOINT);
			if (index >= 0 && m_status.isOk())
				m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "contact pair needs a Bullet endpoint or contact mode", i);
			bulletManifolds.push_back(&manifold);
			continue;
		}

		const btPhysXContactPairSettings& settings = index < 0 ? defaults : m_choices[index].m_settings;
		const bool reversed = index >= 0 && m_choices[index].m_objects[0] != &a;
		if (!manifold.getContactSolverCacheId())
		{
			if (++m_nextManifoldId == 0) ++m_nextManifoldId;
			manifold.setContactSolverCacheId(m_nextManifoldId);
		}
		btPhysXContactFrame frame;
		btConstraintStatus status;
		if (sceneFrame)
			frame = *sceneFrame;
		else
			status = buildManifoldFrame(manifold, settings, reversed, m_serial, manifold.getContactSolverCacheId(), frame);
		Block& block = m_blocks.expand();
		block.m_manifold = &manifold;
		block.m_manifoldId = manifold.getContactSolverCacheId();
		block.m_objects[0] = &a;
		block.m_objects[1] = &b;
		block.m_shapes[0] = a.getCollisionShape();
		block.m_shapes[1] = b.getCollisionShape();
		block.m_bodies[0] = block.m_bodies[1] = -1;
		if (status.isOk() && frame.m_input.m_points.size())
		{
			// Apply after contact modification and validation, on a fresh copy.
			// Native scene points and Bullet manifolds share this preparation.
			int response[2];
			contactDominance(a, b, response[0], response[1]);
			for (int i = 0; i < 2; ++i)
			{
				auto& endpoint = frame.m_input.m_endpoints[i];
				endpoint.m_inverseMassScale *= response[i];
				endpoint.m_inverseInertiaScale *= response[i];
			}
			block.m_bodies[0] = bindBody(a, frame.m_input.m_endpoints[0], solverBodies, status);
			if (status.isOk()) block.m_bodies[1] = bindBody(b, frame.m_input.m_endpoints[1], solverBodies, status);
			if (status.isOk())
			{
				Body& bodyA = m_bodies[block.m_bodies[0]];
				Body& bodyB = m_bodies[block.m_bodies[1]];
				const btPhysXTgsContactBody endpointA = bodyA.endpoint();
				const btPhysXTgsContactBody endpointB = bodyB.endpoint();
				const auto local=m_cpu.step(&a,&b,step);
				const int velocityIterations = local.m_iterations - local.m_positions;
				const bool patch=sceneFrame ? usesScenePatchFriction(manifold) : settings.m_enablePatchFriction;
                if(auto* call=d6s::active){
                    bool moving=false;
                    for(int p=0;p<frame.m_input.m_points.size();++p)
                        moving|=!frame.m_input.m_points[p].m_targetVelocity.isZero();
                    for(int p=0;p<manifold.getNumContacts();++p){
                        const auto& pt=manifold.getContactPoint(p);
                        moving|=pt.m_contactMotion1!=0 || pt.m_contactMotion2!=0;
                    }
                    call->bind(&block.m_solver,a,b,patch,moving);
                }
                if (patch)
				{
					const PatchHistory* previous = m_patchHistory.find(btHashPtr(&manifold));
					const bool sameShapes = previous && previous->m_shapes[0] == a.getCollisionShape() &&
						previous->m_shapes[1] == b.getCollisionShape();
					status = block.m_solver.preparePatch(frame, endpointA, endpointB, step.m_dt,
						local.m_positions, velocityIterations, sameShapes && !d6s::enabled(D6S_COLD) ? &previous->m_cache : 0);
					if (status.isOk()) block.m_patchFrame = frame;
				}
				else
					status = block.m_solver.prepareNormal(frame, endpointA, endpointB, step.m_dt, local.m_positions, velocityIterations);
				if (status.isOk()) bodyA.m_used = bodyB.m_used = true;
			}
		}
		if (!status.isOk())
		{
			if (m_status.isOk()) m_status = status;
			if(d6s::active)d6s::reject(D6S_ROUTE);
            if (!sceneFrame) bulletManifolds.push_back(&manifold);
			m_blocks.pop_back();
			continue;
		}
		if (m_cpu.enabled() && block.m_bodies[0]>=0)
			m_cpu.task(&a,&b,m_blocks.size()-1,true);
		++m_manifoldCount;
		m_normalRows += block.m_solver.getImpulses().size();
		const int torsionalRows = block.m_solver.getTorsionalImpulses().size();
		m_frictionRows += 2 * block.m_solver.getFrictionImpulses().size() + torsionalRows;
		m_torsionalRows += torsionalRows;
	}
	m_patchHistory.clear();
}

void btPhysXContactRouting::seedSolverVelocities(btAlignedObjectArray<btSolverBody>& solverBodies)
{
	for (int i = 0; i < m_bodies.size(); ++i)
	{
		Body& body = m_bodies[i];
		if (!body.m_used || body.m_seeded || body.m_solverIndex < 0) continue;
		body.m_seeded = true;
		const btPhysXTgsRigidBodySettings& settings = body.m_dynamicBody->getPhysXTgsRigidBodySettings();
		if (settings.m_maxLinearVelocity < 0 && settings.m_maxAngularVelocity < 0 &&
			body.m_dynamicBody->getLinearFactor() == btVector3(1, 1, 1) && body.m_dynamicBody->getAngularFactor() == btVector3(1, 1, 1)) continue;
		btSolverBody& solver = solverBodies[body.m_solverIndex];
		const btPhysXTgsRigidBodyState state = body.m_working.getState();
		solver.m_deltaLinearVelocity += state.m_linearVelocity - (solver.m_linearVelocity + solver.m_externalForceImpulse);
		solver.m_deltaAngularVelocity += state.m_angularVelocity - (solver.m_angularVelocity + solver.m_externalTorqueImpulse);
	}
}

btConstraintStatus btPhysXContactRouting::importSolverVelocities(const btAlignedObjectArray<btSolverBody>& solverBodies)
{
	for (int i = 0; i < m_bodies.size(); ++i)
	{
		Body& body = m_bodies[i];
		if (!body.m_used || body.m_solverIndex < 0) continue;
		const btSolverBody& solver = solverBodies[body.m_solverIndex];
		const btConstraintStatus status = body.m_working.setVelocities(solver.m_linearVelocity + solver.m_externalForceImpulse + solver.m_deltaLinearVelocity,
			solver.m_angularVelocity + solver.m_externalTorqueImpulse + solver.m_deltaAngularVelocity);
		if (!status.isOk()) return status;
	}
	return btConstraintStatus();
}

void btPhysXContactRouting::solveIteration(btAlignedObjectArray<btSolverBody>& solverBodies)
{
	if (m_solveFailed) return;
	seedSolverVelocities(solverBodies);
	btConstraintStatus status = importSolverVelocities(solverBodies);
	for (int i = 0; status.isOk() && i < m_blocks.size(); ++i)
	{
		Block& block = m_blocks[i];
		if (block.m_bodies[0] >= 0)
			status = block.m_solver.solveIteration(m_bodies[block.m_bodies[0]].rigid(), m_bodies[block.m_bodies[1]].rigid());
	}
	if (!status.isOk())
	{
		if (m_status.isOk()) m_status = status;
		m_solveFailed = true;
		return;
	}
	publishSolverVelocities(solverBodies);
}

void btPhysXContactRouting::publishSolverVelocities(btAlignedObjectArray<btSolverBody>& solverBodies) const
{
	for (int i = 0; i < m_bodies.size(); ++i)
	{
		const Body& body = m_bodies[i];
		if (!body.m_used || body.m_solverIndex < 0) continue;
		btSolverBody& solver = solverBodies[body.m_solverIndex];
		const btPhysXTgsRigidBodyState state = body.m_working.getState();
		solver.m_deltaLinearVelocity = state.m_linearVelocity - solver.m_linearVelocity - solver.m_externalForceImpulse;
		solver.m_deltaAngularVelocity = state.m_angularVelocity - solver.m_angularVelocity - solver.m_externalTorqueImpulse;
	}
}

btConstraintStatus btPhysXContactRouting::runCpuIteration(btAlignedObjectArray<btSolverBody>& pool, int iteration,
	const std::function<btConstraintStatus(int,const btPhysXTgsStep&)>& solveJoint,
	const std::function<btConstraintStatus()>& internal)
{
	if (m_solveFailed) return m_status;
	seedSolverVelocities(pool);
	btConstraintStatus status=importSolverVelocities(pool);
	if (!status.isOk()) return status;
	const bool last=m_cpu.settings().m_solveArticulationContactLast;
	if (last && internal) status=internal();
	// A tree is one conflicting endpoint. Its static descriptors remain
	// attached to the internal pass, outside the rigid partition stream.
	for (int pass=0; pass<2 && status.isOk(); ++pass)
	{
		if (pass==1 && !last && internal) status=internal();
		for (const auto& h : m_cpu.m_headers)
		{
			const auto& head=m_cpu.m_tasks[h.start];
			if (head.staticLink!=(pass==1)) continue;
			const auto& step=m_cpu.m_steps[head.batch];
			if (iteration>=step.m_iterations) continue;
			bool fourWide=h.count==4 && head.contact;
			if (fourWide)
			{
				int points=0;
				for (int lane=0; lane<4; ++lane)
				{
					const auto& block=m_blocks[m_cpu.m_tasks[h.start+lane].index];
					points+=block.m_solver.getImpulses().size();
					if (points>64 || block.m_patchFrame.m_torsionalPatchRadius!=0 ||
						block.m_patchFrame.m_minTorsionalPatchRadius!=0) fourWide=false;
				}
			}
			for (int lane=0; lane<h.count && status.isOk(); ++lane)
			{
				const auto& t=m_cpu.m_tasks[h.start+lane];
				if (!t.contact)
				{
					status=solveJoint(t.index,step);
					++m_cpu.m_stats.m_jointSweeps;
					continue;
				}
				Block& block=m_blocks[t.index];
				btPhysXCpuResidual* errors=nullptr;
				if (m_cpu.settings().m_enableSolverResidualReporting)
				{
					if (iteration+1==step.m_positions) errors=&m_cpu.m_stats.m_position;
					else if (iteration+1==step.m_iterations) errors=&m_cpu.m_stats.m_velocity;
				}
				status=block.m_solver.solveIteration(m_bodies[block.m_bodies[0]].rigid(),
					m_bodies[block.m_bodies[1]].rigid(),errors,fourWide);
				++m_cpu.m_stats.m_contactSweeps;
			}
			if (!status.isOk()) return status;
		}
	}
	if (!status.isOk()) return status;
	publishSolverVelocities(pool);
	advance(pool,iteration);
	return m_solveFailed ? m_status : btConstraintStatus();
}

void btPhysXContactRouting::advance(btAlignedObjectArray<btSolverBody>& solverBodies, int iteration)
{
	if (m_solveFailed) return;
	for (int i = 0; i < m_bodies.size(); ++i)
	{
		Body& body = m_bodies[i];
		if (!body.m_used || body.m_solverIndex < 0) continue;
		const auto step=m_cpu.step(body.m_object,nullptr,m_step);
		if (iteration>=step.m_positions) continue;
		const btConstraintStatus status = body.m_working.advance(step.m_positionDt);
		if (!status.isOk())
		{
			if (m_status.isOk()) m_status = status;
			m_solveFailed = true;
			return;
		}
		btSolverBody& solver = solverBodies[body.m_solverIndex];
		const btPhysXTgsRigidBodyState state = body.m_working.getState();
		solver.m_worldTransform = state.m_pose;
		btRigidBody& rigid = *body.m_dynamicBody;
		rigid.setLinearVelocity(state.m_linearVelocity);
		rigid.setAngularVelocity(state.m_angularVelocity);
		rigid.proceedToTransform(state.m_pose);
		rigid.setHitFraction(1);
		body.m_advanced = true;
	}
}

void btPhysXContactRouting::finish()
{
	for (int i = 0; i < m_blocks.size(); ++i)
	{
		Block& block = m_blocks[i];
		if (!block.m_manifold) continue;
		btPersistentManifold& manifold = *block.m_manifold;
		clearImpulses(manifold);
		const btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses = block.m_solver.getImpulses();
		const btPhysXContactFrame* sceneFrame = getSceneContactFrame(manifold);
		for (int j = 0; !m_solveFailed && j < impulses.size(); ++j)
		{
			const int source = impulses[j].m_sourceIndex;
			if (sceneFrame)
			{
				for (int i = 0; i < manifold.getNumContacts(); ++i)
					if (sceneFrame->m_sourceIndices[i] == source)
						manifold.getContactPoint(i).m_appliedImpulse = impulses[j].m_impulse;
			}
			else if (source < manifold.getNumContacts())
				manifold.getContactPoint(source).m_appliedImpulse = impulses[j].m_impulse;
		}
		if (!m_solveFailed && block.m_patchFrame.m_input.m_step)
		{
			const btConstraintStatus status = block.m_patchCache.commit(block.m_patchFrame, block.m_solver.getPatchStates());
			if (m_status.isOk()) m_status = status;
		}
	}
	for (int i = 0; i < m_bodies.size(); ++i)
		if (m_bodies[i].m_advanced)
		{
			btRigidBody& body = *m_bodies[i].m_dynamicBody;
			body.setCenterOfMassTransform(body.getWorldTransform());
		}
	m_completed = true;
}

const btAlignedObjectArray<btPhysXContactNormalImpulse>* btPhysXContactRouting::getNormalImpulses(const btPersistentManifold& manifold) const
{
	if (!m_completed || m_solveFailed) return 0;
	for (int i = 0; i < m_blocks.size(); ++i)
	{
		const Block& block = m_blocks[i];
		if (block.m_manifold == &manifold && block.m_manifoldId == manifold.getContactSolverCacheId())
			return &block.m_solver.getImpulses();
	}
	return 0;
}

const btPhysXContactRouting::Block* btPhysXContactRouting::findCompletedPatchBlock(const btPersistentManifold& manifold) const
{
	if (!m_completed || m_solveFailed) return 0;
	for (int i = 0; i < m_blocks.size(); ++i)
	{
		const Block& block = m_blocks[i];
		if (block.m_patchFrame.m_input.m_step && block.m_manifold == &manifold &&
			block.m_manifoldId == manifold.getContactSolverCacheId()) return &block;
	}
	return 0;
}

btConstraintStatus btPhysXContactRouting::saveScenePatchCache(const btPersistentManifold& manifold,
	btPhysXContactPatchCache& out) const
{
	const Block* block = findCompletedPatchBlock(manifold);
	if (!block || !getSceneContactFrame(manifold) || block->m_patchCache.m_step != m_serial)
		return invalid("save requires a completed scene PATCH pair");
	out = block->m_patchCache;
	return btConstraintStatus();
}

btConstraintStatus btPhysXContactRouting::restoreScenePatchCache(const btPersistentManifold& manifold,
	const btPhysXContactPatchCache& cache)
{
	if (sceneBusy() || m_serial || !cache.m_step || !usesScenePatchFriction(manifold))
		return invalid("restore scene patches before the first step on a rebuilt PATCH pair");
	const auto* frame = getSceneContactFrame(manifold);
	if (!frame || !frame->m_input.m_points.size() || !(frame->m_key == cache.m_key) ||
		getPairBackend(*manifold.getBody0(),*manifold.getBody1()) != BT_CONSTRAINT_BACKEND_PHYSX_TGS)
		return invalid("scene patch endpoints or revisions changed");
	PatchHistory seed = {{manifold.getBody0()->getCollisionShape(),manifold.getBody1()->getCollisionShape()},cache};
	// Rebase only the copy. The first preparation still checks material,
	// normal and anchor correlation and discards any incompatible patches.
	seed.m_cache.m_step = 0;
	m_patchHistory.insert(btHashPtr(&manifold),seed);
	return btConstraintStatus();
}

const btAlignedObjectArray<btPhysXContactFrictionImpulse>* btPhysXContactRouting::getFrictionImpulses(const btPersistentManifold& manifold) const
{
	const Block* block = findCompletedPatchBlock(manifold);
	return block ? &block->m_solver.getFrictionImpulses() : 0;
}

const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* btPhysXContactRouting::getTorsionalImpulses(const btPersistentManifold& manifold) const
{
	const Block* block = findCompletedPatchBlock(manifold);
	return block ? &block->m_solver.getTorsionalImpulses() : 0;
}

bool btPhysXContactRouting::advanced(const btRigidBody* body) const
{
	const int objectIndex = body->getWorldArrayIndex();
	if (objectIndex < 0 || objectIndex >= m_bodyIndices.size()) return false;
	const int index = m_bodyIndices[objectIndex];
	return index >= 0 && m_bodies[index].m_object == body && m_bodies[index].m_advanced;
}

bool btPhysXContactRouting::collectUnadvanced(const btAlignedObjectArray<btRigidBody*>& bodies,
	btAlignedObjectArray<btRigidBody*>& out) const
{
	bool hasAdvanced = false;
	for (int i = 0; i < m_bodies.size() && !hasAdvanced; ++i) hasAdvanced = m_bodies[i].m_advanced;
	if (!hasAdvanced) return false;
	out.reserve(bodies.size());
	for (int i = 0; i < bodies.size(); ++i)
		if (!advanced(bodies[i])) out.push_back(bodies[i]);
	return true;
}
