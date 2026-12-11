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
	const btVector3 unit(1, 1, 1);
	return body->getInvMass() > 0 && body->getLinearFactor() == unit && body->getAngularFactor() == unit &&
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

btConstraintStatus btPhysXContactRouting::setDefaultBackend(btConstraintSolverBackend backend, bool patchFriction)
{
	if (!validBackend(backend)) return invalid("invalid contact backend");
	const bool usePatch = backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS && patchFriction;
	if (backend == m_defaultBackend && usePatch == m_defaultPatchFriction) return btConstraintStatus();
	m_defaultBackend = backend;
	m_defaultPatchFriction = usePatch;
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
	if (!validBackend(backend) || &a == &b || !contains(a) || !contains(b))
		return invalid("contact backend requires two distinct objects in this world");
	if (backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS)
	{
		const bool continuous = m_world.getDispatchInfo().m_useContinuous;
		if ((!dynamic(a) && !dynamic(b)) || !supportedEndpoint(a, continuous) || !supportedEndpoint(b, continuous))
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
	const int index = findChoice(&a, &b);
	if (index < 0) return;
	m_choices.removeAtIndex(index);
	invalidatePairPatches(a, b);
	a.activate();
	b.activate();
}

void btPhysXContactRouting::invalidatePairPatches(const btCollisionObject& a, const btCollisionObject& b)
{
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
	m_patchHistory.clear();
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
	{
		initial.m_inverseMass = body->getInvMass();
		initial.m_inverseInertia = body->getInvInertiaDiagLocal();
		initial.m_linearVelocity = body->getLinearVelocity();
		initial.m_angularVelocity = body->getAngularVelocity();
	}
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
	m_bodies.reserve(count * 2);
	m_bodyIndices.resize(m_world.getNumCollisionObjects(), -1);
	m_blocks.reserve(count);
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
			block.m_bodies[0] = bindBody(a, frame.m_input.m_endpoints[0], solverBodies, status);
			if (status.isOk()) block.m_bodies[1] = bindBody(b, frame.m_input.m_endpoints[1], solverBodies, status);
			if (status.isOk())
			{
				Body& bodyA = m_bodies[block.m_bodies[0]];
				Body& bodyB = m_bodies[block.m_bodies[1]];
				const btPhysXTgsContactBody endpointA = bodyA.endpoint();
				const btPhysXTgsContactBody endpointB = bodyB.endpoint();
				const int velocityIterations = step.m_iterations - step.m_positions;
				if (sceneFrame ? usesScenePatchFriction(manifold) : settings.m_enablePatchFriction)
				{
					const PatchHistory* previous = m_patchHistory.find(btHashPtr(&manifold));
					const bool sameShapes = previous && previous->m_shapes[0] == a.getCollisionShape() &&
						previous->m_shapes[1] == b.getCollisionShape();
					status = block.m_solver.preparePatch(frame, endpointA, endpointB, step.m_dt,
						step.m_positions, velocityIterations, sameShapes ? &previous->m_cache : 0);
					if (status.isOk()) block.m_patchFrame = frame;
				}
				else
					status = block.m_solver.prepareNormal(frame, endpointA, endpointB, step.m_dt, step.m_positions, velocityIterations);
				if (status.isOk()) bodyA.m_used = bodyB.m_used = true;
			}
		}
		if (!status.isOk())
		{
			if (m_status.isOk()) m_status = status;
			if (!sceneFrame) bulletManifolds.push_back(&manifold);
			m_blocks.pop_back();
			continue;
		}
		++m_manifoldCount;
		m_normalRows += block.m_solver.getImpulses().size();
		const int torsionalRows = block.m_solver.getTorsionalImpulses().size();
		m_frictionRows += 2 * block.m_solver.getFrictionImpulses().size() + torsionalRows;
		m_torsionalRows += torsionalRows;
	}
	m_patchHistory.clear();
}

void btPhysXContactRouting::solveIteration(btAlignedObjectArray<btSolverBody>& solverBodies)
{
	if (m_solveFailed) return;
	btConstraintStatus status;
	for (int i = 0; status.isOk() && i < m_bodies.size(); ++i)
	{
		Body& body = m_bodies[i];
		if (!body.m_used || body.m_solverIndex < 0) continue;
		const btSolverBody& solver = solverBodies[body.m_solverIndex];
		status = body.m_working.setVelocities(solver.m_linearVelocity + solver.m_externalForceImpulse + solver.m_deltaLinearVelocity,
			solver.m_angularVelocity + solver.m_externalTorqueImpulse + solver.m_deltaAngularVelocity);
	}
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

void btPhysXContactRouting::advance(btAlignedObjectArray<btSolverBody>& solverBodies)
{
	if (m_solveFailed) return;
	for (int i = 0; i < m_bodies.size(); ++i)
	{
		Body& body = m_bodies[i];
		if (!body.m_used || body.m_solverIndex < 0) continue;
		const btConstraintStatus status = body.m_working.advance(m_step.m_positionDt);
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
