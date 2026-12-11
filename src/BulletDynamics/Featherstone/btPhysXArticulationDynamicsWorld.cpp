/* Bullet CPU articulation hybrid world extension. Bullet zlib license. */
#include "btPhysXArticulationDynamicsWorld.h"
#include "btMultiBodyLinkCollider.h"
#include "LinearMath/btQuickprof.h"
#include <climits>

namespace
{
btConstraintStatus invalid(const char* message, int index = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

btConstraintStatus missing()
{
	return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE, "articulation is not registered in this world");
}

btConstraintStatus stale(const char* message)
{
	return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, message);
}

btVector3 readVector(const btScalar* values)
{
	return btVector3(values[0], values[1], values[2]);
}

btScalar generalizedVelocity(const btPhysXArticulationState& state, int index)
{
	if (index < 3) return state.m_rootAngularVelocity[index];
	if (index < 6) return state.m_rootLinearVelocity[index - 3];
	return state.m_jointVelocity[index - 6];
}
}

struct btPhysXArticulationDynamicsWorld::Binding : public btMultiBody
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btPhysXArticulation& m_tree;
	const uint64_t m_definitionVersion;
	btPhysXArticulationTgsInput m_input;
	bool m_useWorldGravity, m_useContactStep;
	btAlignedObjectArray<btMultiBodyLinkCollider*> m_colliders;
	btPhysXArticulationTgs m_tgs;
	mutable btConstraintStatus m_responseStatus;
	mutable btAlignedObjectArray<btScalar> m_jointImpulse;
	mutable btPhysXArticulationVelocityDelta m_responseDelta;
	btAlignedObjectArray<btScalar> m_jointDelta;

	Binding(btPhysXArticulation& tree, const btPhysXArticulationTgsInput& input, bool useWorldGravity)
		: btMultiBody(tree.getLinkCount() - 1, tree.getLink(0)->m_mass, tree.getLink(0)->m_inertia,
			  tree.hasFixedBase(), false),
		  m_tree(tree), m_definitionVersion(tree.getDefinitionVersion()), m_input(input),
		  m_useWorldGravity(useWorldGravity), m_useContactStep(false)
	{
		setHasSelfCollision(false);
		for (int i = 1; i < tree.getLinkCount(); ++i)
		{
			const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
			const btPhysXArticulationJointData& joint = *tree.getInboundJoint(i);
			const btQuaternion parentToChild = joint.m_childComPose.getRotation() * joint.m_parentComPose.getRotation().inverse();
			const btVector3& parentOffset = joint.m_parentComPose.getOrigin();
			const btVector3 childOffset = -joint.m_childComPose.getOrigin();
			switch (link.m_jointType)
			{
			case BT_CONSTRAINT_ART_FIXED:
				setupFixed(i - 1, link.m_mass, link.m_inertia, link.m_parentIndex - 1, parentToChild, parentOffset, childOffset);
				break;
			case BT_CONSTRAINT_ART_PRISMATIC:
				setupPrismatic(i - 1, link.m_mass, link.m_inertia, link.m_parentIndex - 1, parentToChild,
					tree.getDof(joint.m_dofOffset)->m_axisInChildCom, parentOffset, childOffset, false);
				break;
			case BT_CONSTRAINT_ART_REVOLUTE:
			case BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED:
				setupRevolute(i - 1, link.m_mass, link.m_inertia, link.m_parentIndex - 1, parentToChild,
					tree.getDof(joint.m_dofOffset)->m_axisInChildCom, parentOffset, childOffset, false);
				break;
			case BT_CONSTRAINT_ART_SPHERICAL:
			{
				btVector3 axes[3];
				for (int d = 0; d < joint.m_dofCount; ++d)
					axes[d] = tree.getDof(joint.m_dofOffset + d)->m_axisInChildCom;
				setupSphericalWithAxes(i - 1, link.m_mass, link.m_inertia, link.m_parentIndex - 1, parentToChild,
					parentOffset, childOffset, false, axes, joint.m_dofCount);
				break;
			}
			}
		}
		finalizeMultiDof();
		btAssert(getNumDofs() == tree.getDofCount());
		m_jointImpulse.resize(getNumDofs());
		m_jointDelta.resize(getNumDofs());
	}

	bool hasExternalVelocityResponse() const override { return true; }

	void calcAccelerationDeltasMultiDof(const btScalar* force, btScalar* output,
		btAlignedObjectArray<btScalar>&, btAlignedObjectArray<btVector3>&) const override
	{
		if (m_responseStatus.isOk())
		{
			for (int i = 0; i < getNumDofs(); ++i) m_jointImpulse[i] = force[i + 6];
			if (m_tgs.getPhase() == btPhysXArticulationTgs::Idle)
				m_responseStatus = stale("mixed constraint queried an unprepared articulation");
			else
				m_responseStatus = m_tgs.getResponse().computeGeneralizedImpulseResponse(
					btSpatialForceVector(readVector(force), readVector(force + 3)), m_jointImpulse, m_responseDelta);
		}
		if (!m_responseStatus.isOk())
		{
			for (int i = 0; i < 6 + getNumDofs(); ++i) output[i] = 0;
			return;
		}
		const btSpatialMotionVector& root = m_responseDelta.m_links[0];
		for (int i = 0; i < 3; ++i)
		{
			output[i] = root.getAngular()[i];
			output[i + 3] = root.getLinear()[i];
		}
		for (int i = 0; i < getNumDofs(); ++i) output[i + 6] = m_responseDelta.m_joints[i];
	}

	void setVelocities(const btPhysXArticulationState& state)
	{
		setBaseOmega(hasFixedBase() ? btVector3(0, 0, 0) : state.m_rootAngularVelocity);
		setBaseVel(hasFixedBase() ? btVector3(0, 0, 0) : state.m_rootLinearVelocity);
		for (int i = 0; i < getNumLinks(); ++i)
		{
			const btPhysXArticulationJointData& joint = *m_tree.getInboundJoint(i + 1);
			if (joint.m_dofCount) setJointVelMultiDof(i, &state.m_jointVelocity[joint.m_dofOffset]);
		}
	}

	void setPositions(const btPhysXArticulationState& state)
	{
		for (int i = 0; i < getNumLinks(); ++i)
		{
			const btPhysXArticulationJointData& joint = *m_tree.getInboundJoint(i + 1);
			if (!joint.m_dofCount) continue;
			if (m_tree.getLink(i + 1)->m_jointType == BT_CONSTRAINT_ART_SPHERICAL)
			{
				const btQuaternion jointToCom = joint.m_childComPose.getRotation();
				const btQuaternion q = (jointToCom * m_tree.getJointRotation(i + 1, state) * jointToCom.inverse()).normalized();
				const btScalar position[] = {q.x(), q.y(), q.z(), q.w()};
				setJointPosMultiDof(i, position);
			}
			else
				setJointPos(i, state.m_jointPosition[joint.m_dofOffset]);
		}
	}

	btConstraintStatus prepare(btScalar dt, const btVector3& gravity, const btPhysXTgsStep& contactStep)
	{
		btPhysXArticulationTgsInput input = m_input;
		if (m_useContactStep)
		{
			input.m_positionIterations = contactStep.m_positions;
			input.m_velocityIterations = contactStep.m_iterations - contactStep.m_positions;
		}
		if (m_useWorldGravity) input.m_gravity = gravity;
		if (input.m_linkForces.size() == 0) input.m_linkForces.resize(m_tree.getLinkCount());
		input.m_linkForces[0] += btSpatialForceVector(getBaseTorque(), getBaseForce());
		for (int i = 0; i < getNumLinks(); ++i)
			input.m_linkForces[i + 1] += btSpatialForceVector(getLinkTorque(i), getLinkForce(i));
		if (input.m_jointForces.size() == 0) input.m_jointForces.resize(getNumDofs(), btScalar(0));
		for (int i = 0; i < getNumLinks(); ++i)
		{
			const btPhysXArticulationJointData& joint = *m_tree.getInboundJoint(i + 1);
			for (int d = 0; d < joint.m_dofCount; ++d)
				input.m_jointForces[joint.m_dofOffset + d] += getJointTorqueMultiDof(i)[d];
		}
		m_responseStatus = btConstraintStatus();
		setCompanionId(-1);
		clearConstraintForces();
		return m_tgs.begin(m_tree, dt, input);
	}
};

btPhysXArticulationDynamicsWorld::btPhysXArticulationDynamicsWorld(btDispatcher* dispatcher,
	btBroadphaseInterface* pairCache, btPhysXArticulationConstraintSolver& solver, btCollisionConfiguration* configuration)
	: btMultiBodyDynamicsWorld(dispatcher, pairCache, &solver, configuration), m_hybridSolver(solver),
	  m_contactRouting(*this, this), m_contactPositionIterations(4), m_contactVelocityIterations(1), m_stepping(false)
{
}

btPhysXArticulationDynamicsWorld::~btPhysXArticulationDynamicsWorld()
{
	while (m_articulations.size()) remove(*m_articulations[m_articulations.size() - 1]);
}

btPhysXArticulationDynamicsWorld::Binding* btPhysXArticulationDynamicsWorld::find(const btPhysXArticulation& tree) const
{
	for (int i = 0; i < m_articulations.size(); ++i)
		if (&m_articulations[i]->m_tree == &tree) return m_articulations[i];
	return 0;
}

btPhysXArticulationDynamicsWorld::Binding* btPhysXArticulationDynamicsWorld::findContactBinding(const btCollisionObject& object, int& link) const
{
	const btMultiBodyLinkCollider* collider = btMultiBodyLinkCollider::upcast(&object);
	if (!collider) return 0;
	link = collider->m_link + 1;
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding* binding = m_articulations[i];
		if (binding == collider->m_multiBody && link >= 0 && link < binding->m_colliders.size() && binding->m_colliders[link] == collider)
			return binding;
	}
	return 0;
}

btPhysXArticulationTgs* btPhysXArticulationDynamicsWorld::contactTree(const btCollisionObject& object, int& link, uint64_t& treeId) const
{
	Binding* binding = findContactBinding(object, link);
	if (!binding) return 0;
	treeId = binding->m_tree.getId();
	return &binding->m_tgs;
}

void btPhysXArticulationDynamicsWorld::configureContactStep(btScalar timeStep)
{
	int positions = m_contactPositionIterations, velocities = m_contactVelocityIterations;
	for (int i = 0; i < m_articulations.size(); ++i) m_articulations[i]->m_useContactStep = false;
	// Extended contacts and their participating trees advance at the same rate.
	// Counts outside the tree contract can still be used by rigid-only blocks.
	if (positions <= 255 && velocities <= 255 && m_contactRouting.hasRequests() && m_articulations.size())
	{
		btDispatcher& dispatcher = *getDispatcher();
		for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
		{
			const btPersistentManifold& manifold = *dispatcher.getManifoldByIndexInternal(i);
			const int choice = m_contactRouting.findChoice(manifold.getBody0(), manifold.getBody1());
			if (!m_contactRouting.requestsTgs(manifold, choice) || !m_contactRouting.supportedManifold(manifold)) continue;
			int link;
			Binding* bindings[] = {findContactBinding(*manifold.getBody0(), link), findContactBinding(*manifold.getBody1(), link)};
			for (int endpoint = 0; endpoint < 2; ++endpoint)
				if (bindings[endpoint])
				{
					Binding& binding = *bindings[endpoint];
					binding.m_useContactStep = true;
					positions = btMax(positions, binding.m_input.m_positionIterations);
					velocities = btMax(velocities, binding.m_input.m_velocityIterations);
				}
		}
	}
	m_contactRouting.m_step = btPhysXTgsStep(timeStep, positions, velocities);
}

btConstraintStatus btPhysXArticulationDynamicsWorld::addArticulation(btPhysXArticulation& tree,
	const btPhysXArticulationTgsInput& input, bool useWorldGravity)
{
	if (m_stepping) return stale("change articulation registration between steps");
	for (int i = 0; i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tree.getId() == tree.getId() || &m_articulations[i]->m_tree == &tree)
			return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID, "articulation ID is already registered");
	btConstraintStatus status = btPhysXArticulationTgs::validateInput(tree, input);
	if (!status.isOk()) return status;
	btPhysXArticulationResponse response;
	status = response.prepare(tree, input.m_armature);
	if (!status.isOk()) return status;

	Binding* binding = new Binding(tree, input, useWorldGravity);
	btAlignedObjectArray<bool> movable;
	movable.push_back(!tree.hasFixedBase());
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		if (i > 0)
			movable.push_back(movable[tree.getLink(i)->m_parentIndex] || tree.getInboundJoint(i)->m_dofCount != 0);
		btMultiBodyLinkCollider* collider = new btMultiBodyLinkCollider(binding, i - 1);
		collider->setCollisionShape(&m_emptyShape);
		if (!movable[i]) collider->setCollisionFlags(collider->getCollisionFlags() | btCollisionObject::CF_STATIC_OBJECT);
		collider->setActivationState(movable[i] ? DISABLE_DEACTIVATION : ISLAND_SLEEPING);
		collider->setWorldTransform(tree.getLinkState(i)->m_comWorld);
		collider->setInterpolationWorldTransform(collider->getWorldTransform());
		binding->m_colliders.push_back(collider);
		if (i == 0)
			binding->setBaseCollider(collider);
		else
			binding->getLink(i - 1).m_collider = collider;
		addCollisionObject(collider, btBroadphaseProxy::DefaultFilter, 0);
	}
	m_articulations.push_back(binding);
	sync(*binding);
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setArticulationInput(const btPhysXArticulation& tree,
	const btPhysXArticulationTgsInput& input, bool useWorldGravity)
{
	if (m_stepping) return stale("set articulation input between steps");
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (binding->m_definitionVersion != tree.getDefinitionVersion()) return stale("articulation definition changed");
	btConstraintStatus status = btPhysXArticulationTgs::validateInput(tree, input);
	if (!status.isOk()) return status;
	btPhysXArticulationResponse response;
	status = response.prepare(tree, input.m_armature);
	if (!status.isOk()) return status;
	binding->m_input = input;
	binding->m_useWorldGravity = useWorldGravity;
	return btConstraintStatus();
}

void btPhysXArticulationDynamicsWorld::remove(Binding& binding)
{
	for (int i = m_multiBodyConstraints.size() - 1; i >= 0; --i)
	{
		btMultiBodyConstraint* constraint = m_multiBodyConstraints[i];
		if (constraint->getMultiBodyA() == &binding || constraint->getMultiBodyB() == &binding)
			removeMultiBodyConstraint(constraint);
	}
	for (int i = 0; i < binding.m_colliders.size(); ++i)
	{
		btMultiBodyLinkCollider* collider = binding.m_colliders[i];
		removeCollisionObject(collider);
		delete collider;
	}
	m_articulations.remove(&binding);
	delete &binding;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::removeArticulation(const btPhysXArticulation& tree)
{
	if (m_stepping) return stale("change articulation registration between steps");
	Binding* binding = find(tree);
	if (!binding) return missing();
	remove(*binding);
	return btConstraintStatus();
}

btMultiBody* btPhysXArticulationDynamicsWorld::getArticulationView(const btPhysXArticulation& tree)
{
	return find(tree);
}

btMultiBodyLinkCollider* btPhysXArticulationDynamicsWorld::getLinkCollider(const btPhysXArticulation& tree, int link)
{
	Binding* binding = find(tree);
	return binding && link >= 0 && link < binding->m_colliders.size() ? binding->m_colliders[link] : 0;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setArticulationSelfCollision(const btPhysXArticulation& tree, bool enabled)
{
	if (m_stepping) return stale("set articulation self-collision between steps");
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (binding->m_definitionVersion != tree.getDefinitionVersion()) return stale("articulation definition changed");
	if (binding->hasSelfCollision() == enabled) return btConstraintStatus();
	binding->setHasSelfCollision(enabled);
	for (int i = 0; i < binding->m_colliders.size(); ++i)
		if (btBroadphaseProxy* proxy = binding->m_colliders[i]->getBroadphaseHandle())
			getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(proxy, getDispatcher());
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setLinkCollisionShape(const btPhysXArticulation& tree,
	int link, btCollisionShape* shape, int group, int mask)
{
	if (m_stepping) return stale("set articulation collision shapes between steps");
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (binding->m_definitionVersion != tree.getDefinitionVersion()) return stale("articulation definition changed");
	btMultiBodyLinkCollider* collider = getLinkCollider(tree, link);
	if (!collider) return invalid("articulation link is out of range", link);
	removeCollisionObject(collider);
	collider->setCollisionShape(shape ? shape : &m_emptyShape);
	collider->setWorldTransform(tree.getLinkState(link)->m_comWorld);
	collider->setInterpolationWorldTransform(collider->getWorldTransform());
	addCollisionObject(collider, group, shape ? mask : 0);
	return btConstraintStatus();
}

void btPhysXArticulationDynamicsWorld::addMultiBody(btMultiBody* body, int group, int mask)
{
	if (!body->hasExternalVelocityResponse()) btMultiBodyDynamicsWorld::addMultiBody(body, group, mask);
}

void btPhysXArticulationDynamicsWorld::removeMultiBody(btMultiBody* body)
{
	for (int i = 0; i < m_articulations.size(); ++i)
		if (m_articulations[i] == body)
		{
			if (!m_stepping) remove(*m_articulations[i]);
			return;
		}
	btMultiBodyDynamicsWorld::removeMultiBody(body);
}

void btPhysXArticulationDynamicsWorld::addMultiBodyConstraint(btMultiBodyConstraint* constraint)
{
	const int type = constraint->getConstraintType();
	const btMultiBody* body = constraint->getMultiBodyA();
	if (body && body->hasExternalVelocityResponse())
	{
		const bool spherical = type == MULTIBODY_CONSTRAINT_SPHERICAL_MOTOR || type == MULTIBODY_CONSTRAINT_SPHERICAL_LIMIT;
		const bool scalar = type == MULTIBODY_CONSTRAINT_1DOF_JOINT_MOTOR || type == MULTIBODY_CONSTRAINT_LIMIT;
		const int link = constraint->getLinkA();
		const bool scalarPosition = link >= 0 && link < body->getNumLinks() && body->getLink(link).m_posVarCount == 1;
		if (spherical || (scalar && !scalarPosition))
		{
			m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "Bullet motor or limit requires a supported joint coordinate");
			return;
		}
	}
	btMultiBodyDynamicsWorld::addMultiBodyConstraint(constraint);
}

void btPhysXArticulationDynamicsWorld::clearForces()
{
	btMultiBodyDynamicsWorld::clearForces();
	for (int i = 0; i < m_articulations.size(); ++i)
		m_articulations[i]->clearForcesAndTorques();
}

void btPhysXArticulationDynamicsWorld::serialize(btSerializer* serializer)
{
	m_status = btConstraintStatus();
	if (m_articulations.size())
	{
		m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "serialize articulation state and mixed scene bindings separately");
		return;
	}
	btMultiBodyDynamicsWorld::serialize(serializer);
}

void btPhysXArticulationDynamicsWorld::sync(Binding& binding)
{
	const btPhysXArticulation& tree = binding.m_tree;
	binding.setBaseWorldTransform(tree.getLinkState(0)->m_comWorld);
	binding.setPositions(tree.getState());
	binding.setVelocities(tree.getState());
	binding.forwardKinematics(m_scratch_world_to_local, m_scratch_local_origin);
	for (int i = 0; i < binding.m_colliders.size(); ++i)
	{
		btMultiBodyLinkCollider* collider = binding.m_colliders[i];
		collider->setWorldTransform(tree.getLinkState(i)->m_comWorld);
		collider->setInterpolationWorldTransform(collider->getWorldTransform());
		updateSingleAabb(collider);
	}
}

void btPhysXArticulationDynamicsWorld::removeCollisionObject(btCollisionObject* object)
{
	if (!btRigidBody::upcast(object)) m_contactRouting.removeObject(object);
	btMultiBodyDynamicsWorld::removeCollisionObject(object);
}

void btPhysXArticulationDynamicsWorld::removeRigidBody(btRigidBody* body)
{
	m_contactRouting.removeObject(body);
	btMultiBodyDynamicsWorld::removeRigidBody(body);
}

void btPhysXArticulationDynamicsWorld::performDiscreteCollisionDetection()
{
	m_contactRouting.performCollisionDetection();
}

bool btPhysXArticulationDynamicsWorld::getContactVelocity(const btCollisionObject& object, btVector3& linear, btVector3& angular) const
{
	int link;
	const Binding* binding = findContactBinding(object, link);
	if (!binding) return false;
	const btPhysXArticulationLinkState& state = *binding->m_tree.getLinkState(link);
	linear = state.m_linearVelocity;
	angular = state.m_angularVelocity;
	return true;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setContactTgsIterations(int positions, int velocities)
{
	if (m_stepping || !btPhysXTgsValidIterationCounts(positions, velocities))
		return invalid("invalid contact TGS iteration count or active step");
	m_contactPositionIterations = positions;
	m_contactVelocityIterations = velocities;
	return btConstraintStatus();
}

int btPhysXArticulationDynamicsWorld::stepSimulation(btScalar timeStep, int maxSubSteps, btScalar fixedTimeStep)
{
	if (m_stepping) return 0;
	m_status = btConstraintStatus();
	m_contactRouting.m_status = btConstraintStatus();
	if (m_articulations.size() || m_contactRouting.hasRequests())
	{
		if (!btConstraintScalarFinite(timeStep) || timeStep < 0 || maxSubSteps < 0 ||
			(maxSubSteps && (!btConstraintScalarFinite(fixedTimeStep) || fixedTimeStep <= 0)))
			m_status = invalid("invalid hybrid world time step");
		if (m_constraintSolver != &m_hybridSolver || m_solverMultiBodyIslandCallback->m_solver != &m_hybridSolver ||
			m_hybridSolver.m_world)
			m_status = stale("the hybrid world requires its available articulation constraint solver");
		for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
			if (m_articulations[i]->m_definitionVersion != m_articulations[i]->m_tree.getDefinitionVersion())
				m_status = stale("articulation definition replaced while registered");
		if (!m_status.isOk()) return 0;
	}
	m_stepping = true;
	const int steps = btMultiBodyDynamicsWorld::stepSimulation(timeStep, maxSubSteps, fixedTimeStep);
	m_stepping = false;
	return steps;
}

void btPhysXArticulationDynamicsWorld::predictUnconstraintMotion(btScalar timeStep)
{
	m_contactRouting.beginStep();
	btMultiBodyDynamicsWorld::predictUnconstraintMotion(timeStep);
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
	{
		Binding& binding = *m_articulations[i];
		if (binding.m_definitionVersion != binding.m_tree.getDefinitionVersion())
		{
			m_status = stale("articulation definition replaced before collision detection");
			break;
		}
		sync(binding);
	}
}

void btPhysXArticulationDynamicsWorld::solveConstraints(btContactSolverInfo& info)
{
	if (m_articulations.size() == 0 && !m_contactRouting.hasRequestedManifold())
	{
		btMultiBodyDynamicsWorld::solveConstraints(info);
		return;
	}
	BT_PROFILE("btPhysXArticulationDynamicsWorld::solveConstraints");

	if (m_constraintSolver != &m_hybridSolver || m_solverMultiBodyIslandCallback->m_solver != &m_hybridSolver ||
		m_hybridSolver.m_world)
		m_status = stale("the hybrid world requires its available articulation constraint solver");

	configureContactStep(info.m_timeStep);
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		m_status = m_articulations[i]->prepare(info.m_timeStep, m_gravity, m_contactRouting.m_step);
	startArticulationIterations();
	if (m_status.isOk())
	{
		for (int i = 0; i < m_articulations.size(); ++i)
			m_articulations[i]->setVelocities(m_articulations[i]->m_tgs.getWorkingState());

		solveExternalForces(info);
		// Collect the usual active islands and manifold filtering into one batch.
		// Row sweeps must see the common velocity of a tree across all islands.
		const bool split = m_islandManager->getSplitIslands();
		const int batchSize = info.m_minimumSolverBatchSize;
		m_islandManager->setSplitIslands(true);
		info.m_minimumSolverBatchSize = INT_MAX;
		buildIslands();
		info.m_minimumSolverBatchSize = batchSize;
		m_islandManager->setSplitIslands(split);
		m_hybridSolver.m_world = this;
		solveInternalConstraints(info);
		m_hybridSolver.m_world = 0;
		m_contactRouting.finish();
	}

	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = stale("articulation state changed during mixed solve");

	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding& binding = *m_articulations[i];
		if (m_status.isOk()) m_status = binding.m_tgs.finish();
		binding.m_tgs.cancel();
		if (binding.m_definitionVersion == binding.m_tree.getDefinitionVersion()) sync(binding);
	}
}

void btPhysXArticulationDynamicsWorld::integrateTransforms(btScalar timeStep)
{
	btAlignedObjectArray<btRigidBody*> bulletBodies;
	if (m_contactRouting.collectUnadvanced(m_nonStaticRigidBodies, bulletBodies))
	{
		integrateRigidBodyTransforms(bulletBodies, timeStep);
		integrateMultiBodyTransforms(timeStep);
	}
	else
		btMultiBodyDynamicsWorld::integrateTransforms(timeStep);
}

void btPhysXArticulationDynamicsWorld::startArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = m_articulations[i]->m_tgs.startIteration();
}

void btPhysXArticulationDynamicsWorld::endArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
	{
		btPhysXArticulationTgs& tgs = m_articulations[i]->m_tgs;
		m_status = tgs.getPhase() == btPhysXArticulationTgs::Writeback ? tgs.endExternalSweep() : tgs.endIteration();
	}
}

bool btPhysXArticulationDynamicsWorld::hasPendingArticulationIterations() const
{
	for (int i = 0; i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback) return true;
	return false;
}

void btPhysXArticulationDynamicsWorld::publishSolverVelocities(btAlignedObjectArray<btScalar>& deltas) const
{
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		const Binding& binding = *m_articulations[i];
		const int first = binding.getCompanionId();
		if (first < 0) continue;
		const btPhysXArticulationState& state = binding.m_tgs.getWorkingState();
		const btScalar* baseline = binding.getVelocityVector();
		for (int j = 0; j < 6 + binding.getNumDofs(); ++j)
			deltas[first + j] = generalizedVelocity(state, j) - baseline[j];
	}
}

void btPhysXArticulationDynamicsWorld::importSolverDeltas(const btAlignedObjectArray<btScalar>& deltas, bool warmStart)
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
	{
		Binding& binding = *m_articulations[i];
		m_status = binding.m_responseStatus;
		const int first = binding.getCompanionId();
		if (first < 0 || !m_status.isOk()) continue;
		const btPhysXArticulationState& state = binding.m_tgs.getWorkingState();
		const btScalar* baseline = binding.getVelocityVector();
		btScalar root[6];
		bool changed = false;
		for (int j = 0; j < 6 + binding.getNumDofs(); ++j)
		{
			const btScalar previouslyPublished = warmStart ? btScalar(0) : generalizedVelocity(state, j) - baseline[j];
			const btScalar change = deltas[first + j] - previouslyPublished;
			if (j < 6)
				root[j] = change;
			else
				binding.m_jointDelta[j - 6] = change;
			changed = changed || change != 0;
		}
		if (changed)
			m_status = binding.m_tgs.applyPreparedVelocityDelta(
				btSpatialMotionVector(readVector(root), readVector(root + 3)), binding.m_jointDelta);
	}
}

void btPhysXArticulationConstraintSolver::convertContacts(btPersistentManifold** manifolds, int count,
	const btContactSolverInfo& info)
{
	if (m_world && m_world->m_contactRouting.hasRequests())
	{
		btAlignedObjectArray<btPersistentManifold*> bulletManifolds;
		btPhysXContactRouting& contacts = m_world->m_contactRouting;
		contacts.prepareManifolds(manifolds, count, m_tmpSolverBodyPool, contacts.m_step, bulletManifolds);
		btMultiBodyConstraintSolver::convertContacts(bulletManifolds.size() ? &bulletManifolds[0] : 0,
			bulletManifolds.size(), info);
	}
	else
		btMultiBodyConstraintSolver::convertContacts(manifolds, count, info);
}

btScalar btPhysXArticulationConstraintSolver::solveGroupCacheFriendlyIterations(btCollisionObject** bodies, int numBodies,
	btPersistentManifold** manifolds, int numManifolds, btTypedConstraint** constraints, int numConstraints,
	const btContactSolverInfo& info, btIDebugDraw* debugDrawer)
{
	if (!m_world || (!m_world->m_articulations.size() && !m_world->m_contactRouting.getPreparedNormalRowCount()))
		return btMultiBodyConstraintSolver::solveGroupCacheFriendlyIterations(
			bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);

	btPhysXContactRouting& contacts = m_world->m_contactRouting;
	const int contactIterations = contacts.getPreparedNormalRowCount() ? contacts.m_step.m_iterations : 0;
	m_world->importSolverDeltas(m_data.m_deltaVelocities, true);
	solveGroupCacheFriendlySplitImpulseIterations(
		bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);
	const int numBulletIterations = btMax(info.m_numIterations, m_maxOverrideNumSolverIterations);
	m_leastSquaresResidual = 0;
	int bulletSweeps = 0;
	for (int iteration = 0; m_world->m_status.isOk() &&
		(iteration < numBulletIterations || iteration < contactIterations || m_world->hasPendingArticulationIterations()); ++iteration)
	{
		if (iteration > 0) m_world->startArticulationIterations();
		if (iteration < numBulletIterations && m_world->m_status.isOk())
		{
			m_world->publishSolverVelocities(m_data.m_deltaVelocities);
			m_leastSquaresResidual = solveSingleIteration(
				iteration, bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);
			++bulletSweeps;
			m_world->importSolverDeltas(m_data.m_deltaVelocities, false);
		}
		if (iteration < contactIterations && m_world->m_status.isOk())
		{
			contacts.solveIteration(m_tmpSolverBodyPool);
			if (contacts.m_step.isPositionIteration(iteration)) contacts.advance(m_tmpSolverBodyPool);
			if (contacts.m_solveFailed) m_world->m_status = contacts.m_status;
		}
		m_world->endArticulationIterations();
	}
	m_analyticsData.m_numSolverCalls++;
	m_analyticsData.m_numIterationsUsed = bulletSweeps;
	m_analyticsData.m_numBodies = numBodies;
	m_analyticsData.m_numContactManifolds = numManifolds;
	m_analyticsData.m_remainingLeastSquaresResidual = m_leastSquaresResidual;
	return 0;
}
