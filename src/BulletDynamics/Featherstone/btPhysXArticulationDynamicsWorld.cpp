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
	bool m_useWorldGravity;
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
		  m_useWorldGravity(useWorldGravity)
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

	btConstraintStatus prepare(btScalar dt, const btVector3& gravity)
	{
		btPhysXArticulationTgsInput input = m_input;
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
	: btMultiBodyDynamicsWorld(dispatcher, pairCache, &solver, configuration), m_hybridSolver(solver), m_stepping(false)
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

int btPhysXArticulationDynamicsWorld::stepSimulation(btScalar timeStep, int maxSubSteps, btScalar fixedTimeStep)
{
	if (m_stepping) return 0;
	m_status = btConstraintStatus();
	if (m_articulations.size())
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
	if (m_articulations.size() == 0)
	{
		btMultiBodyDynamicsWorld::solveConstraints(info);
		return;
	}
	BT_PROFILE("btPhysXArticulationDynamicsWorld::solveConstraints");

	if (m_constraintSolver != &m_hybridSolver || m_solverMultiBodyIslandCallback->m_solver != &m_hybridSolver ||
		m_hybridSolver.m_world)
		m_status = stale("the hybrid world requires its available articulation constraint solver");

	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		m_status = m_articulations[i]->prepare(info.m_timeStep, m_gravity);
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

void btPhysXArticulationDynamicsWorld::startArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = m_articulations[i]->m_tgs.startIteration();
}

void btPhysXArticulationDynamicsWorld::endArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		if (m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = m_articulations[i]->m_tgs.endIteration();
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

btScalar btPhysXArticulationConstraintSolver::solveGroupCacheFriendlyIterations(btCollisionObject** bodies, int numBodies,
	btPersistentManifold** manifolds, int numManifolds, btTypedConstraint** constraints, int numConstraints,
	const btContactSolverInfo& info, btIDebugDraw* debugDrawer)
{
	if (!m_world)
		return btMultiBodyConstraintSolver::solveGroupCacheFriendlyIterations(
			bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);

	m_world->importSolverDeltas(m_data.m_deltaVelocities, true);
	solveGroupCacheFriendlySplitImpulseIterations(
		bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);
	const int numBulletIterations = btMax(info.m_numIterations, m_maxOverrideNumSolverIterations);
	m_leastSquaresResidual = 0;
	int bulletSweeps = 0;
	for (int iteration = 0; m_world->m_status.isOk() &&
		(iteration < numBulletIterations || m_world->hasPendingArticulationIterations()); ++iteration)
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
		m_world->endArticulationIterations();
	}
	m_analyticsData.m_numSolverCalls++;
	m_analyticsData.m_numIterationsUsed = bulletSweeps;
	m_analyticsData.m_numBodies = numBodies;
	m_analyticsData.m_numContactManifolds = numManifolds;
	m_analyticsData.m_remainingLeastSquaresResidual = m_leastSquaresResidual;
	return 0;
}
