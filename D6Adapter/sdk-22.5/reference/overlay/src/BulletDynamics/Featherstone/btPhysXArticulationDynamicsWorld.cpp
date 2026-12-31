/* Bullet CPU articulation hybrid world extension. Bullet zlib license. */
#include "btPhysXArticulationDynamicsWorld.h"
#include "btPhysXArticulationDynamics.h"
#include "btMultiBodyLinkCollider.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletDynamics/ConstraintSolver/btPhysXExtendedJointTgs.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/Dynamics/btPhysXTgsRigidJointBlock.h"
#include "LinearMath/btQuickprof.h"
#include <climits>
#include <memory>
#include <vector>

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
	uint64_t m_frameVersion = 0;
	btPhysXArticulationTgsInput m_input;
	bool m_useWorldGravity, m_useContactStep;
	btAlignedObjectArray<btMultiBodyLinkCollider*> m_colliders;
	btAlignedObjectArray<btRigidBody*> m_views;
	// Keep caller-owned shapes fixed to the actor when the solver COM moves.
	// A wrapper is needed only after a COM change and never owns its child.
	std::vector<std::unique_ptr<btCompoundShape> > m_shapeOffsets;
	btAlignedObjectArray<btTransform> m_shapeFrames;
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
		m_shapeOffsets.resize(tree.getLinkCount());
		m_shapeFrames.resize(tree.getLinkCount(),btTransform::getIdentity());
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

	// Update the existing Bullet view in place so a mixed constraint keeps
	// its link references, colliders, user data and accumulated external loads.
	void refreshJointFrames()
	{
		if (m_frameVersion == m_tree.m_frameVersion) return;
		setBaseMass(m_tree.getLink(0)->m_mass);
		setBaseInertia(m_tree.getLink(0)->m_inertia);
		for (int i = 0; i < getNumLinks(); ++i)
		{
			const auto& joint = *m_tree.getInboundJoint(i + 1);
			auto& link = getLink(i);
			link.m_mass = m_tree.getLink(i+1)->m_mass;
			link.m_inertiaLocal = m_tree.getLink(i+1)->m_inertia;
			link.m_zeroRotParentToThis = joint.m_childComPose.getRotation() * joint.m_parentComPose.getRotation().inverse();
			link.m_eVector = joint.m_parentComPose.getOrigin();
			link.m_dVector = -joint.m_childComPose.getOrigin();
			// The Bullet prismatic cache normally assumes an immutable rotation.
			link.m_cachedRotParentToThis = link.m_zeroRotParentToThis;
			for (int d = 0; d < joint.m_dofCount; ++d)
			{
				const auto& axis = m_tree.getDof(joint.m_dofOffset+d)->m_axisInChildCom;
				if (m_tree.getLink(i+1)->m_jointType == BT_CONSTRAINT_ART_PRISMATIC)
					link.setAxisBottom(d,axis);
				else
				{
					link.setAxisTop(d,axis);
					link.setAxisBottom(d,axis.cross(link.m_dVector));
				}
			}
			link.updateCacheMultiDof();
		}
		m_frameVersion = m_tree.m_frameVersion;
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

	btConstraintStatus prepare(btScalar dt, const btVector3& gravity, const btPhysXTgsStep& contactStep,
		const btPhysXCpuSceneSettings& policy)
	{
		btPhysXArticulationTgsInput input = m_input;
		if (policy.m_enabled)
		{
			input.m_externalForcesEveryPositionIteration=policy.m_externalForcesEveryIteration;
			input.m_nativeScalarJointPositions=policy.m_nativeScalarJointPositions;
		}
		input.m_enableSolverResidualReporting |= policy.m_enabled && policy.m_enableSolverResidualReporting;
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

struct btPhysXArticulationDynamicsWorld::Joint
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btTypedConstraint* owner;
	Binding* binding[2];
	btCollisionObject* objects[2];
	int slots[2];
	bool coupled, prepared, collisionRefs;
	btPhysXTgsJointRows source;
	btPhysXExtendedJointTgs extended;
	btPhysXTgsRigidJointBlock rigid;
	bool isExtended() const { return binding[0] || binding[1]; }
};

btRigidBody* btPhysXArticulationDynamicsWorld::getArticulationJointEndpoint(const btPhysXArticulation& tree, int link)
{
	Binding* binding = find(tree);
	if (m_stepping || !binding || binding->m_definitionVersion != tree.getDefinitionVersion() ||
		link < 0 || link >= binding->m_views.size()) return 0;
	btRigidBody*& view = binding->m_views[link];
	// Geometry adapter only. No broadphase handle, contacts, mass response or integration.
	if (!view)
	{
		view = new btRigidBody(1, 0, 0);
		if (tree.isSleeping()) view->forceActivationState(ISLAND_SLEEPING);
	}
	const btPhysXArticulationLinkState& state = *tree.getLinkState(link);
	view->setCenterOfMassTransform(state.m_comWorld);
	view->setLinearVelocity(state.m_linearVelocity);
	view->setAngularVelocity(state.m_angularVelocity);
	return view;
}

btPhysXArticulationDynamicsWorld::Binding* btPhysXArticulationDynamicsWorld::jointBinding(const btRigidBody* body, int& link) const
{
	if (body && body->getWorldArrayIndex() == -1)
		for (int i = 0; i < m_articulations.size(); ++i)
			for (int k = 0; k < m_articulations[i]->m_views.size(); ++k)
				if (m_articulations[i]->m_views[k] == body)
				{
					link = k;
					return m_articulations[i];
				}
	link = -1;
	return 0;
}

int btPhysXArticulationDynamicsWorld::jointIndex(const btTypedConstraint* joint) const
{
	for (int i = 0; i < m_joints.size(); ++i) if (m_joints[i]->owner == joint) return i;
	return -1;
}

void btPhysXArticulationDynamicsWorld::releaseJoint(int index)
{
	Joint* joint = m_joints[index];
	m_lifecycle.forgetting(joint->owner);
	if (joint->collisionRefs)
		for (int i = 0; i < 2; ++i)
			(joint->objects[i] ? btRigidBody::upcast(joint->objects[i]) : &btTypedConstraint::getFixedBody())->removeConstraintRef(joint->owner);
	delete joint;
	// Keep insertion order across unrelated removals.
	for (int i = index + 1; i < m_joints.size(); ++i) m_joints[i-1] = m_joints[i];
	m_joints.pop_back();
}

btConstraintStatus btPhysXArticulationDynamicsWorld::addTgsConstraint(btTypedConstraint& owner, bool coupled)
{
	if (m_stepping || m_lifecycle.busy() || !m_lifecycle.accepts(&owner) || jointIndex(&owner) >= 0 || m_constraints.findLinearSearch(&owner) != m_constraints.size())
		return invalid("add an unregistered joint between steps");
	if (owner.getConstraintType() < DISTANCE_CONSTRAINT_TYPE || owner.getConstraintType() > PHYSX_CUSTOM_CONSTRAINT_TYPE)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "joint has no ordinary TGS provider");
	btRigidBody* bodies[] = {&owner.getRigidBodyA(), &owner.getRigidBodyB()};
	if (bodies[0] == bodies[1]) return invalid("joint requires distinct endpoints");
	Binding* bindings[2];
	int links[2];
	btCollisionObject* objects[2];
	for (int i = 0; i < 2; ++i)
	{
		bindings[i] = jointBinding(bodies[i], links[i]);
		if (bindings[i])
		{
			if (bindings[i]->m_definitionVersion != bindings[i]->m_tree.getDefinitionVersion()) return stale("tree changed");
			objects[i] = bindings[i]->m_colliders[links[i]];
		}
		else if (bodies[i] == &btTypedConstraint::getFixedBody()) objects[i] = 0;
		else
		{
			if (!m_contactRouting.contains(*bodies[i])) return invalid("joint body is not a member of this world", i);
			if (!btPhysXTgsIsAxisMask(bodies[i]->getLinearFactor()) || !btPhysXTgsIsAxisMask(bodies[i]->getAngularFactor()))
				return invalid("TGS joints require binary axis masks");
			objects[i] = bodies[i];
		}
	}
	for (int i = 0; i < 2; ++i)
		if (bindings[i] && !owner.bindPhysXTgsLinkFrame(i, bindings[i]->m_tree.getLink(links[i])->m_comLocalPose.inverse()))
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "no articulation frame adapter");
	Joint* joint = new Joint;
	joint->owner = &owner;
	joint->coupled = coupled;
	joint->prepared = joint->collisionRefs = false;
	for (int i = 0; i < 2; ++i)
	{
		joint->binding[i] = bindings[i];
		joint->objects[i] = objects[i];
		joint->slots[i] = -1;
	}
	m_joints.push_back(joint);
	return btConstraintStatus();
}

void btPhysXArticulationDynamicsWorld::addConstraint(btTypedConstraint* joint, bool disableCollision)
{
	int link;
	if (m_lifecycle.busy() || !m_lifecycle.accepts(joint)) return;
	if (!joint || jointIndex(joint) >= 0 || jointBinding(&joint->getRigidBodyA(), link) || jointBinding(&joint->getRigidBodyB(), link))
	{
		m_status = invalid("use addTgsConstraint for link views, register each joint once");
		return;
	}
	btMultiBodyDynamicsWorld::addConstraint(joint, disableCollision);
}

void btPhysXArticulationDynamicsWorld::removeConstraint(btTypedConstraint* joint)
{
    if (m_lifecycle.busy() || !joint) return;
    if (joint->getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE)
    {
        btPhysXCustomConstraint* custom = static_cast<btPhysXCustomConstraint*>(joint);
        if (m_lifecycle.find(custom->getId()) == custom) { custom->release(); return; }
    }
    m_lifecycle.forgetting(joint);
	const int index = jointIndex(joint);
	if (index < 0 && joint) btMultiBodyDynamicsWorld::removeConstraint(joint);
	else if (index >= 0 && !m_stepping) releaseJoint(index);
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setConstraintBackend(btTypedConstraint* owner, btConstraintSolverBackend backend)
{
	if (m_stepping || m_lifecycle.busy() || !owner || (backend != BT_CONSTRAINT_BACKEND_BULLET && backend != BT_CONSTRAINT_BACKEND_PHYSX_TGS))
		return invalid("invalid joint backend or active step");
	const int index = jointIndex(owner);
	if (index >= 0)
	{
		if (backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS) return btConstraintStatus();
		if (m_joints[index]->isExtended())
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "use a native MultiBody constraint with the tree view for Bullet rows");
		const bool disable = m_joints[index]->collisionRefs;
		releaseJoint(index);
		btMultiBodyDynamicsWorld::addConstraint(owner, disable);
		return btConstraintStatus();
	}
	if (m_constraints.findLinearSearch(owner) == m_constraints.size()) return invalid("joint must be registered");
	if (backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS &&
		(owner->getConstraintType() < DISTANCE_CONSTRAINT_TYPE || owner->getConstraintType() > PHYSX_CUSTOM_CONSTRAINT_TYPE))
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "joint has no ordinary TGS provider");
	if (backend == BT_CONSTRAINT_BACKEND_BULLET) return btConstraintStatus();
	btRigidBody& a = owner->getRigidBodyA();
	bool disable = false;
	for (int i = 0; i < a.getNumConstraintRefs(); ++i) if (a.getConstraintRef(i) == owner) disable = true;
	btMultiBodyDynamicsWorld::removeConstraint(owner);
	btConstraintStatus result = addTgsConstraint(*owner);
	if (!result.isOk()) btMultiBodyDynamicsWorld::addConstraint(owner, disable);
	else if (disable)
	{
		m_joints[m_joints.size()-1]->collisionRefs = true;
		a.addConstraintRef(owner);
		owner->getRigidBodyB().addConstraintRef(owner);
	}
	return result;
}

void btPhysXArticulationDynamicsWorld::prepareJoints(const btAlignedObjectArray<btSolverBody>& pool)
{
	btPhysXContactRouting& routing = m_contactRouting;
	for (int i = 0; i < m_joints.size() && m_status.isOk(); ++i)
	{
		Joint& joint = *m_joints[i];
		joint.prepared = false;
		if (!joint.owner->isEnabled() || joint.owner->isPhysXBroken()) continue;
		if ((joint.binding[0] && joint.binding[0]->m_tree.isSleeping()) ||
			(joint.binding[1] && joint.binding[1]->m_tree.isSleeping())) continue;
		if (!joint.isExtended() && !joint.owner->getRigidBodyA().isActive() &&
			!joint.owner->getRigidBodyB().isActive()) continue;
		btPhysXTgsJointRows rows;
		if (!joint.owner->getPhysXTgsJointRows(rows))
		{
			m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "invalid TGS joint provider", i);
			return;
		}
		rows.m_reportResiduals = m_lifecycle.isSolverResidualReportingEnabled();
		if (!joint.isExtended()) joint.source = rows;
		btPhysXTgsEndpoint endpoints[2];
		for (int k = 0; k < 2; ++k)
		{
			if (!joint.objects[k])
			{
				endpoints[k] = btPhysXTgsEndpoint::world();
				continue;
			}
			if (const btRigidBody* rigid = btRigidBody::upcast(joint.objects[k]))
				if (!btPhysXTgsIsAxisMask(rigid->getLinearFactor()) || !btPhysXTgsIsAxisMask(rigid->getAngularFactor()))
				{
					m_status = invalid("TGS joints require binary axis masks", i);
					return;
				}
			if (!routing.contains(*joint.objects[k]))
			{
				m_status = stale("joint endpoint is no longer registered");
				return;
			}
			btPhysXContactEndpoint endpoint;
			routing.setEndpoint(endpoint, *joint.objects[k], 0);
			joint.slots[k] = routing.bindBody(*joint.objects[k], endpoint, pool, m_status);
			if (!m_status.isOk()) return;
			btPhysXContactRouting::Body& body = routing.m_bodies[joint.slots[k]];
			body.m_used = true;
			endpoints[k] = body.endpoint();
		}
		const auto local=routing.m_cpu.step(joint.objects[0],joint.objects[1],routing.m_step);
		if (joint.isExtended())
		{
			const btScalar scale = (joint.binding[0] ? joint.binding[0] : joint.binding[1])->m_input.m_lengthScale;
			m_status = joint.extended.prepare(routing.m_serial, local, rows, endpoints[0], endpoints[1],
				joint.owner->getPhysXTgsSettings(), joint.coupled, scale);
			if (m_status.isOk()) m_extendedRows += joint.extended.getRowCount();
		}
		else
		{
			m_status = joint.rigid.prepare(*joint.owner, rows, local);
			if (m_status.isOk()) m_rigidRows += rows.m_rows.size();
		}
		joint.prepared = m_status.isOk();
		if (joint.prepared && routing.m_cpu.enabled()) routing.m_cpu.task(joint.objects[0],joint.objects[1],i,false);
	}
}

btConstraintStatus btPhysXArticulationDynamicsWorld::solveJoint(int index,int iteration,const btPhysXTgsStep& step)
{
	Joint& joint = *m_joints[index];
	btPhysXTgsRigidBody* bodies[2];
	for (int k = 0; k < 2; ++k)
		bodies[k] = joint.slots[k] < 0 ? 0 : m_contactRouting.m_bodies[joint.slots[k]].rigid();
	return joint.isExtended() ? joint.extended.solveIteration(bodies[0], bodies[1]) :
		joint.rigid.solveIteration(bodies[0], bodies[1], step, iteration);
}

void btPhysXArticulationDynamicsWorld::solveJoints(int iteration)
{
	for (int i = 0; i < m_joints.size() && m_status.isOk(); ++i)
		if (m_joints[i]->prepared) m_status=solveJoint(i,iteration,m_contactRouting.m_step);
}

void btPhysXArticulationDynamicsWorld::finishJoints()
{
	for (int i = 0; i < m_joints.size() && m_status.isOk(); ++i)
	{
		Joint& joint = *m_joints[i];
		if (!joint.prepared) continue;
		btPhysXTgsFeedback feedback;
		if (joint.isExtended()) m_status = joint.extended.finish(feedback);
		else feedback = joint.rigid.feedback(*joint.owner, joint.source, m_contactRouting.m_step.m_dt);
		if (!m_status.isOk()) return;
		m_contactRouting.m_cpu.includeJoint(feedback.m_residual,
			m_contactRouting.m_cpu.step(joint.objects[0],joint.objects[1],m_contactRouting.m_step));
		joint.owner->onPhysXTgsFeedback(feedback);
		joint.owner->onPhysXTgsStepComplete();
	}
}

btPhysXArticulationDynamicsWorld::btPhysXArticulationDynamicsWorld(btDispatcher* dispatcher,
	btBroadphaseInterface* pairCache, btPhysXArticulationConstraintSolver& solver, btCollisionConfiguration* configuration)
	: btMultiBodyDynamicsWorld(dispatcher, pairCache, &solver, configuration), m_lifecycle(*this), m_rigidRows(0), m_extendedRows(0), m_bulletJointRows(0), m_bulletContactRows(0), m_sweeps(0), m_hybridSolver(solver),
	  m_contactRouting(*this, this), m_contactPositionIterations(4), m_contactVelocityIterations(1), m_stepping(false)
{
}

btPhysXArticulationDynamicsWorld::~btPhysXArticulationDynamicsWorld()
{
	m_lifecycle.shutdown();
	while (m_joints.size()) releaseJoint(m_joints.size() - 1);
	while (m_articulations.size()) remove(*m_articulations[m_articulations.size() - 1]);
}

btPhysXArticulationDynamicsWorld::Binding* btPhysXArticulationDynamicsWorld::find(const btPhysXArticulation& tree) const
{
	for (int i = 0; i < m_articulations.size(); ++i)
		if (&m_articulations[i]->m_tree == &tree) return m_articulations[i];
	return 0;
}

btPhysXArticulation* btPhysXArticulationDynamicsWorld::ccdTree(const btCollisionObject& object,
	int& link, const btAlignedObjectArray<btScalar>*& armature) const
{
	Binding* binding = findContactBinding(object,link);
	if (!binding) return nullptr;
	armature = &binding->m_input.m_armature;
	return &binding->m_tree;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::commitCcd(btPhysXArticulation& tree, const btPhysXArticulationState& state)
{
	Binding* binding = find(tree);
	if (!binding) return invalid("missing CCD articulation");
	// A post-solve sweep changes the pose and velocity. The completed TGS
	// residuals, accelerations and incoming forces still describe this step.
	btConstraintStatus status = tree.commitState(state,true);
	if (status.isOk())
	{
		tree.autoWake(true,true);
		sync(*binding);
	}
	return status;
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
	if (m_contactRouting.m_cpu.enabled())
	{
		m_contactRouting.m_cpu.plan(positions,velocities);
		m_contactRouting.m_step=btPhysXTgsStep(timeStep,positions,velocities);
		for (int i=0;i<m_articulations.size();++i) m_articulations[i]->m_useContactStep=true;
		return;
	}
	for (int i = 0; i < m_articulations.size(); ++i) m_articulations[i]->m_useContactStep = false;
	// Extended contacts and their participating trees advance at the same rate.
	// Counts outside the tree contract can still be used by rigid-only blocks.
	if (positions <= 255 && velocities <= 255 && m_contactRouting.hasRequests())
	{
		btDispatcher& dispatcher = *getDispatcher();
		for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
		{
			const btPersistentManifold& manifold = *dispatcher.getManifoldByIndexInternal(i);
			const int choice = m_contactRouting.findChoice(manifold.getBody0(), manifold.getBody1());
			if (!m_contactRouting.requestsTgs(manifold, choice) || !m_contactRouting.supportedManifold(manifold)) continue;
			const btCollisionObject* endpoints[] = {manifold.getBody0(), manifold.getBody1()};
			for (int k = 0; k < 2; ++k)
				if (const btRigidBody* body = btRigidBody::upcast(endpoints[k]))
					body->getPhysXTgsRigidBodySettings().includeIterations(positions, velocities);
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
	for (int i = 0; i < m_joints.size(); ++i)
	{
		const Joint& joint = *m_joints[i];
		if (!joint.owner->isEnabled() || joint.owner->isPhysXBroken()) continue;
		if ((joint.binding[0] && joint.binding[0]->m_tree.isSleeping()) ||
			(joint.binding[1] && joint.binding[1]->m_tree.isSleeping())) continue;
		if (!joint.isExtended() && !joint.owner->getRigidBodyA().isActive() &&
			!joint.owner->getRigidBodyB().isActive()) continue;
		for (int k = 0; k < 2; ++k)
		{
			if (Binding* tree = joint.binding[k])
			{
				tree->m_useContactStep = true;
				positions = btMax(positions, tree->m_input.m_positionIterations);
				velocities = btMax(velocities, tree->m_input.m_velocityIterations);
			}
			else if (joint.objects[k])
				btRigidBody::upcast(joint.objects[k])->getPhysXTgsRigidBodySettings().includeIterations(positions, velocities);
		}
	}
	m_contactRouting.m_step = btPhysXTgsStep(timeStep, positions, velocities);
}

btConstraintStatus btPhysXArticulationDynamicsWorld::addArticulation(btPhysXArticulation& tree,
	const btPhysXArticulationTgsInput& input, bool useWorldGravity)
{
	if (m_stepping || m_lifecycle.busy()) return stale("change articulation registration between steps");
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
		binding->m_views.push_back(0);
		if (i == 0)
			binding->setBaseCollider(collider);
		else
			binding->getLink(i - 1).m_collider = collider;
		addCollisionObject(collider, btBroadphaseProxy::DefaultFilter, 0);
	}
	m_articulations.push_back(binding);
	syncRuntime(*binding);
	sync(*binding);
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamicsWorld::applyArticulationCache(
	btPhysXArticulation& tree, const btPhysXArticulationCache& cache, unsigned flags, bool autowake)
{
	Binding* b = find(tree);
	if (!b) return missing();
	if (m_stepping || m_lifecycle.busy() || b->m_definitionVersion != tree.getDefinitionVersion())
		return stale("apply a cache to a current tree between steps");
	const auto status = tree.applyCache(cache,flags,autowake);
	if (status.isOk())
	{
		sync(*b);
		syncRuntime(*b);
	}
	return status;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::commonInit(
	const btPhysXArticulation& tree, btPhysXArticulationDynamics& query) const
{
	Binding* b = find(tree);
	if (!b) return missing();
	if (m_stepping || m_lifecycle.busy() || b->m_definitionVersion != tree.getDefinitionVersion())
		return stale("prepare a current tree between steps");
	return query.commonInit(tree,b->m_useWorldGravity ? m_gravity : b->m_input.m_gravity,b->m_input.m_armature);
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
	m_lifecycle.forgetTree(binding.m_tree);
	for (int i = 0; i < binding.m_views.size(); ++i)
		if (binding.m_views[i]) m_lifecycle.removeBody(binding.m_views[i]);
	for (int i = m_joints.size() - 1; i >= 0; --i)
		if (m_joints[i]->binding[0] == &binding || m_joints[i]->binding[1] == &binding) releaseJoint(i);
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
		delete binding.m_views[i];
	}
	m_articulations.remove(&binding);
	delete &binding;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::removeArticulation(const btPhysXArticulation& tree)
{
	if (m_stepping || m_lifecycle.busy()) return stale("change articulation registration between steps");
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
	return binding && binding->m_definitionVersion == tree.getDefinitionVersion() &&
		link >= 0 && link < binding->m_colliders.size() ? binding->m_colliders[link] : 0;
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
	if (m_stepping || m_lifecycle.busy() || m_contactRouting.sceneBusy())
		return stale("set articulation collision shapes between steps");
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (binding->m_definitionVersion != tree.getDefinitionVersion()) return stale("articulation definition changed");
	btMultiBodyLinkCollider* collider = getLinkCollider(tree, link);
	if (!collider) return invalid("articulation link is out of range", link);
	if (shape && shape == binding->m_shapeOffsets[link].get())
		return invalid("pass the original link shape, not the internal COM offset", link);
	// Replacing the shape does not remove the link actor or its backend selection.
	m_contactRouting.invalidateSceneGeometry(*collider);
	btMultiBodyDynamicsWorld::removeCollisionObject(collider);
	collider->setCollisionShape(shape ? shape : &m_emptyShape);
	binding->m_shapeOffsets[link].reset();
	binding->m_shapeFrames[link] = tree.getLink(link)->m_comLocalPose;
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
	binding.refreshJointFrames();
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
		if (btRigidBody* view = binding.m_views[i])
		{
			const btPhysXArticulationLinkState& state = *tree.getLinkState(i);
			view->setCenterOfMassTransform(state.m_comWorld);
			view->setLinearVelocity(state.m_linearVelocity);
			view->setAngularVelocity(state.m_angularVelocity);
		}
	}
}

void btPhysXArticulationDynamicsWorld::removeCollisionObject(btCollisionObject* object)
{
    if (m_lifecycle.busy()) return;
	if (!btRigidBody::upcast(object)) m_contactRouting.removeObject(object);
	btMultiBodyDynamicsWorld::removeCollisionObject(object);
}

void btPhysXArticulationDynamicsWorld::removeRigidBody(btRigidBody* body)
{
    if (m_lifecycle.busy()) return;
    m_lifecycle.removeBody(body);
	for (int i = m_joints.size() - 1; i >= 0; --i)
		if (m_joints[i]->objects[0] == body || m_joints[i]->objects[1] == body) releaseJoint(i);
	m_contactRouting.removeObject(body);
	btMultiBodyDynamicsWorld::removeRigidBody(body);
}

void btPhysXArticulationDynamicsWorld::performDiscreteCollisionDetection()
{
	m_contactRouting.performCollisionDetection();
	m_lifecycle.refreshRuntime();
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
	if (m_stepping || m_lifecycle.busy()) return 0;
	m_status = btConstraintStatus();
	m_contactRouting.m_status = btConstraintStatus();
	if (m_articulations.size() || m_joints.size() || m_lifecycle.getNbConstraints() || m_contactRouting.hasRequests())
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
	m_lifecycle.beginSimulation();
	const int steps = btMultiBodyDynamicsWorld::stepSimulation(timeStep, maxSubSteps, fixedTimeStep);
	m_lifecycle.endSimulation();
	m_stepping = false;
	return m_lifecycle.getStatus().isOk() ? steps : 0;
}

void btPhysXArticulationDynamicsWorld::predictUnconstraintMotion(btScalar timeStep)
{
	m_rigidRows = m_extendedRows = m_bulletJointRows = m_bulletContactRows = m_sweeps = 0;
	m_contactRouting.beginStep();
	for (int i = 0; i < m_joints.size(); ++i)
	{
		btTypedConstraint& owner = *m_joints[i]->owner;
		if (owner.isEnabled() && !owner.isPhysXBroken())
		{
			if (!owner.getRigidBodyA().getPhysXRuntime().enabled()) owner.getRigidBodyA().activate();
			if (!owner.getRigidBodyB().getPhysXRuntime().enabled()) owner.getRigidBodyB().activate();
		}
	}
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
	if (!m_contactRouting.m_cpu.enabled() && !m_joints.size() && !m_articulations.size() && !m_contactRouting.hasRequestedManifold())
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
		if (!m_articulations[i]->m_tree.isSleeping())
			m_status = m_articulations[i]->prepare(info.m_timeStep, m_gravity,
				m_contactRouting.m_cpu.treeStep(*m_articulations[i],m_contactRouting.m_step),m_contactRouting.m_cpu.settings());
	startArticulationIterations();
	if (m_status.isOk())
	{
		for (int i = 0; i < m_articulations.size(); ++i)
			if (!m_articulations[i]->m_tree.isSleeping())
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
		if (!m_articulations[i]->m_tree.isSleeping() && m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = stale("articulation state changed during mixed solve");

	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding& binding = *m_articulations[i];
		if (m_status.isOk() && !binding.m_tree.isSleeping())
		{
			auto& cpu=m_contactRouting.m_cpu;
			// Bullet has written the net spatial force of its link rows.
			// Exclude it from the wrench transmitted by the inbound joint.
			for (int i=0; i<binding.getNumLinks(); ++i)
			{
				const auto& link = binding.getLink(i);
				binding.m_tgs.m_externalImpulses[i+1] += btSpatialForceVector(
					link.m_appliedConstraintTorque, link.m_appliedConstraintForce)*info.m_timeStep;
			}
			m_status = binding.m_tgs.finish(true);
			if (cpu.enabled() && m_status.isOk())
				for (int link=0; link<binding.m_colliders.size(); ++link)
				{
					auto* object=binding.m_colliders[link];
					const int id=cpu.node(object);
					btSpatialMotionVector acc;
					if (id<0 || !binding.m_tree.getLinkAcceleration(link,acc).isOk()) continue;
					auto& info=cpu.m_links[object];
					info=cpu.m_nodes[id].info;
					info.m_linearAcceleration=acc.getLinear();
					info.m_angularAcceleration=acc.getAngular();
				}
		}
		binding.m_tgs.cancel();
		if (binding.m_definitionVersion == binding.m_tree.getDefinitionVersion()) sync(binding);
	}
	if (m_status.isOk()) finishJoints();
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
	if (m_status.isOk()) m_status = m_contactRouting.solveSceneCcd(timeStep);
}

void btPhysXArticulationDynamicsWorld::startArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
		if (!m_articulations[i]->m_tree.isSleeping() && m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			m_status = m_articulations[i]->m_tgs.startIteration();
}

void btPhysXArticulationDynamicsWorld::endArticulationIterations()
{
	for (int i = 0; m_status.isOk() && i < m_articulations.size(); ++i)
	{
		if (m_articulations[i]->m_tree.isSleeping()) continue;
		btPhysXArticulationTgs& tgs = m_articulations[i]->m_tgs;
		m_status = tgs.getPhase() == btPhysXArticulationTgs::Writeback ? tgs.endExternalSweep() : tgs.endIteration();
	}
}

bool btPhysXArticulationDynamicsWorld::hasPendingArticulationIterations() const
{
	for (int i = 0; i < m_articulations.size(); ++i)
		if (!m_articulations[i]->m_tree.isSleeping() && m_articulations[i]->m_tgs.getPhase() != btPhysXArticulationTgs::Writeback) return true;
	return false;
}

void btPhysXArticulationDynamicsWorld::publishSolverVelocities(btAlignedObjectArray<btScalar>& deltas) const
{
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		const Binding& binding = *m_articulations[i];
		if (binding.m_tree.isSleeping()) continue;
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
		if (binding.m_tree.isSleeping()) continue;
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
	if (m_world && (m_world->m_joints.size() || m_world->m_contactRouting.hasRequests() || m_world->m_contactRouting.m_cpu.enabled()))
	{
		btAlignedObjectArray<btPersistentManifold*> bulletManifolds;
		btPhysXContactRouting& contacts = m_world->m_contactRouting;
		contacts.prepareManifolds(manifolds, count, m_tmpSolverBodyPool, contacts.m_step, bulletManifolds);
		m_world->prepareJoints(m_tmpSolverBodyPool);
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
	if (!m_world || (!m_world->m_joints.size() && !m_world->m_articulations.size() && !m_world->m_contactRouting.m_cpu.enabled() && !m_world->m_contactRouting.getPreparedNormalRowCount()))
		return btMultiBodyConstraintSolver::solveGroupCacheFriendlyIterations(
			bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);

	btPhysXContactRouting& contacts = m_world->m_contactRouting;
	auto& cpu=contacts.m_cpu;
	if (cpu.enabled()) cpu.partition();
	const int jointAndContactIterations = cpu.enabled() ? cpu.m_iterations :
		((m_world->m_joints.size() || contacts.getPreparedNormalRowCount()) ? contacts.m_step.m_iterations : 0);
	m_world->m_bulletJointRows = m_tmpSolverNonContactConstraintPool.size() + m_multiBodyNonContactConstraints.size();
	m_world->m_bulletContactRows = m_tmpSolverContactConstraintPool.size() + m_multiBodyNormalContactConstraints.size();
	contacts.seedSolverVelocities(m_tmpSolverBodyPool);
	m_world->importSolverDeltas(m_data.m_deltaVelocities, true);
	solveGroupCacheFriendlySplitImpulseIterations(
		bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);
	const int numBulletIterations = btMax(info.m_numIterations, m_maxOverrideNumSolverIterations);
	m_leastSquaresResidual = 0;
	int bulletSweeps = 0;
	for (int iteration = 0; m_world->m_status.isOk() &&
		(iteration < numBulletIterations || iteration < jointAndContactIterations || m_world->hasPendingArticulationIterations()); ++iteration)
	{
		if (iteration > 0) m_world->startArticulationIterations();
		if (cpu.enabled()) cpu.applyForces(m_tmpSolverBodyPool,iteration);
		if (iteration < numBulletIterations && m_world->m_status.isOk())
		{
			m_world->publishSolverVelocities(m_data.m_deltaVelocities);
			m_leastSquaresResidual = solveSingleIteration(
				iteration, bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, debugDrawer);
			++bulletSweeps;
			m_world->importSolverDeltas(m_data.m_deltaVelocities, false);
		}
		if (iteration < jointAndContactIterations && m_world->m_status.isOk())
		{
			++m_world->m_sweeps;
			if (cpu.enabled())
			{
				auto joint=[&](int i,const btPhysXTgsStep& step) {
					return m_world->solveJoint(i,iteration,step);
				};
				auto internal=[&]()->btConstraintStatus {
					for (int i=0;i<m_world->m_articulations.size();++i)
					{
						auto& b=*m_world->m_articulations[i];
						auto& tgs=b.m_tgs;
						if (b.m_tree.isSleeping() || tgs.getPhase()==btPhysXArticulationTgs::Writeback) continue;
						btPhysXCpuResidual* errors=nullptr;
						const auto step=cpu.treeStep(b,contacts.m_step);
						if (cpu.settings().m_enableSolverResidualReporting)
						{
							if (iteration+1==step.m_positions) errors=&cpu.m_stats.m_position;
							else if (iteration+1==step.m_iterations) errors=&cpu.m_stats.m_velocity;
						}
						const auto status=tgs.solveSceneInternal(cpu.settings().m_solveArticulationContactLast,errors);
						if (!status.isOk()) return status;
					}
					return btConstraintStatus();
				};
				m_world->m_status=contacts.runCpuIteration(m_tmpSolverBodyPool,iteration,joint,internal);
				m_world->endArticulationIterations();
				continue;
			}
			if (m_world->m_joints.size())
			{
				m_world->m_status = contacts.importSolverVelocities(m_tmpSolverBodyPool);
				if (m_world->m_status.isOk()) m_world->solveJoints(iteration);
				if (!m_world->m_status.isOk()) break;
				contacts.publishSolverVelocities(m_tmpSolverBodyPool);
			}
			if (contacts.getPreparedNormalRowCount()) contacts.solveIteration(m_tmpSolverBodyPool);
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

btConstraintStatus btPhysXArticulationDynamicsWorld::bindCoupling(btPhysXCouplingConstraint& joint,
	const btPhysXCouplingCoordinate& first, const btPhysXCouplingCoordinate& second)
{
	if (m_stepping || m_lifecycle.busy() || joint.m_factoryBound) return invalid("bind a non-factory coupling between steps");
	const btPhysXCouplingCoordinate refs[] = {first,second};
	Binding* trees[2] = {0,0};
	int signs[2] = {0,0};
	for (int i = 0; i < 2; ++i)
	{
		const btPhysXCouplingCoordinate& ref = refs[i];
		if (!ref.m_id) return invalid("missing coordinate ID", i);
		if (ref.m_joint)
		{
			if (ref.m_child != -1) return invalid("ordinary joint cannot also identify a child", i);
			continue;
		}
		for (int k = 0; k < m_articulations.size(); ++k)
			if (m_articulations[k]->m_tree.getId() == ref.m_id) trees[i] = m_articulations[k];
		if (!trees[i]) return missing();
		const btPhysXArticulation& tree = trees[i]->m_tree;
		if (trees[i]->m_definitionVersion != tree.getDefinitionVersion()) return stale("tree definition changed");
		if (ref.m_child <= 0 || ref.m_child >= tree.getLinkCount()) return invalid("missing inbound joint", i);
		const btPhysXArticulationLinkDesc& link = *tree.getLink(ref.m_child);
		const btPhysXArticulationJointData& data = *tree.getInboundJoint(ref.m_child);
		const bool linear = joint.rack() && i == 1;
		const bool supported = linear ? link.m_jointType == BT_CONSTRAINT_ART_PRISMATIC :
			(link.m_jointType == BT_CONSTRAINT_ART_REVOLUTE || link.m_jointType == BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED);
		if (!supported || data.m_dofCount != 1 ||
			tree.getDof(data.m_dofOffset)->m_axis != (linear ? BT_CONSTRAINT_X : BT_CONSTRAINT_TWIST))
			return invalid("coupling requires a TWIST revolute or X prismatic coordinate", i);
		signs[i] = coordinateSign(tree,ref.m_child,trees[i]->m_definitionVersion,
			&joint.getRigidBodyA(),&joint.getRigidBodyB());
		if (!signs[i]) return invalid("tree coordinate disconnected from coupling endpoints", i);
	}
	// Ordinary coordinates go through the existing D6 / hinge / slider checks.
	btConstraintStatus status = joint.setReferences(first.m_joint, second.m_joint,
		first.m_joint ? first.m_id : 0, second.m_joint ? second.m_id : 0);
	if (!status.isOk()) return status;
	for (int i = 0; i < 2; ++i)
		if (trees[i])
		{
			joint.m_trees[i] = &trees[i]->m_tree;
			joint.m_children[i] = refs[i].m_child;
			joint.m_referenceIds[i] = refs[i].m_id;
			joint.m_treeVersions[i] = trees[i]->m_definitionVersion;
			joint.m_treeSigns[i] = signs[i];
		}
	return btConstraintStatus();
}

btTypedConstraint* btPhysXArticulationDynamicsWorld::tgsConstraintAt(int index) const
{
	return m_joints[index]->owner;
}

btCollisionObject* btPhysXArticulationDynamicsWorld::resolveJointActor(btRigidBody* body, btTransform& frame) const
{
	int link;
	Binding* tree = jointBinding(body,link);
	if (!tree || tree->m_definitionVersion != tree->m_tree.getDefinitionVersion()) return 0;
	frame = tree->m_tree.getLink(link)->m_comLocalPose.inverse();
	return tree->m_colliders[link];
}

void btPhysXArticulationDynamicsWorld::rebindJoint(btTypedConstraint& owner)
{
	const int index = jointIndex(&owner);
	if (index < 0) return;
	Joint& joint = *m_joints[index];
	joint.prepared = false;
	for (int i = 0; i < 2; ++i)
	{
		btRigidBody* body = i ? &owner.getRigidBodyB() : &owner.getRigidBodyA();
		int link;
		joint.binding[i] = jointBinding(body, link);
		joint.objects[i] = joint.binding[i] ? (btCollisionObject*)joint.binding[i]->m_colliders[link] :
			(body == &btTypedConstraint::getFixedBody() ? 0 : body);
		joint.slots[i] = -1;
	}
}

void btPhysXArticulationDynamicsWorld::internalSingleStepSimulation(btScalar dt)
{
	if (!m_status.isOk()) return;
	wakeLoadedTrees();
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding& b = *m_articulations[i];
		if (b.m_definitionVersion != b.m_tree.getDefinitionVersion())
		{
			m_status = stale("articulation changed between substeps");
			return;
		}
		if (b.m_tree.isSleeping() && b.isAwake()) sync(b);
		if (b.hasFixedBase() != b.m_tree.hasFixedBase() || b.m_tree.getRuntime().enabled()) syncRuntime(b);
		if (m_lifecycle.getNbConstraints()) sync(b);
	}
	m_contactRouting.beginSceneReports(m_lifecycle.m_substep);
	if (m_lifecycle.beginSubstep(dt))
		btMultiBodyDynamicsWorld::internalSingleStepSimulation(dt);
	else m_status = m_lifecycle.getStatus();
	m_contactRouting.finishSceneReports(m_status, m_lifecycle);
}

int btPhysXArticulationDynamicsWorld::coordinateSign(const btPhysXArticulation& tree, int link, uint64_t version,
	const btRigidBody* a, const btRigidBody* b) const
{
	const Binding* binding = find(tree);
	if (!binding || tree.getDefinitionVersion() != version || link <= 0 || link >= tree.getLinkCount()) return 0;
	const btRigidBody* parent = binding->m_views[tree.getLink(link)->m_parentIndex];
	const btRigidBody* child = binding->m_views[link];
	if (parent == a || parent == b) return -1;
	return child == a || child == b ? 1 : 0;
}

void btPhysXArticulationDynamicsWorld::syncRuntime(Binding& binding)
{
	btPhysXArticulation& tree = binding.m_tree;
	const bool changed = binding.hasFixedBase() != tree.hasFixedBase();
	if (changed) binding.setFixedBase(tree.hasFixedBase());
	if (tree.isSleeping()) binding.goToSleep();
	else binding.wakeUp();
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		btMultiBodyLinkCollider* collider = binding.m_colliders[i];
		const bool movable = i == 0 ? !tree.hasFixedBase() : tree.getInboundJoint(i)->m_dofCount != 0 ||
			!binding.m_colliders[tree.getLink(i)->m_parentIndex]->isStaticObject();
		const int flags = collider->getCollisionFlags();
		collider->setCollisionFlags(movable ? flags & ~btCollisionObject::CF_STATIC_OBJECT :
			flags | btCollisionObject::CF_STATIC_OBJECT);
		collider->forceActivationState(movable && !tree.isSleeping() ? DISABLE_DEACTIVATION : ISLAND_SLEEPING);
		if (changed && collider->getBroadphaseHandle())
			getPairCache()->cleanProxyFromPairs(collider->getBroadphaseHandle(),getDispatcher());
		if (binding.m_views[i])
			binding.m_views[i]->forceActivationState(tree.isSleeping() ? ISLAND_SLEEPING : ACTIVE_TAG);
	}
	if (changed) sync(binding);
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setArticulationLinkMassProperties(
	btPhysXArticulation& tree, int link, btScalar mass, const btVector3& inertia,
	const btTransform& comLocalPose, bool autowake)
{
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (m_stepping || m_lifecycle.busy() || m_contactRouting.sceneBusy() ||
		binding->m_definitionVersion != tree.getDefinitionVersion())
		return stale("change mass properties on a current tree between steps");
	const auto* previous = tree.getLink(link);
	if (!previous) return invalid("articulation link is out of range",link);
	btPhysXArticulationLinkDesc desc = *previous;
	desc.m_mass = mass;
	desc.m_inertia = inertia;
	if (!btConstraintTransformValid(comLocalPose)) return invalid("invalid link COM pose",link);
	// Normalize as in NpArticulationLink. Copy arguments before committing: a
	// caller may supply a transform from the current link state.
	if (!(previous->m_comLocalPose == comLocalPose))
		desc.m_comLocalPose = btTransform(comLocalPose.getRotation().normalized(),comLocalPose.getOrigin());
	const btTransform actorToCom = desc.m_comLocalPose.inverse();
	if (!btConstraintTransformValid(actorToCom)) return invalid("invalid inverse COM pose",link);
	btPhysXArticulation updated;
	auto status = tree.prepareLinkChange(link,desc,updated);
	if (!status.isOk()) return status;
	if (!btConstraintScalarFinite(btScalar(1)/mass) ||
		!btConstraintVectorFinite(btVector3(1/inertia.x(),1/inertia.y(),1/inertia.z())))
		return invalid("inverse link mass or inertia overflow",link);
	btPhysXArticulationResponse response;
	status = response.prepare(updated,binding->m_input.m_armature);
	if (!status.isOk()) return status;

	const bool shifted = !(previous->m_comLocalPose == desc.m_comLocalPose);
	btMultiBodyLinkCollider& collider = *binding->m_colliders[link];
	auto& oldOffset = binding->m_shapeOffsets[link];
	btCollisionShape* shape = oldOffset ? oldOffset->getChildShape(0) : collider.getCollisionShape();
	std::unique_ptr<btCompoundShape> offset;
	if (shifted && shape != &m_emptyShape && !(binding->m_shapeFrames[link] == desc.m_comLocalPose))
	{
		const btTransform local = actorToCom * binding->m_shapeFrames[link];
		if (!btConstraintTransformValid(local)) return invalid("invalid COM-to-shape frame",link);
		offset.reset(new btCompoundShape(false,1));
		offset->addChildShape(local,shape);
	}

	tree.commitLinkChange(link,updated,autowake);
	if (shifted)
	{
		// The collider stays at the COM for Bullet lever arms. The new local
		// offset is relative to the original attachment, never the last update.
		if (collider.getBroadphaseHandle())
			getPairCache()->cleanProxyFromPairs(collider.getBroadphaseHandle(),getDispatcher());
		collider.setCollisionShape(offset ? static_cast<btCollisionShape*>(offset.get()) : shape);
		oldOffset.swap(offset);
	}
	sync(*binding);
	if (shifted && m_contactRouting.isSceneContactGenerationEnabled())
		m_contactRouting.resetSceneContactCache(collider);
	if (shifted && binding->m_views[link])
	{
		// Reuse ordinary joint frame rebinding and custom connector notifications.
		status = m_lifecycle.notifyComShift(*binding->m_views[link],actorToCom);
		btAssert(status.isOk());
	}
	syncRuntime(*binding);
	return status;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setArticulationJointFrames(
	btPhysXArticulation& tree, int link, const btTransform& parentPose, const btTransform& childPose, bool autowake)
{
	Binding* binding = find(tree);
	if (!binding) return missing();
	if (m_stepping || m_lifecycle.busy() || m_contactRouting.sceneBusy() ||
		binding->m_definitionVersion != tree.getDefinitionVersion())
		return stale("change joint frames on a current tree between steps");
	const auto status = tree.setJointFrames(link,parentPose,childPose,autowake);
	if (!status.isOk()) return status;
	sync(*binding);
	syncRuntime(*binding);
	return status;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::setArticulationFixedBase(
	btPhysXArticulation& tree, bool fixed, bool autowake)
{
	Binding* b = find(tree);
	if (!b) return missing();
	if (m_stepping || m_lifecycle.busy() || b->m_definitionVersion != tree.getDefinitionVersion())
		return stale("change the base of a current tree between steps");
	const btConstraintStatus status = tree.setFixedBase(fixed,autowake);
	if (status.isOk()) syncRuntime(*b);
	return status;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::putArticulationToSleep(btPhysXArticulation& tree)
{
	Binding* b = find(tree);
	if (!b) return missing();
	if (m_stepping || m_lifecycle.busy() || b->m_definitionVersion != tree.getDefinitionVersion())
		return stale("sleep a current tree between steps");
	const btConstraintStatus status = tree.putToSleep();
	if (status.isOk())
	{
		b->clearForcesAndTorques();
		b->clearConstraintForces();
		b->m_input.m_linkForces.clear();
		b->m_input.m_jointForces.clear();
		sync(*b);
		syncRuntime(*b);
	}
	return status;
}

btConstraintStatus btPhysXArticulationDynamicsWorld::wakeUpArticulation(btPhysXArticulation& tree)
{
	Binding* b = find(tree);
	if (!b) return missing();
	if (m_stepping || m_lifecycle.busy() || b->m_definitionVersion != tree.getDefinitionVersion())
		return stale("wake a current tree between steps");
	const btConstraintStatus status = tree.wakeUp();
	if (status.isOk()) syncRuntime(*b);
	return status;
}

void btPhysXArticulationDynamicsWorld::wakeLoadedTrees()
{
	for (int k = 0; k < m_articulations.size(); ++k)
	{
		Binding& b = *m_articulations[k];
		if ((!b.m_tree.isSleeping() && !b.m_tree.getRuntime().m_readyForSleep) ||
			b.m_tree.getDefinitionVersion() != b.m_definitionVersion) continue;
		bool loaded = b.m_tree.hasCachedLoads() || b.m_input.hasLoads() || !b.getBaseForce().isZero() || !b.getBaseTorque().isZero();
		for (int i = 0; !loaded && i < b.getNumLinks(); ++i)
		{
			loaded = !b.getLinkForce(i).isZero() || !b.getLinkTorque(i).isZero();
			for (int j = 0; j < b.m_tree.getInboundJoint(i+1)->m_dofCount; ++j)
				if (b.getJointTorqueMultiDof(i)[j] != 0) loaded = true;
		}
		// A joint setter activates its borrowed endpoint. Only consume an
		// activation after sleep was published, never a stale awake view.
		if (b.m_tree.isSleeping() && !b.isAwake())
			for (int i = 0; !loaded && i < b.m_views.size(); ++i)
				loaded = b.m_views[i] && b.m_views[i]->isActive();
		if (loaded) b.m_tree.wakeUp();
	}
}

void btPhysXArticulationDynamicsWorld::collectRuntime()
{
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding& b = *m_articulations[i];
		if (m_contactRouting.m_cpu.enabled())
			m_contactRouting.m_cpu.addTree(b,b.m_tree,b.m_input.m_positionIterations,b.m_input.m_velocityIterations);
		if (!b.m_tree.m_runtime.enabled()) continue;
		btPhysXConstraintLifecycle::RuntimeNode node;
		node.tree = &b.m_tree;
		node.view = &b;
		node.state = &b.m_tree.m_runtime;
		node.interactions.resize(b.m_tree.getLinkCount(),0);
		m_lifecycle.m_runtimeNodes.push_back(node);
	}
}

void btPhysXArticulationDynamicsWorld::publishRuntime()
{
	for (int i = 0; i < m_articulations.size(); ++i)
	{
		Binding& b = *m_articulations[i];
		if (!b.m_tree.getRuntime().enabled() || b.m_definitionVersion != b.m_tree.getDefinitionVersion()) continue;
		if (b.m_tree.isSleeping())
		{
			b.setCompanionId(-1);
			if (b.isAwake()) sync(b);
			else b.setVelocities(b.m_tree.getState());
		}
		syncRuntime(b);
	}
}

#include "tree_image.hpp"
// This image never owns live application objects. Version and identity checks
// precede any mutation, including synchronization of external link views.
struct btPhysXConstraintLifecycle::TreeImage final : D6TreeSnapshot {
    using Binding=World::Binding;
    struct Saved {
        Binding* binding;
        const btPhysXArticulation* identity;
        btPhysXArticulation tree;
        btPhysXArticulationTgsInput input;
        bool gravity;
        std::vector<btVector3> force,torque;
        std::vector<btScalar> effort;
        explicit Saved(Binding& b):binding(&b),identity(&b.m_tree),tree(b.m_tree),
            input(b.m_input),gravity(b.m_useWorldGravity) {
            force.push_back(b.getBaseForce()); torque.push_back(b.getBaseTorque());
            for(int i=0;i<b.getNumLinks();++i){
                force.push_back(b.getLinkForce(i)); torque.push_back(b.getLinkTorque(i));
                for(int d=0;d<tree.getInboundJoint(i+1)->m_dofCount;++d)
                    effort.push_back(b.getJointTorqueMultiDof(i)[d]);
            }
        }
    };
    std::vector<Saved> saved;
    int rigid,extended,bullet,contact,sweeps;
    btConstraintStatus status,lifeStatus;
    int substep,firstBreak;
    btAlignedObjectArray<btPhysXConstraintBreak> events;
    btAlignedObjectArray<btTypedConstraint*> suspended;
    btAlignedObjectArray<btPhysXActorEvent> advance,sleep,wake;
    btAlignedObjectArray<LinkNotification> notifications;
    explicit TreeImage(World& w):rigid(w.m_rigidRows),extended(w.m_extendedRows),
        bullet(w.m_bulletJointRows),contact(w.m_bulletContactRows),sweeps(w.m_sweeps),status(w.m_status) {
        const auto& l=w.m_lifecycle;
        lifeStatus=l.m_status;substep=l.m_substep;firstBreak=l.m_firstBreak;
        events=l.m_events;suspended=l.m_suspendedCollisionRefs;
        advance=l.m_advance;sleep=l.m_sleep;wake=l.m_wake;notifications=l.m_linkNotifications;
        saved.reserve(w.m_articulations.size());
        for(int i=0;i<w.m_articulations.size();++i)saved.emplace_back(*w.m_articulations[i]);
    }
    static void skipped(World& w,std::vector<const btTypedConstraint*>& out){
        out.clear();
        for(int i=0;i<w.m_joints.size();++i)
            if(!w.m_joints[i]->prepared)out.push_back(w.m_joints[i]->owner);
    }
    bool matches(World& w) const override {
        if(w.m_stepping || w.getConstraintLifecycle().busy() || saved.empty() ||
           w.m_articulations.size()!=int(saved.size()) || w.getNumMultibodies()!=0 ||
           w.getNumMultiBodyConstraints() || w.getDispatcher()->getNumManifolds() ||
           w.getContactRouting().getCpuScene().enabled())return false;
        for(int i=0;i<w.m_articulations.size();++i){
            const auto& s=saved[i]; auto* b=w.m_articulations[i];
            if(b!=s.binding || &b->m_tree!=s.identity ||
               b->m_definitionVersion!=b->m_tree.m_definitionVersion ||
               b->m_definitionVersion!=s.tree.m_definitionVersion ||
               b->m_tree.m_frameVersion!=s.tree.m_frameVersion ||
               b->m_tree.m_cacheGeneration!=s.tree.m_cacheGeneration ||
               b->m_tree.hasFixedBase()!=s.tree.hasFixedBase())return false;
            for(int j=0;j<b->m_colliders.size();++j)
                if(b->m_colliders[j]->getCollisionShape()!=&w.m_emptyShape)return false;
        }
        return true;
    }
    void apply(World& w) const override {
        for(const auto& s:saved){
            auto& b=*s.binding;
            auto& t=b.m_tree;
            b.m_tgs.cancel();
            b.m_input=s.input;b.m_useWorldGravity=s.gravity;
            t.m_state=s.tree.m_state;t.m_linkStates=s.tree.m_linkStates;
            t.m_runtime=s.tree.m_runtime;t.m_jointParameters=s.tree.m_jointParameters;
            t.m_couplings=s.tree.m_couplings;
            t.m_lastStep=s.tree.m_lastStep;t.m_cacheJointForces=s.tree.m_cacheJointForces;
            t.m_cacheLinkForces=s.tree.m_cacheLinkForces;t.m_linkLoads=s.tree.m_linkLoads;
            ++t.m_stateVersion;
            w.sync(b);w.syncRuntime(b);
            b.clearForcesAndTorques();
            b.addBaseForce(s.force[0]);b.addBaseTorque(s.torque[0]);
            size_t slot=0;
            for(int i=0;i<b.getNumLinks();++i){
                b.addLinkForce(i,s.force[i+1]);b.addLinkTorque(i,s.torque[i+1]);
                for(int d=0;d<t.getInboundJoint(i+1)->m_dofCount;++d)
                    b.addJointTorqueMultiDof(i,d,s.effort[slot++]);
            }
        }
        auto& l=w.m_lifecycle;
        l.m_status=lifeStatus;l.m_substep=substep;l.m_firstBreak=firstBreak;
        l.m_events=events;l.m_suspendedCollisionRefs=suspended;
        l.m_advance=advance;l.m_sleep=sleep;l.m_wake=wake;l.m_linkNotifications=notifications;
        w.m_rigidRows=rigid;w.m_extendedRows=extended;w.m_bulletJointRows=bullet;
        w.m_bulletContactRows=contact;w.m_sweeps=sweeps;w.m_status=status;
    }
};
std::shared_ptr<D6TreeSnapshot> D6TreeSnapshot::capture(World& w){
    auto result=std::make_shared<btPhysXConstraintLifecycle::TreeImage>(w);
    return result->matches(w)?result:nullptr;
}
void D6TreeSnapshot::skipped(World& w,std::vector<const btTypedConstraint*>& out){
    btPhysXConstraintLifecycle::TreeImage::skipped(w,out);
}
