/* Shared CPU TGS endpoints and motion state. Bullet zlib license. */
#include "btPhysXTgsBody.h"
#include "btRigidBody.h"
#include "BulletDynamics/ConstraintSolver/btPhysXContactInput.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"

namespace
{
btConstraintStatus invalid(const char* message) { return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message); }
btConstraintStatus stale() { return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "TGS endpoint does not match the prepared step"); }
bool nonNegative(const btVector3& value)
{
	return btConstraintVectorFinite(value) && value.x() >= 0 && value.y() >= 0 && value.z() >= 0;
}
bool validLimit(btScalar value) { return value == -1 || (value >= 0 && btConstraintScalarFinite(value)); }
}

bool btPhysXTgsRigidBodySettings::valid() const
{
	return validLimit(m_maxLinearVelocity) && validLimit(m_maxAngularVelocity) &&
		m_positionIterations >= 0 && m_positionIterations <= 255 && m_velocityIterations >= 0 && m_velocityIterations <= 255 &&
		(m_positionIterations || !m_velocityIterations);
}

btPhysXTgsBodyType btPhysXTgsClassifyRigidBody(const btRigidBody& body)
{
	if (body.isKinematicObject()) return BT_PHYSX_TGS_KINEMATIC;
	return body.isStaticObject() ? BT_PHYSX_TGS_STATIC : BT_PHYSX_TGS_DYNAMIC;
}

btPhysXTgsRigidBodyState btPhysXTgsReadRigidBody(const btRigidBody& body)
{
	btPhysXTgsRigidBodyState state;
	state.m_pose = body.getCenterOfMassTransform();
	state.m_inverseMass = body.getInvMass();
	state.m_inverseInertia = body.getInvInertiaDiagLocal();
	state.m_linearVelocity = body.getLinearVelocity();
	state.m_angularVelocity = body.getAngularVelocity();
	state.m_linearMask = btPhysXTgsAxisMask(body.getLinearFactor());
	state.m_angularMask = btPhysXTgsAxisMask(body.getAngularFactor());
	state.m_settings = body.getPhysXTgsRigidBodySettings();
	return state;
}

btVector3 btPhysXTgsLimitVelocity(const btVector3& velocity, btScalar limit)
{
	if (limit < 0) return velocity;
	const btScalar speed = velocity.length();
	return speed > limit && speed > 0 ? velocity * (limit / speed) : velocity;
}

bool btPhysXTgsIsAxisMask(const btVector3& value)
{
	for (int axis = 0; axis < 3; ++axis)
		if (value[axis] != 0 && value[axis] != 1) return false;
	return true;
}

btConstraintStatus btPhysXTgsRigidBody::initialize(uint64_t step, const btPhysXContactEndpoint& endpoint,
	const btPhysXTgsRigidBodyState& initial)
{
	return initialize(step, endpoint.m_shape.m_object, endpoint.m_type, initial);
}

btConstraintStatus btPhysXTgsRigidBody::initialize(uint64_t step, const btConstraintObjectRef& object,
	btPhysXTgsBodyType type, const btPhysXTgsRigidBodyState& initial)
{
	if (unsigned(type) > BT_PHYSX_TGS_KINEMATIC)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "TGS rigid state requires a rigid endpoint");
	if (!step || !btConstraintTransformValid(initial.m_pose) || !btConstraintTransformValid(initial.m_actorToCom) || !btConstraintVectorFinite(initial.m_linearVelocity) ||
		!btConstraintVectorFinite(initial.m_angularVelocity) || !btConstraintScalarFinite(initial.m_inverseMass) ||
		initial.m_inverseMass < 0 || !nonNegative(initial.m_inverseInertia) || !initial.m_settings.valid() ||
		!btPhysXTgsIsAxisMask(initial.m_linearMask) || !btPhysXTgsIsAxisMask(initial.m_angularMask))
		return invalid("invalid TGS rigid body state");

	btPhysXTgsRigidBody next;
	next.m_step = step;
	next.m_version = m_version + 1;
	next.m_type = type;
	next.m_object = object;
	next.m_initial = initial;
	next.m_pose = initial.m_pose;
	next.m_deltaLinear.setZero();
	next.m_deltaScaledAngular.setZero();
	btVector3 inverseRoot(0, 0, 0), root(0, 0, 0);
	if (type == BT_PHYSX_TGS_DYNAMIC)
		for (int axis = 0; axis < 3; ++axis)
		{
			inverseRoot[axis] = btSqrt(initial.m_inverseInertia[axis]);
			if (inverseRoot[axis] > 0) root[axis] = btScalar(1) / inverseRoot[axis];
		}
	const btMatrix3x3& basis = initial.m_pose.getBasis();
	next.m_sqrtInverseInertia = basis.scaled(inverseRoot) * basis.transpose();
	next.m_sqrtInertia = basis.scaled(root) * basis.transpose();
	next.m_linearVelocity.setZero();
	next.m_scaledAngularVelocity.setZero();
	if (type == BT_PHYSX_TGS_DYNAMIC)
	{
		const btConstraintStatus status = next.setVelocities(
			btPhysXTgsLimitVelocity(initial.m_linearVelocity * initial.m_linearMask, initial.m_settings.m_maxLinearVelocity),
			btPhysXTgsLimitVelocity(initial.m_angularVelocity * initial.m_angularMask, initial.m_settings.m_maxAngularVelocity));
		if (!status.isOk()) return status;
		next.m_initial.m_linearVelocity = next.m_linearVelocity;
		// Keep the unscaled start velocity for prep callbacks. The solver's
		// working velocity is reconstructed from the frozen inertia factor.
		next.m_initial.m_angularVelocity = btPhysXTgsLimitVelocity(
			initial.m_angularVelocity * initial.m_angularMask, initial.m_settings.m_maxAngularVelocity);
	}
	*this = next;
	return btConstraintStatus();
}

btVector3 btPhysXTgsRigidBody::worldAngular(const btVector3& scaled) const
{
	return (m_sqrtInverseInertia * scaled) * m_initial.m_angularMask;
}

btPhysXTgsRigidBodyState btPhysXTgsRigidBody::getState() const
{
	btPhysXTgsRigidBodyState state = m_initial;
	if (m_type == BT_PHYSX_TGS_DYNAMIC)
	{
		state.m_pose = m_pose;
		state.m_linearVelocity = m_linearVelocity;
		state.m_angularVelocity = worldAngular(m_scaledAngularVelocity);
	}
	return state;
}

btConstraintStatus btPhysXTgsRigidBody::setVelocities(const btVector3& linear, const btVector3& angular)
{
	if (!m_step) return stale();
	if (m_type != BT_PHYSX_TGS_DYNAMIC)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "only dynamic TGS velocities can be updated");
	const btVector3 scaled = m_sqrtInertia * (angular * m_initial.m_angularMask);
	if (!btConstraintVectorFinite(linear) || !btConstraintVectorFinite(angular) ||
		!btConstraintVectorFinite(scaled) || !btConstraintVectorFinite(worldAngular(scaled)))
		return invalid("invalid TGS rigid body velocity");
	m_linearVelocity = linear * m_initial.m_linearMask;
	m_scaledAngularVelocity = scaled;
	return btConstraintStatus();
}

btConstraintStatus btPhysXTgsRigidBody::advance(btScalar dt)
{
	if (!m_step) return stale();
	if (!(dt > 0) || !btConstraintScalarFinite(dt)) return invalid("invalid TGS position timestep");
	if (m_type != BT_PHYSX_TGS_DYNAMIC) return btConstraintStatus();
	const btVector3 angular = worldAngular(m_scaledAngularVelocity);
	const btVector3 linearMotion = m_deltaLinear + m_linearVelocity * dt;
	const btVector3 angularMotion = m_deltaScaledAngular + m_scaledAngularVelocity * dt;
	if (!btConstraintScalarFinite(angular.length() * dt) || !btConstraintVectorFinite(linearMotion) ||
		!btConstraintVectorFinite(angularMotion) || m_positionSteps == INT_MAX) return invalid("TGS rigid body motion overflow");
	btTransform pose = m_pose;
	btPhysXTgsAdvancePose(pose, m_linearVelocity, angular, dt);
	if (!btConstraintTransformValid(pose)) return invalid("TGS rigid body pose overflow");
	m_pose = pose;
	m_deltaLinear = linearMotion;
	m_deltaScaledAngular = angularMotion;
	++m_positionSteps;
	return btConstraintStatus();
}

btPhysXTgsEndpoint btPhysXTgsEndpoint::world()
{
	btPhysXTgsEndpoint body;
	body.m_world = true;
	return body;
}

bool btPhysXTgsEndpoint::sameObject(const btPhysXTgsEndpoint& other) const
{
	return (m_world && other.m_world) || (m_rigid && m_rigid == other.m_rigid) ||
		(m_articulation && m_articulation == other.m_articulation && m_link == other.m_link);
}

btConstraintStatus btPhysXTgsEndpoint::read(uint64_t serial, const btPhysXTgsStep& step, int iteration, btPhysXTgsEndpointState& out, uint64_t expectedVersion) const
{
	if (!serial || iteration < -1 || iteration >= step.m_iterations) return stale();
	if (m_world)
	{
		out = btPhysXTgsEndpointState();
		out.m_initial.m_inverseMass = 0;
		out.m_initial.m_inverseInertia.setZero();
		if (expectedVersion && expectedVersion != serial) return stale();
		out.m_pose.setIdentity();
		out.m_actorPose.setIdentity();
		out.m_motion.setZero();
		out.m_velocity.setZero();
		out.m_type = BT_PHYSX_TGS_STATIC;
		out.m_version = serial;
		return btConstraintStatus();
	}
	if (m_articulation)
	{
		const btPhysXArticulationTgs& tree = *m_articulation;
		if (!tree.current() || (expectedVersion && expectedVersion != tree.m_stepVersion) || tree.m_step.m_dt != step.m_dt || tree.m_step.m_positions != step.m_positions ||
			tree.m_step.m_iterations != step.m_iterations || m_link < 0 || m_link >= tree.m_initialLinks.size() ||
			(iteration < 0 ? tree.m_iteration != 0 : (!tree.m_iterationOpen || tree.m_iteration != iteration))) return stale();
		if (iteration < 0) m_articulation->trackLinkMotion();
		if (m_link >= tree.m_positionLinkCom.size() || m_link >= tree.m_linkDeltaMotion.size()) return stale();
		out.m_object = btConstraintObjectRef(tree.m_tree->getId(), BT_CONSTRAINT_MULTIBODY_LINK, m_link - 1);
		out.m_type = BT_PHYSX_TGS_ARTICULATION;
		out.m_initial.m_pose = tree.m_initialLinks[m_link].m_comWorld;
		out.m_initial.m_linearVelocity = tree.m_linkVelocity[m_link].getLinear();
		out.m_initial.m_angularVelocity = tree.m_linkVelocity[m_link].getAngular();
		out.m_initial.m_inverseMass = 0;
		out.m_initial.m_inverseInertia.setZero();
		out.m_pose = tree.m_positionLinkCom[m_link];
		out.m_initial.m_actorToCom = tree.m_tree->getLink(m_link)->m_comLocalPose.inverse();
		out.m_actorPose = out.m_pose * out.m_initial.m_actorToCom;
		out.m_velocity = tree.m_linkVelocity[m_link];
		out.m_motion = tree.m_linkDeltaMotion[m_link];
		out.m_version = tree.m_stepVersion;
		out.m_positionSteps = btMin(tree.m_iteration, step.m_positions);
		return btConstraintStatus();
	}
	if (!m_rigid || m_rigid->m_step != serial || (expectedVersion && expectedVersion != m_rigid->m_version)) return stale();
	out.m_object = m_rigid->m_object;
	out.m_type = m_rigid->m_type;
	out.m_initial = m_rigid->m_initial;
	out.m_pose = m_rigid->m_pose;
	out.m_actorPose = out.m_pose * out.m_initial.m_actorToCom;
	out.m_velocity.setVector(m_rigid->m_scaledAngularVelocity, m_rigid->m_linearVelocity);
	out.m_motion.setVector(m_rigid->m_deltaScaledAngular, m_rigid->m_deltaLinear);
	out.m_version = m_rigid->m_version;
	out.m_positionSteps = m_rigid->m_positionSteps;
	if (out.m_type == BT_PHYSX_TGS_STATIC)
	{
		out.m_initial.m_linearVelocity.setZero();
		out.m_initial.m_angularVelocity.setZero();
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXTgsEndpoint::cfm(btScalar& value) const
{
	value = 0;
	if (!m_articulation) return btConstraintStatus();
	if (!m_articulation->current() || m_link < 0 || m_link >= m_articulation->m_initialLinks.size()) return stale();
	return m_articulation->prepareLinkCfm(*m_articulation->m_tree, m_link, value);
}

btSpatialForceVector btPhysXTgsEndpoint::solverJacobian(const btSpatialForceVector& worldJacobian) const
{
	if (m_articulation) return worldJacobian;
	if (!m_rigid) return btSpatialForceVector(btVector3(0, 0, 0), worldJacobian.getLinear());
	return btSpatialForceVector(m_rigid->m_sqrtInverseInertia * (worldJacobian.getAngular() * m_rigid->m_initial.m_angularMask),
		worldJacobian.getLinear() * m_rigid->m_initial.m_linearMask);
}

btConstraintStatus btPhysXTgsEndpoint::checkVelocity(const btPhysXTgsRigidBody* body, const btSpatialMotionVector& velocity) const
{
	if (!m_rigid || m_rigid->m_type != BT_PHYSX_TGS_DYNAMIC) return btConstraintStatus();
	if (body != m_rigid) return stale();
	if (!btConstraintVectorFinite(velocity.getLinear()) || !btConstraintVectorFinite(velocity.getAngular()) ||
		!btConstraintVectorFinite(body->worldAngular(velocity.getAngular()))) return invalid("TGS solver velocity overflow");
	return btConstraintStatus();
}

void btPhysXTgsEndpoint::writeVelocity(btPhysXTgsRigidBody* body, const btSpatialMotionVector& velocity) const
{
	if (body && m_rigid == body && body->m_type == BT_PHYSX_TGS_DYNAMIC)
	{
		body->m_linearVelocity = velocity.getLinear();
		body->m_scaledAngularVelocity = velocity.getAngular();
	}
}

btConstraintStatus btPhysXTgsEndpoint::computePairResponse(const btPhysXTgsEndpoint (&endpoints)[2],
	const btSpatialForceVector (&rows)[2], const btScalar (&linear)[2], const btScalar (&angular)[2],
	bool coupleSameTree, btSpatialMotionVector (&deltas)[2], btScalar& response)
{
	for (int i = 0; i < 2; ++i)
	{
		const btPhysXTgsEndpoint& endpoint = endpoints[i];
		if (endpoint.m_articulation)
		{
			if (!endpoint.m_articulation->current() || endpoint.m_link < 0 ||
				endpoint.m_link >= endpoint.m_articulation->m_initialLinks.size()) return stale();
		}
		else if (!endpoint.m_world && (!endpoint.m_rigid || !endpoint.m_rigid->m_step)) return stale();
		if (!btConstraintScalarFinite(linear[i]) || !btConstraintScalarFinite(angular[i]) ||
			linear[i] < 0 || angular[i] < 0) return invalid("invalid endpoint mass scale");
	}
	const btSpatialForceVector impulse[] = {
		btSpatialForceVector(rows[0].getAngular() * angular[0], rows[0].getLinear() * linear[0]),
		btSpatialForceVector(rows[1].getAngular() * angular[1], rows[1].getLinear() * linear[1])};
	btPhysXArticulationVelocityDelta delta;
	response = 0;
	for (int i = 0; i < 2; ++i)
	{
		const btPhysXTgsEndpoint& body = endpoints[i];
		if (body.m_articulation)
		{
			const bool same = coupleSameTree && body.m_articulation == endpoints[1-i].m_articulation;
			if (i == 0 || !same)
			{
				const btConstraintStatus status = body.m_articulation->computeLinkResponse(body.m_link, impulse[i], delta,
					same ? endpoints[1-i].m_link : -1, impulse[1-i]);
				if (!status.isOk()) return status;
			}
			deltas[i] = delta.m_links[body.m_link];
		}
		else if (body.m_rigid && body.m_rigid->m_type == BT_PHYSX_TGS_DYNAMIC)
			deltas[i].setVector(impulse[i].getAngular(), rows[i].getLinear() * (body.m_rigid->m_initial.m_inverseMass * linear[i]));
		else
			deltas[i].setZero();
		response += deltas[i].dot(rows[i]);
	}
	return btConstraintScalarFinite(response) ? btConstraintStatus() : invalid("TGS unit impulse response overflow");
}

btConstraintStatus btPhysXTgsEndpoint::applyTreeImpulses(const btPhysXTgsEndpoint (&endpoints)[2], const btSpatialForceVector (&impulses)[2])
{
	btPhysXArticulationTgs* trees[] = {endpoints[0].m_articulation, endpoints[1].m_articulation};
	for (int i = 0; i < 2; ++i)
		if (trees[i] && (!trees[i]->current() || !trees[i]->m_iterationOpen ||
			endpoints[i].m_link < 0 || endpoints[i].m_link >= trees[i]->m_initialLinks.size())) return stale();
	btPhysXArticulationVelocityDelta delta[2];
	const bool same = trees[0] && trees[0] == trees[1];
	for (int i = 0; i < (same ? 1 : 2); ++i)
		if (trees[i])
		{
			btConstraintStatus status = trees[i]->computeLinkResponse(endpoints[i].m_link, impulses[i], delta[i],
				same ? endpoints[1].m_link : -1, impulses[1]);
			if (status.isOk()) status = trees[i]->validateContactDelta(delta[i]);
			if (!status.isOk()) return status;
		}
	for (int i = 0; i < (same ? 1 : 2); ++i)
		if (trees[i])
		{
			const btConstraintStatus status = trees[i]->addVelocity(delta[i], 1);
			if (!status.isOk()) return status;
			trees[i]->m_externalImpulses[endpoints[i].m_link] += impulses[i];
			if (same) trees[i]->m_externalImpulses[endpoints[1].m_link] += impulses[1];
		}
	return btConstraintStatus();
}
