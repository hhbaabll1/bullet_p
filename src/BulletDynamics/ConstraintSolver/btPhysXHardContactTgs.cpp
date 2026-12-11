// Scalar adaptation of PhysX CPU TGS and DyFrictionCorrelation.cpp at
// 7845321d31fa3619917ebe127ab5e08e73de0bdb.
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * Neither the name of NVIDIA CORPORATION nor the names of its contributors
//   may be used to endorse or promote products derived from this software
//   without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "btPhysXHardContactTgs.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include "LinearMath/btMinMax.h"

namespace
{
btConstraintStatus invalid(const char* message, int index = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

bool nonNegative(btScalar value)
{
	return value >= 0 && btConstraintScalarFinite(value);
}

bool nonNegative(const btVector3& value)
{
	return nonNegative(value.x()) && nonNegative(value.y()) && nonNegative(value.z());
}

const btScalar sameNormal = btScalar(.999f);

struct ContactRun
{
	int m_first, m_end, m_next;
};

struct ContactPatch
{
	btPhysXContactPatchState m_state;
	btVector3 m_worldNormal, m_min, m_max;
	int m_head, m_count, m_contactIds[2];
	ContactPatch() : m_worldNormal(0, 1, 0), m_min(0, 0, 0), m_max(0, 0, 0), m_head(-1), m_count(0)
	{
		m_contactIds[0] = m_contactIds[1] = -1;
	}
};

bool samePatch(const btPhysXContactPoint& point, const btVector3& normal, const btPhysXContactMaterial& material)
{
	return point.m_normal.dot(normal) >= sameNormal &&
		point.m_material.m_restitution == material.m_restitution &&
		point.m_material.m_staticFriction == material.m_staticFriction &&
		point.m_material.m_dynamicFriction == material.m_dynamicFriction;
}

void seedPatches(const btAlignedObjectArray<btPhysXContactPatchState>& previous,
	const btTransform& a, const btTransform& b, btScalar distance, btAlignedObjectArray<ContactPatch>& patches)
{
	const btTransform bToA = a.inverseTimes(b);
	for (int i = 0; i < previous.size(); ++i)
	{
		const btPhysXContactPatchState& state = previous[i];
		if (state.m_localNormal[0].dot(bToA.getBasis() * state.m_localNormal[1]) <= sameNormal) continue;
		bool close = true;
		for (int j = 0; close && j < state.m_anchorCount; ++j)
			close = btFabs((state.m_localAnchors[0][j] - bToA * state.m_localAnchors[1][j]).dot(state.m_localNormal[0])) < distance;
		if (!close) continue;
		ContactPatch& patch = patches.expand();
		patch.m_state = state;
		patch.m_worldNormal = a.getBasis() * state.m_localNormal[0];
	}
}

// Correlate contiguous runs, with later runs prepended to the patch.
bool buildPatches(const btAlignedObjectArray<btPhysXContactPoint>& points, const btTransform& a, const btTransform& b,
	btAlignedObjectArray<ContactRun>& runs,
	btAlignedObjectArray<ContactPatch>& patches)
{
	for (int first = 0; first < points.size();)
	{
		const btPhysXContactPoint& seed = points[first];
		btVector3 lower = seed.m_position;
		btVector3 upper = lower;
		int end = first + 1;
		while (end < points.size() && samePatch(points[end], seed.m_normal, seed.m_material))
		{
			lower.setMin(points[end].m_position);
			upper.setMax(points[end].m_position);
			++end;
		}
		int index = 0;
		while (index < patches.size() && !samePatch(seed, patches[index].m_worldNormal, patches[index].m_state.m_material)) ++index;
		if (index == patches.size() && index < BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES)
		{
			ContactPatch& patch = patches.expand();
			patch.m_worldNormal = seed.m_normal;
			patch.m_state.m_material = seed.m_material;
			patch.m_state.m_localNormal[0] = a.getBasis().transpose() * seed.m_normal;
			patch.m_state.m_localNormal[1] = b.getBasis().transpose() * seed.m_normal;
			patch.m_state.m_relativeRotation = (a.getRotation().inverse() * b.getRotation()).normalized();
		}
		if (index < patches.size())
		{
			ContactPatch& patch = patches[index];
			if (patch.m_count)
			{
				patch.m_min.setMin(lower);
				patch.m_max.setMax(upper);
			}
			else
			{
				patch.m_min = lower;
				patch.m_max = upper;
			}
			patch.m_count += end - first;
			// The CPU solver stores the normal row count in a byte.
			if (patch.m_count > 255) return false;
			const ContactRun run = {first, end, patch.m_head};
			patch.m_head = runs.size();
			runs.push_back(run);
		}
		first = end;
	}
	return true;
}

void growAnchors(ContactPatch& patch, const btAlignedObjectArray<btPhysXContactPoint>& points,
	const btAlignedObjectArray<ContactRun>& runs, const btTransform& a, const btTransform& b, btScalar offset)
{
	btPhysXContactPatchState& state = patch.m_state;
	if (state.m_anchorCount == 2)
	{
		const btScalar anchorSpread = (state.m_localAnchors[0][0] - state.m_localAnchors[0][1]).length2();
		if (4 * anchorSpread >= (patch.m_max - patch.m_min).length2()) return;
		state.m_anchorCount = 0;
	}
	btVector3 anchors[2];
	int count = state.m_anchorCount;
	if (count) anchors[0] = a * state.m_localAnchors[0][0];
	btScalar spread = 0;
	for (int current = patch.m_head; current >= 0; current = runs[current].m_next)
		for (int i = runs[current].m_first; i < runs[current].m_end; ++i)
		{
			if (points[i].m_separation >= offset) continue;
			const btVector3& point = points[i].m_position;
			if (!count)
			{
				patch.m_contactIds[0] = i;
				anchors[count++] = point;
				continue;
			}
			const btScalar toFirst = (point - anchors[0]).length2();
			if (count == 1)
			{
				if (toFirst > btScalar(1e-8f))
				{
					patch.m_contactIds[1] = i;
					anchors[count++] = point;
					spread = toFirst;
				}
				continue;
			}
			const btScalar toSecond = (point - anchors[1]).length2();
			const int replace = toFirst > toSecond ? 1 : 0;
			const btScalar newSpread = btMax(toFirst, toSecond);
			if (newSpread > spread)
			{
				patch.m_contactIds[replace] = i;
				anchors[replace] = point;
				spread = newSpread;
			}
		}
	for (int i = state.m_anchorCount; i < count; ++i)
	{
		state.m_localAnchors[0][i] = a.invXform(anchors[i]);
		state.m_localAnchors[1][i] = b.invXform(anchors[i]);
	}
	state.m_anchorCount = count;
}

void snapMomentArm(btVector3& cross, btScalar slop)
{
	for (int axis = 0; axis < 3; ++axis)
		if (btFabs(cross[axis]) < slop) cross[axis] = 0;
}
}

btConstraintStatus btPhysXTgsRigidBody::initialize(uint64_t step, const btPhysXContactEndpoint& endpoint,
	const btPhysXTgsRigidBodyState& initial)
{
	if (unsigned(endpoint.m_type) > BT_PHYSX_CONTACT_KINEMATIC)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "hard contact requires a rigid endpoint");
	if (!step || !btConstraintTransformValid(initial.m_pose) || !btConstraintVectorFinite(initial.m_linearVelocity) ||
		!btConstraintVectorFinite(initial.m_angularVelocity) || !nonNegative(initial.m_inverseMass) ||
		!nonNegative(initial.m_inverseInertia))
		return invalid("invalid rigid contact body state");

	btPhysXTgsRigidBody next;
	next.m_step = step;
	next.m_version = m_version + 1;
	next.m_type = endpoint.m_type;
	next.m_object = endpoint.m_shape.m_object;
	next.m_initial = initial;
	next.m_pose = initial.m_pose;
	next.m_deltaLinear.setZero();
	next.m_deltaScaledAngular.setZero();
	btVector3 sqrtInverse(0, 0, 0), sqrtInertia(0, 0, 0);
	if (endpoint.m_type == BT_PHYSX_CONTACT_DYNAMIC)
		for (int i = 0; i < 3; ++i)
		{
			sqrtInverse[i] = btSqrt(initial.m_inverseInertia[i]);
			if (sqrtInverse[i] > 0) sqrtInertia[i] = btScalar(1) / sqrtInverse[i];
		}
	const btMatrix3x3& basis = initial.m_pose.getBasis();
	next.m_sqrtInverseInertia = basis.scaled(sqrtInverse) * basis.transpose();
	next.m_sqrtInertia = basis.scaled(sqrtInertia) * basis.transpose();
	next.m_linearVelocity.setZero();
	next.m_scaledAngularVelocity.setZero();
	if (endpoint.m_type == BT_PHYSX_CONTACT_DYNAMIC)
	{
		const btConstraintStatus status = next.setVelocities(initial.m_linearVelocity, initial.m_angularVelocity);
		if (!status.isOk()) return status;
	}
	*this = next;
	return btConstraintStatus();
}

btPhysXTgsRigidBodyState btPhysXTgsRigidBody::getState() const
{
	btPhysXTgsRigidBodyState state = m_initial;
	if (m_type == BT_PHYSX_CONTACT_DYNAMIC)
	{
		state.m_pose = m_pose;
		state.m_linearVelocity = m_linearVelocity;
		state.m_angularVelocity = m_sqrtInverseInertia * m_scaledAngularVelocity;
	}
	return state;
}

btConstraintStatus btPhysXTgsRigidBody::setVelocities(const btVector3& linear, const btVector3& angular)
{
	if (!m_step) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "rigid contact body is uninitialized");
	if (m_type != BT_PHYSX_CONTACT_DYNAMIC)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "only dynamic contact velocities can be updated");
	const btVector3 scaled = m_sqrtInertia * angular;
	if (!btConstraintVectorFinite(linear) || !btConstraintVectorFinite(angular) ||
		!btConstraintVectorFinite(scaled) || !btConstraintVectorFinite(m_sqrtInverseInertia * scaled))
		return invalid("invalid rigid contact velocity");
	m_linearVelocity = linear;
	m_scaledAngularVelocity = scaled;
	return btConstraintStatus();
}

btConstraintStatus btPhysXTgsRigidBody::advance(btScalar positionDt)
{
	if (!m_step) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "rigid contact body is uninitialized");
	if (!(positionDt > 0) || !btConstraintScalarFinite(positionDt)) return invalid("invalid contact position timestep");
	if (m_type != BT_PHYSX_CONTACT_DYNAMIC) return btConstraintStatus();
	const btVector3 angular = m_sqrtInverseInertia * m_scaledAngularVelocity;
	const btVector3 deltaLinear = m_deltaLinear + m_linearVelocity * positionDt;
	const btVector3 deltaAngular = m_deltaScaledAngular + m_scaledAngularVelocity * positionDt;
	if (!btConstraintScalarFinite(angular.length() * positionDt) || !btConstraintVectorFinite(deltaLinear) ||
		!btConstraintVectorFinite(deltaAngular)) return invalid("rigid contact motion overflow");
	btTransform pose = m_pose;
	btPhysXTgsAdvancePose(pose, m_linearVelocity, angular, positionDt);
	if (!btConstraintTransformValid(pose)) return invalid("rigid contact pose overflow");
	m_pose = pose;
	m_deltaLinear = deltaLinear;
	m_deltaScaledAngular = deltaAngular;
	return btConstraintStatus();
}

btConstraintStatus btPhysXHardContactTgs::prepareJacobian(Jacobian& out, const btVector3& direction, const btVector3& crossA,
	const btVector3& crossB, btScalar normalLengthSquared, bool friction)
{
	out.m_direction = direction;
	const btVector3 cross[] = {crossA, crossB};
	for (int i = 0; i < 2; ++i)
		out.m_scaledCross[i] = m_bodies[i].m_rigid ? m_bodies[i].m_rigid->m_sqrtInverseInertia * cross[i] : cross[i];
	out.m_extendedIndex = -1;
	if (m_extended)
	{
		ExtendedResponse extended;
		out.m_unitResponse = 0;
		for (int i = 0; i < 2; ++i)
		{
			const btPhysXTgsContactBody& body = m_bodies[i];
			const btScalar sign = i == 0 ? btScalar(1) : btScalar(-1);
			const btSpatialForceVector row(sign * out.m_scaledCross[i], sign * direction);
			btSpatialMotionVector& delta = extended.m_delta[i];
			if (body.m_articulation)
			{
				const btSpatialForceVector impulse(row.getAngular() * m_inertiaScale[i], row.getLinear() * m_linearScale[i]);
				btPhysXArticulationVelocityDelta response;
				const btConstraintStatus status = body.m_articulation->computeLinkResponse(body.m_link, impulse, response);
				if (!status.isOk()) return status;
				delta = response.m_links[body.m_link];
			}
			else
				delta.setVector(row.getAngular() * m_inertiaScale[i], row.getLinear() * m_inverseMass[i]);
			out.m_unitResponse += delta.dot(row);
		}
		out.m_extendedIndex = m_extendedResponses.size();
		m_extendedResponses.push_back(extended);
	}
	else
		out.m_unitResponse = normalLengthSquared * (m_inverseMass[0] + m_inverseMass[1]) +
			out.m_scaledCross[0].length2() * m_inertiaScale[0] + out.m_scaledCross[1].length2() * m_inertiaScale[1];
	const btScalar threshold = m_extended && friction ? btScalar(FLT_EPSILON) : btScalar(0);
	const btScalar denominator = out.m_unitResponse + m_cfm;
	out.m_inverseResponse = out.m_unitResponse > threshold ? btScalar(1) / denominator : btScalar(0);
	if (!btConstraintScalarFinite(denominator) || !btConstraintScalarFinite(out.m_inverseResponse))
		return invalid("contact impulse response overflow");
	return btConstraintStatus();
}

bool btPhysXHardContactTgs::Row::prepareSpring(const btPhysXContactMaterial& material, btConstraintSpringMode mode,
	btScalar dt, bool enableDamping)
{
	const btScalar spring = dt * material.m_restitution;
	const btScalar damping = enableDamping ? material.m_damping : btScalar(0);
	const btScalar coefficient = dt * (damping - spring);
	const bool acceleration = mode == BT_CONSTRAINT_ACCELERATION_SPRING;
	const btScalar response = acceleration ? btScalar(1) : m_jacobian.m_unitResponse;
	const btScalar denominator = btScalar(1) + coefficient * response;
	if (!btConstraintScalarFinite(denominator)) return false;
	const btScalar gain = btScalar(1) / denominator;
	const btScalar mass = acceleration ? m_jacobian.m_inverseResponse : btScalar(1);
	m_velocityMultiplier = (gain * coefficient) * mass;
	m_biasCoefficient = spring * (gain * response);
	return btConstraintScalarFinite(m_velocityMultiplier) && btConstraintScalarFinite(m_biasCoefficient);
}

btConstraintStatus btPhysXHardContactTgs::prepareAnchor(const btPhysXContactFrame& frame, const btPhysXContactPatchState& state,
	const btPhysXTgsRigidBodyState (&initial)[2], const btVector3 (&axes)[2], int patch, int anchor,
	int pointIndex, int targetIndex, btScalar normalLengthSquared)
{
	const btTransform& poseA = initial[0].m_pose;
	const btTransform& poseB = initial[1].m_pose;
	const btVector3 ra = poseA.getBasis() * state.m_localAnchors[0][anchor];
	const btVector3 rb = poseB.getBasis() * state.m_localAnchors[1][anchor];
	const btVector3 error = (ra - rb) + (poseA.getOrigin() - poseB.getOrigin());
	const btVector3& target = frame.m_input.m_points[targetIndex].m_targetVelocity;
	Anchor rows;
	for (int i = 0; i < 2; ++i)
	{
		const btVector3& axis = axes[i];
		btVector3 crossA = ra.cross(axis);
		btVector3 crossB = rb.cross(axis);
		snapMomentArm(crossA, frame.m_offsetSlop);
		snapMomentArm(crossB, frame.m_offsetSlop);
		Tangent& row = rows.m_tangents[i];
		row.m_error = axis.dot(error);
		row.m_targetVelocity = axis.dot(target);
		const btConstraintStatus status = prepareJacobian(row.m_jacobian, axis, crossA, crossB, normalLengthSquared, true);
		if (!status.isOk()) return status;
		const btVector3 arms[] = {crossA, crossB};
		for (int endpoint = 0; endpoint < 2; ++endpoint)
			if (frame.m_input.m_endpoints[endpoint].m_type == BT_PHYSX_CONTACT_KINEMATIC)
			{
				// The extended path projects its kinematic target on the solver angular Jacobian.
				const btVector3& arm = m_extended ? row.m_jacobian.m_scaledCross[endpoint] : arms[endpoint];
				const btScalar speed = axis.dot(initial[endpoint].m_linearVelocity) + arm.dot(initial[endpoint].m_angularVelocity);
				row.m_targetVelocity += endpoint == 0 ? -speed : speed;
			}
		if (!btConstraintScalarFinite(row.m_error) || !btConstraintScalarFinite(row.m_targetVelocity))
			return invalid("contact friction preparation overflow", frame.m_sourceIndices[pointIndex]);
	}
	const btPhysXContactFrictionImpulse feedback = {{axes[0], axes[1]}, {0, 0}, frame.m_sourceIndices[pointIndex], patch, anchor};
	m_anchors.push_back(rows);
	m_frictionImpulses.push_back(feedback);
	return btConstraintStatus();
}

btConstraintStatus btPhysXHardContactTgs::prepareTorsion(const btVector3& normal, btScalar radius, int patch)
{
	Torsion row;
	row.m_targetVelocity = 0;
	// Extended TGS torsion has a zero target, including against kinematics.
	if (!m_extended)
		for (int i = 0; i < 2; ++i)
			if (m_bodies[i].m_rigid->m_type == BT_PHYSX_CONTACT_KINEMATIC)
				row.m_targetVelocity = normal.dot(m_bodies[i].m_rigid->m_initial.m_angularVelocity);
	if (!nonNegative(radius) || !btConstraintScalarFinite(row.m_targetVelocity))
		return invalid("contact torsional preparation overflow", patch);
	const btConstraintStatus status = prepareJacobian(row.m_jacobian, btVector3(0, 0, 0), normal, normal, 0, true);
	if (!status.isOk()) return status;
	const btPhysXContactTorsionalImpulse feedback = {normal, radius, 0, patch};
	m_torsionRows.push_back(row);
	m_torsionalImpulses.push_back(feedback);
	return btConstraintStatus();
}

btConstraintStatus btPhysXHardContactTgs::prepare(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a,
	const btPhysXTgsRigidBody& b, btScalar dt, int positions, int velocities)
{
	return prepareBlock(frame, btPhysXTgsContactBody(a), btPhysXTgsContactBody(b), dt, positions, velocities, false, false, 0);
}

btConstraintStatus btPhysXHardContactTgs::prepareNormal(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a,
	const btPhysXTgsRigidBody& b, btScalar dt, int positions, int velocities)
{
	return prepareNormal(frame, btPhysXTgsContactBody(a), btPhysXTgsContactBody(b), dt, positions, velocities);
}

btConstraintStatus btPhysXHardContactTgs::preparePatch(const btPhysXContactFrame& frame, const btPhysXTgsRigidBody& a,
	const btPhysXTgsRigidBody& b, btScalar dt, int positions, int velocities, const btPhysXContactPatchCache* cache)
{
	return preparePatch(frame, btPhysXTgsContactBody(a), btPhysXTgsContactBody(b), dt, positions, velocities, cache);
}

btConstraintStatus btPhysXHardContactTgs::prepareNormal(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a,
	const btPhysXTgsContactBody& b, btScalar dt, int positions, int velocities)
{
	return prepareBlock(frame, a, b, dt, positions, velocities, true, false, 0);
}

btConstraintStatus btPhysXHardContactTgs::preparePatch(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a,
	const btPhysXTgsContactBody& b, btScalar dt, int positions, int velocities, const btPhysXContactPatchCache* cache)
{
	return prepareBlock(frame, a, b, dt, positions, velocities, true, true, cache);
}

btConstraintStatus btPhysXHardContactTgs::bindEndpoint(int index, const btPhysXTgsContactBody& body,
	const btPhysXContactEndpoint& endpoint, uint64_t serial, btPhysXTgsRigidBodyState& initial)
{
	m_bodies[index] = body;
	m_linearScale[index] = endpoint.m_inverseMassScale;
	m_inertiaScale[index] = endpoint.m_inverseInertiaScale;
	if (!nonNegative(m_linearScale[index]) || !nonNegative(m_inertiaScale[index]) ||
		!nonNegative(endpoint.m_maxDepenetrationVelocity)) return invalid("invalid contact response scale", index);
	const btConstraintStatus stale(BT_CONSTRAINT_STALE_FRAME, "contact endpoint does not match the prepared step", index);
	if (body.m_articulation)
	{
		btPhysXArticulationTgs& tree = *body.m_articulation;
		if (!tree.current() || tree.m_iteration != 0 || tree.m_step.m_dt != m_step.m_dt ||
			tree.m_step.m_positions != m_step.m_positions || tree.m_step.m_iterations != m_step.m_iterations ||
			body.m_link < 0 || body.m_link >= tree.m_initialLinks.size() || endpoint.m_type != BT_PHYSX_CONTACT_ARTICULATION ||
			!(endpoint.m_shape.m_object == btConstraintObjectRef(tree.m_tree->getId(), BT_CONSTRAINT_MULTIBODY_LINK, body.m_link - 1)))
			return stale;
		initial.m_pose = tree.m_initialLinks[body.m_link].m_comWorld;
		initial.m_linearVelocity = tree.m_linkVelocity[body.m_link].getLinear();
		initial.m_angularVelocity = tree.m_linkVelocity[body.m_link].getAngular();
		m_bodyVersions[index] = tree.m_stepVersion;
		btScalar cfm;
		const btConstraintStatus status = tree.prepareLinkCfm(*tree.m_tree, body.m_link, cfm);
		if (!status.isOk()) return status;
		m_cfm = btMax(m_cfm, cfm);
	}
	else
	{
		const btPhysXTgsRigidBody* rigid = body.m_rigid;
		if (!rigid || rigid->m_step != serial || !(rigid->m_object == endpoint.m_shape.m_object) || rigid->m_type != endpoint.m_type)
			return stale;
		initial = rigid->m_initial;
		m_bodyVersions[index] = rigid->m_version;
		if (rigid->m_type == BT_PHYSX_CONTACT_STATIC)
		{
			initial.m_linearVelocity.setZero();
			initial.m_angularVelocity.setZero();
		}
		if (rigid->m_type == BT_PHYSX_CONTACT_DYNAMIC)
			m_inverseMass[index] = initial.m_inverseMass * m_linearScale[index];
		if (!nonNegative(m_inverseMass[index])) return invalid("contact inverse mass overflow", index);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXHardContactTgs::prepareBlock(const btPhysXContactFrame& frame, const btPhysXTgsContactBody& a,
	const btPhysXTgsContactBody& b, btScalar dt, int positions, int velocities, bool allowCompliant, bool patchFriction,
	const btPhysXContactPatchCache* cache)
{
	const btPhysXContactPairInput& input = frame.m_input;
	if (!input.m_step || input.m_points.size() != frame.m_sourceIndices.size() ||
		input.m_points.size() > BT_PHYSX_CONTACT_MAX_POINTS || !btConstraintScalarFinite(frame.m_restDistance) ||
		!nonNegative(frame.m_offsetSlop) || !(dt > 0) || !btConstraintScalarFinite(dt) ||
		!btPhysXTgsValidIterationCounts(positions, velocities)) return invalid("invalid rigid contact frame");
	if ((a.m_rigid && a.m_rigid == b.m_rigid) || (a.m_articulation && a.m_articulation == b.m_articulation && a.m_link == b.m_link))
		return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "contact endpoints must be distinct");
	if (!nonNegative(input.m_parameters.m_bounceThresholdVelocity) || input.m_parameters.m_bounceThresholdVelocity == 0)
		return invalid("invalid contact bounce threshold");
	const btScalar frictionOffset = input.m_parameters.m_frictionOffsetThreshold + frame.m_restDistance;
	if (patchFriction && (!nonNegative(input.m_parameters.m_frictionOffsetThreshold) ||
			!btConstraintScalarFinite(frictionOffset) || !nonNegative(input.m_parameters.m_frictionCorrelationDistance) ||
			input.m_parameters.m_frictionCorrelationDistance == 0))
		return invalid("invalid contact friction distances");
	if (patchFriction && (!nonNegative(frame.m_torsionalPatchRadius) || !nonNegative(frame.m_minTorsionalPatchRadius)))
		return invalid("invalid contact torsional radii");
	const bool hasTorsion = patchFriction && (frame.m_torsionalPatchRadius > 0 || frame.m_minTorsionalPatchRadius > 0);
	for (int i = 0; i < input.m_points.size(); ++i)
	{
		const btPhysXContactPoint& p = input.m_points[i];
		if (!allowCompliant && p.m_material.m_restitution < 0)
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "compliant contact has no hard-normal row", frame.m_sourceIndices[i]);
		if (frame.m_sourceIndices[i] < 0 || !btConstraintVectorFinite(p.m_position) ||
			!btConstraintVectorFinite(p.m_normal) || !(btFabs(p.m_normal.length() - 1) < btScalar(1e-3)) ||
			!btConstraintVectorFinite(p.m_targetVelocity) || !btConstraintScalarFinite(p.m_separation) ||
			!nonNegative(p.m_maxImpulse) || !btConstraintScalarFinite(p.m_material.m_restitution) || p.m_material.m_restitution > 1 ||
			(p.m_material.m_restitution < 0 && !nonNegative(p.m_material.m_damping)) ||
			(patchFriction && (!nonNegative(p.m_material.m_staticFriction) || !nonNegative(p.m_material.m_dynamicFriction))))
			return invalid("invalid rigid contact point", frame.m_sourceIndices[i]);
	}

	btPhysXHardContactTgs next;
	next.m_step = btPhysXTgsStep(dt, positions, velocities);
	next.m_extended = a.m_articulation || b.m_articulation;
	const btScalar inversePositionDt = btScalar(1) / next.m_step.m_positionDt;
	const btScalar inverseDt = btScalar(1) / dt;
	if (!btConstraintScalarFinite(inversePositionDt) || !btConstraintScalarFinite(inverseDt))
		return invalid("rigid contact timestep reciprocal overflow");
	const btScalar scale = btMin(btScalar(.8), btScalar(2) * btSqrt(inverseDt / inversePositionDt));
	next.m_frictionScale = scale;
	// Extended contact keeps its bias on newly grown anchors even when importing history is disabled.
	next.m_frictionBias = next.m_extended ? inversePositionDt * btScalar(.8) :
		(input.m_disableStrongFriction ? btScalar(0) : inversePositionDt * scale);
	const btPhysXTgsContactBody bodies[] = {a, b};
	btPhysXTgsRigidBodyState initial[2];
	for (int i = 0; i < 2; ++i)
	{
		const btConstraintStatus status = next.bindEndpoint(i, bodies[i], input.m_endpoints[i], input.m_step, initial[i]);
		if (!status.isOk()) return status;
	}
	if (a.m_articulation && b.m_articulation && a.m_articulation != b.m_articulation &&
		a.m_articulation->m_tree->getId() == b.m_articulation->m_tree->getId())
		return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID, "one prepared step is required per articulation ID");
	const btScalar maxDepenetrationVelocity = btMin(input.m_endpoints[0].m_maxDepenetrationVelocity,
		input.m_endpoints[1].m_maxDepenetrationVelocity);

	btAlignedObjectArray<ContactRun> runs;
	btAlignedObjectArray<ContactPatch> patches;
	const btTransform& poseA = initial[0].m_pose;
	const btTransform& poseB = initial[1].m_pose;
	const bool kinematicA = input.m_endpoints[0].m_type == BT_PHYSX_CONTACT_KINEMATIC;
	const bool kinematicB = input.m_endpoints[1].m_type == BT_PHYSX_CONTACT_KINEMATIC;
	const btAlignedObjectArray<btPhysXContactPatchState>* previous = patchFriction && cache ? cache->previousPatches(frame) : 0;
	if (previous) seedPatches(*previous, poseA, poseB, input.m_parameters.m_frictionCorrelationDistance, patches);
	if (!buildPatches(input.m_points, poseA, poseB, runs, patches)) return invalid("too many normal rows in one contact patch");
	for (int iPatch = 0; iPatch < patches.size(); ++iPatch)
	{
		ContactPatch& group = patches[iPatch];
		if (!group.m_count) continue;
		const int patchIndex = next.m_patches.size();
		const int firstIndex = runs[group.m_head].m_first;
		const btPhysXContactPoint& first = input.m_points[firstIndex];
		const btVector3& normal = first.m_normal;
		const btScalar normalLengthSquared = normal.length2();
		const btConstraintSpringMode springMode = first.m_material.getSpringMode();
		const bool compliant = springMode != BT_CONSTRAINT_NO_SPRING;
		Patch patch = {next.m_rows.size(), group.m_count, next.m_anchors.size(), 0, -1,
			first.m_material.m_staticFriction, first.m_material.m_dynamicFriction,
			compliant && !next.m_extended ? btScalar(FLT_MAX) : maxDepenetrationVelocity, 0};
		btScalar deepestSeparation = 0;
		const btScalar linearA = normal.dot(initial[0].m_linearVelocity);
		const btScalar linearB = normal.dot(initial[1].m_linearVelocity);
		const btScalar linearRelative = linearA - linearB;
		for (int current = group.m_head; current >= 0; current = runs[current].m_next)
			for (int i = runs[current].m_first; i < runs[current].m_end; ++i)
			{
				const btPhysXContactPoint& point = input.m_points[i];
				btVector3 crossA = (point.m_position - poseA.getOrigin()).cross(normal);
				btVector3 crossB = (point.m_position - poseB.getOrigin()).cross(normal);
				const btScalar angularA = crossA.dot(initial[0].m_angularVelocity);
				const btScalar angularB = crossB.dot(initial[1].m_angularVelocity);
				const btScalar relativeVelocity = (linearA + angularA) - (linearB + angularB);
				// The incoming speed uses the original arms. Slop snaps only
				// the moment arms used by the prepared response and solve.
				const btScalar slopScale = linearRelative == 0 ? (next.m_extended ? btScalar(1) : btScalar(FLT_MAX)) :
					btMax(btScalar(1), (angularA - angularB) / linearRelative);
				const btScalar slop = frame.m_offsetSlop > 0 ? slopScale * frame.m_offsetSlop : btScalar(0);
				if (slop > 0)
				{
					snapMomentArm(crossA, slop);
					snapMomentArm(crossB, slop);
				}
				Row row;
				const btConstraintStatus status = next.prepareJacobian(row.m_jacobian, normal, crossA, crossB, normalLengthSquared);
				if (!status.isOk()) return status;
				const btScalar separation = point.m_separation - frame.m_restDistance;
				if (hasTorsion) deepestSeparation = btMin(deepestSeparation, next.m_extended ? point.m_separation : separation);
				const btScalar restitution = first.m_material.m_restitution;
				// Prediction uses the original relative velocity over the whole frame.
				const bool willClose = -relativeVelocity > separation * inverseDt;
				const bool bounce = restitution > 0 && relativeVelocity < -input.m_parameters.m_bounceThresholdVelocity && willClose;
				row.m_targetVelocity = point.m_targetVelocity.dot(normal);
				row.m_separation = separation;
				if (bounce)
				{
					row.m_targetVelocity -= restitution * relativeVelocity;
					row.m_separation += row.m_targetVelocity * (dt + separation / relativeVelocity);
				}
				if (compliant)
				{
					if (!row.prepareSpring(first.m_material, springMode, next.m_step.m_positionDt, separation <= 0 || willClose))
						return invalid("compliant contact preparation overflow", frame.m_sourceIndices[i]);
				}
				else
				{
					row.m_velocityMultiplier = row.m_jacobian.m_inverseResponse;
					row.m_biasCoefficient = -inversePositionDt * (separation > 0 ? btScalar(1) : scale);
				}
				if (next.m_extended && patchFriction)
					patch.m_minNormalLoad += btMax(btScalar(0),
						(row.m_targetVelocity - separation * inverseDt - relativeVelocity) * row.m_velocityMultiplier);
				if (kinematicA)
					row.m_targetVelocity -= linearA + (next.m_extended ? crossA.dot(initial[0].m_angularVelocity) : angularA);
				if (kinematicB)
					row.m_targetVelocity += linearB + (next.m_extended ? crossB.dot(initial[1].m_angularVelocity) : angularB);
				row.m_maxImpulse = point.m_maxImpulse;
				if (!btConstraintScalarFinite(relativeVelocity) || !btConstraintScalarFinite(row.m_targetVelocity) ||
					!btConstraintScalarFinite(row.m_separation) || !btConstraintScalarFinite(row.m_biasCoefficient))
					return invalid("rigid contact preparation overflow", frame.m_sourceIndices[i]);
				next.m_rows.push_back(row);
				const btPhysXContactNormalImpulse impulse = {frame.m_sourceIndices[i], patchIndex, 0};
				next.m_impulses.push_back(impulse);
			}
		if (patchFriction)
		{
			patch.m_minNormalLoad = (patch.m_minNormalLoad / btScalar(patch.m_normalCount)) * btScalar(.25);
			if (!btConstraintScalarFinite(patch.m_minNormalLoad)) return invalid("contact predicted load overflow", patchIndex);
			growAnchors(group, input.m_points, runs, poseA, poseB, frictionOffset);
			next.m_patchStates.push_back(group.m_state);
			if (group.m_state.m_anchorCount && !(first.m_material.m_flags & BT_PHYSX_CONTACT_DISABLE_FRICTION))
			{
				const btVector3 relative = initial[0].m_linearVelocity - initial[1].m_linearVelocity;
				btVector3 t0 = relative - normal * normal.dot(relative);
				if (t0.length2() <= btScalar(.0001f))
					t0 = btFabs(normal.x()) < btScalar(.70710678f) ? btVector3(0, -normal.z(), normal.y()) :
						btVector3(-normal.y(), normal.x(), 0);
				t0.normalize();
				const btVector3 axes[] = {t0, normal.cross(t0).normalized()};
				patch.m_anchorCount = group.m_state.m_anchorCount;
				for (int anchor = 0; anchor < patch.m_anchorCount; ++anchor)
				{
					const int point = group.m_contactIds[anchor] < 0 ? firstIndex : group.m_contactIds[anchor];
					const int targetPoint = next.m_extended ? firstIndex : point;
					const btConstraintStatus status = next.prepareAnchor(frame, group.m_state, initial, axes, patchIndex, anchor,
						point, targetPoint, normalLengthSquared);
					if (!status.isOk()) return status;
				}
				if (hasTorsion && patch.m_anchorCount == 1)
				{
					const btScalar radius = btMax(frame.m_minTorsionalPatchRadius,
						btSqrt(-deepestSeparation * frame.m_torsionalPatchRadius));
					patch.m_torsionalIndex = next.m_torsionRows.size();
					const btConstraintStatus status = next.prepareTorsion(normal, radius, patchIndex);
					if (!status.isOk()) return status;
				}
			}
		}
		next.m_patches.push_back(patch);
	}
	for (int i = 0; i < 2; ++i)
		if (bodies[i].m_articulation) bodies[i].m_articulation->trackLinkMotion();
	*this = next;
	return btConstraintStatus();
}

btScalar btPhysXHardContactTgs::Jacobian::project(const btVector3& relativeLinear, const btVector3& angularA,
	const btVector3& angularB) const
{
	return m_direction.dot(relativeLinear) + m_scaledCross[0].dot(angularA) - m_scaledCross[1].dot(angularB);
}

void btPhysXHardContactTgs::applyImpulse(const Jacobian& jacobian, btScalar impulse,
	btVector3 (&linear)[2], btVector3 (&angular)[2], btSpatialForceVector (&treeImpulses)[2], bool angularOnly) const
{
	if (jacobian.m_extendedIndex >= 0)
	{
		const ExtendedResponse& extended = m_extendedResponses[jacobian.m_extendedIndex];
		for (int i = 0; i < 2; ++i)
		{
			linear[i] += extended.m_delta[i].getLinear() * impulse;
			angular[i] += extended.m_delta[i].getAngular() * impulse;
			if (m_bodies[i].m_articulation)
			{
				const btScalar signedImpulse = i == 0 ? impulse : -impulse;
				if (!angularOnly) treeImpulses[i].addLinear(jacobian.m_direction * (signedImpulse * m_linearScale[i]));
				treeImpulses[i].addAngular(jacobian.m_scaledCross[i] * (signedImpulse * m_inertiaScale[i]));
			}
		}
		return;
	}
	if (!angularOnly)
	{
		linear[0] += jacobian.m_direction * (impulse * m_inverseMass[0]);
		linear[1] -= jacobian.m_direction * (impulse * m_inverseMass[1]);
	}
	angular[0] += jacobian.m_scaledCross[0] * (impulse * m_inertiaScale[0]);
	angular[1] -= jacobian.m_scaledCross[1] * (impulse * m_inertiaScale[1]);
}

btConstraintStatus btPhysXHardContactTgs::commitTreeImpulses(const btSpatialForceVector (&treeImpulses)[2]) const
{
	btPhysXArticulationTgs* trees[] = {m_bodies[0].m_articulation, m_bodies[1].m_articulation};
	const bool sameTree = trees[0] && trees[0] == trees[1];
	if (sameTree) trees[1] = 0;
	btPhysXArticulationVelocityDelta deltas[2];
	for (int i = 0; i < 2; ++i)
	{
		if (!trees[i]) continue;
		const btConstraintStatus status = sameTree ?
			trees[i]->computeLinkResponse(m_bodies[i].m_link, treeImpulses[i], deltas[i], m_bodies[1].m_link, treeImpulses[1]) :
			trees[i]->computeLinkResponse(m_bodies[i].m_link, treeImpulses[i], deltas[i]);
		if (!status.isOk()) return status;
		const btConstraintStatus valid = trees[i]->validateContactDelta(deltas[i]);
		if (!valid.isOk()) return valid;
	}
	// Validate both responses before publishing either. A same-tree pair is
	// applied once, with both endpoint wrenches in that response.
	for (int i = 0; i < 2; ++i)
		if (trees[i])
		{
			const btConstraintStatus status = trees[i]->addVelocity(deltas[i], 1);
			if (!status.isOk()) return status;
		}
	return btConstraintStatus();
}

btConstraintStatus btPhysXHardContactTgs::solveIteration(btPhysXTgsRigidBody& a, btPhysXTgsRigidBody& b)
{
	return solveIteration(&a, &b);
}

btConstraintStatus btPhysXHardContactTgs::solveIteration(btPhysXTgsRigidBody* a, btPhysXTgsRigidBody* b)
{
	const btConstraintStatus stale(BT_CONSTRAINT_STALE_FRAME, "contact iteration is out of sequence");
	if (m_iteration >= m_step.m_iterations) return stale;
	btPhysXTgsRigidBody* rigids[] = {a, b};
	btVector3 linear[2], angular[2], linearMotion[2], angularMotion[2];
	btSpatialForceVector treeImpulses[2];
	for (int i = 0; i < 2; ++i)
	{
		const btPhysXTgsContactBody& body = m_bodies[i];
		if (body.m_rigid != rigids[i]) return stale;
		if (body.m_articulation)
		{
			const btPhysXArticulationTgs& tree = *body.m_articulation;
			if (!tree.current() || !tree.m_iterationOpen || tree.m_stepVersion != m_bodyVersions[i] || tree.m_iteration != m_iteration)
				return stale;
			linear[i] = tree.m_linkVelocity[body.m_link].getLinear();
			angular[i] = tree.m_linkVelocity[body.m_link].getAngular();
			linearMotion[i] = tree.m_linkDeltaMotion[body.m_link].getLinear();
			angularMotion[i] = tree.m_linkDeltaMotion[body.m_link].getAngular();
		}
		else
		{
			const btPhysXTgsRigidBody* rigid = rigids[i];
			if (!rigid || rigid->m_version != m_bodyVersions[i]) return stale;
			linear[i] = rigid->m_linearVelocity;
			angular[i] = rigid->m_scaledAngularVelocity;
			linearMotion[i] = rigid->m_deltaLinear;
			angularMotion[i] = rigid->m_deltaScaledAngular;
		}
	}
	const bool position = m_step.isPositionIteration(m_iteration);
	const btScalar elapsed = m_step.elapsedPositionTime(m_iteration);
	const btVector3 deltaLinear = linearMotion[0] - linearMotion[1];
	btScalar normals[BT_PHYSX_CONTACT_MAX_POINTS];
	btScalar tangents[2 * BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES][2];
	btScalar torsion[BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES];
	bool sliding[BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES];

	for (int p = 0; p < m_patches.size(); ++p)
	{
		const Patch& patch = m_patches[p];
		btScalar load = 0;
		for (int i = patch.m_firstNormal; i < patch.m_firstNormal + patch.m_normalCount; ++i)
		{
			const Row& row = m_rows[i];
			const Jacobian& jac = row.m_jacobian;
			const btScalar correction = jac.project(deltaLinear, angularMotion[0], angularMotion[1]) - row.m_targetVelocity * elapsed;
			const btScalar separation = row.m_separation + correction;
			const btScalar projectedSeparation = position ? separation : btMax(btScalar(0), separation);
			const btScalar bias = btMin(patch.m_maxDepenetrationVelocity, row.m_biasCoefficient * projectedSeparation);
			const btScalar speed = jac.project(linear[0] - linear[1], angular[0], angular[1]);
			const btScalar change = bias * jac.m_inverseResponse + (row.m_targetVelocity - speed) * row.m_velocityMultiplier;
			if (!btConstraintScalarFinite(separation) || !btConstraintScalarFinite(change))
				return invalid("rigid contact impulse overflow", m_impulses[i].m_sourceIndex);
			const btScalar old = m_impulses[i].m_impulse;
			normals[i] = btMin(old + btMax(change, -old), row.m_maxImpulse);
			applyImpulse(jac, normals[i] - old, linear, angular, treeImpulses);
			load += normals[i];
		}
		sliding[p] = false;
		if (!patch.m_anchorCount) continue;
		load = btMax(load, patch.m_minNormalLoad);
		const btScalar anchorScale = patch.m_anchorCount == 2 ? btScalar(.5) : btScalar(1);
		const btScalar staticLoad = patch.m_staticFriction * load;
		const btScalar dynamicLoad = patch.m_dynamicFriction * load;
		const btScalar staticLimit = staticLoad * anchorScale;
		const btScalar dynamicLimit = dynamicLoad * anchorScale;
		if (!btConstraintScalarFinite(staticLimit) || !btConstraintScalarFinite(dynamicLimit))
			return invalid("contact friction limits overflow", p);
		for (int i = patch.m_firstAnchor; i < patch.m_firstAnchor + patch.m_anchorCount; ++i)
		{
			const Anchor& anchor = m_anchors[i];
			const btPhysXContactFrictionImpulse& old = m_frictionImpulses[i];
			const btVector3 velocity = linear[0] - linear[1];
			btScalar candidate[2];
			for (int axis = 0; axis < 2; ++axis)
			{
				const Tangent& row = anchor.m_tangents[axis];
				const Jacobian& jac = row.m_jacobian;
				const btScalar error = row.m_error + jac.project(deltaLinear, angularMotion[0], angularMotion[1]) -
					row.m_targetVelocity * elapsed;
				const btScalar speed = jac.project(velocity, angular[0], angular[1]);
				candidate[axis] = old.m_impulses[axis] + (row.m_targetVelocity - speed - m_frictionBias * error) *
					(m_frictionScale * jac.m_inverseResponse);
			}
			const btScalar length = btSqrt(candidate[0] * candidate[0] + candidate[1] * candidate[1]);
			if (!btConstraintScalarFinite(length)) return invalid("contact friction impulse overflow", old.m_sourceIndex);
			const bool slips = length > staticLimit;
			const btScalar scale = slips ? btMin(dynamicLimit, length) / length : btScalar(1);
			sliding[p] |= slips;
			for (int axis = 1; axis >= 0; --axis)
			{
				tangents[i][axis] = candidate[axis] * scale;
				applyImpulse(anchor.m_tangents[axis].m_jacobian, tangents[i][axis] - old.m_impulses[axis], linear, angular, treeImpulses);
			}
		}
		const int twist = patch.m_torsionalIndex;
		if (twist >= 0)
		{
			const Torsion& row = m_torsionRows[twist];
			const btPhysXContactTorsionalImpulse& old = m_torsionalImpulses[twist];
			const btScalar speed = row.m_jacobian.project(btVector3(0, 0, 0), angular[0], angular[1]);
			const btScalar candidate = old.m_impulse + (row.m_targetVelocity - speed) *
				(m_frictionScale * row.m_jacobian.m_inverseResponse);
			const btScalar staticTwist = staticLoad * old.m_effectiveRadius;
			const btScalar dynamicTwist = dynamicLoad * old.m_effectiveRadius;
			if (!btConstraintScalarFinite(candidate) || !btConstraintScalarFinite(staticTwist) || !btConstraintScalarFinite(dynamicTwist))
				return invalid("contact torsional impulse overflow", p);
			const bool slips = btFabs(candidate) > staticTwist;
			torsion[twist] = slips ? btClamped(candidate, -dynamicTwist, dynamicTwist) : candidate;
			sliding[p] |= slips;
			applyImpulse(row.m_jacobian, torsion[twist] - old.m_impulse, linear, angular, treeImpulses, true);
		}
	}
	for (int i = 0; i < 2; ++i)
		if (!btConstraintVectorFinite(linear[i]) || !btConstraintVectorFinite(angular[i]) ||
			(rigids[i] && !btConstraintVectorFinite(rigids[i]->m_sqrtInverseInertia * angular[i])))
			return invalid("contact velocity overflow", i);
	if (m_extended)
	{
		const btConstraintStatus status = commitTreeImpulses(treeImpulses);
		if (!status.isOk()) return status;
	}
	for (int i = 0; i < 2; ++i)
		if (rigids[i])
		{
			rigids[i]->m_linearVelocity = linear[i];
			rigids[i]->m_scaledAngularVelocity = angular[i];
		}
	for (int i = 0; i < m_impulses.size(); ++i) m_impulses[i].m_impulse = normals[i];
	for (int i = 0; i < m_frictionImpulses.size(); ++i)
		for (int axis = 0; axis < 2; ++axis)
			m_frictionImpulses[i].m_impulses[axis] = tangents[i][axis];
	for (int i = 0; i < m_torsionalImpulses.size(); ++i) m_torsionalImpulses[i].m_impulse = torsion[i];
	for (int i = 0; i < m_patchStates.size(); ++i) m_patchStates[i].m_broken = sliding[i];
	++m_iteration;
	return btConstraintStatus();
}

namespace
{
enum class ContactStepMode { Hard, Normal, Patch };

btConstraintStatus stepContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	const btPhysXTgsRigidBodyState (&bodies)[2], btPhysXTgsRigidBody (&working)[2], btPhysXHardContactTgs& solver,
	ContactStepMode mode, const btPhysXContactPatchCache* cache)
{
	for (int i = 0; i < 2; ++i)
	{
		const btConstraintStatus status = working[i].initialize(frame.m_input.m_step, frame.m_input.m_endpoints[i], bodies[i]);
		if (!status.isOk()) return status;
	}
	btConstraintStatus status;
	if (mode == ContactStepMode::Patch)
		status = solver.preparePatch(frame, working[0], working[1], dt, positions, velocities, cache);
	else if (mode == ContactStepMode::Normal)
		status = solver.prepareNormal(frame, working[0], working[1], dt, positions, velocities);
	else
		status = solver.prepare(frame, working[0], working[1], dt, positions, velocities);
	if (!status.isOk()) return status;
	const btPhysXTgsStep step(dt, positions, velocities);
	for (int i = 0; i < step.m_iterations; ++i)
	{
		status = solver.solveIteration(working[0], working[1]);
		if (!status.isOk()) return status;
		if (step.isPositionIteration(i))
			for (int body = 0; body < 2; ++body)
			{
				status = working[body].advance(step.m_positionDt);
				if (!status.isOk()) return status;
			}
	}
	return btConstraintStatus();
}

btConstraintStatus stepNormalContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses, ContactStepMode mode)
{
	btPhysXTgsRigidBody working[2];
	btPhysXHardContactTgs solver;
	const btConstraintStatus status = stepContact(frame, dt, positions, velocities, bodies, working, solver, mode, 0);
	if (!status.isOk()) return status;
	bodies[0] = working[0].getState();
	bodies[1] = working[1].getState();
	impulses = solver.getImpulses();
	return btConstraintStatus();
}
}

btConstraintStatus btStepPhysXHardContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses)
{
	return stepNormalContact(frame, dt, positions, velocities, bodies, impulses, ContactStepMode::Hard);
}

btConstraintStatus btStepPhysXNormalContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btAlignedObjectArray<btPhysXContactNormalImpulse>& impulses)
{
	return stepNormalContact(frame, dt, positions, velocities, bodies, impulses, ContactStepMode::Normal);
}

btConstraintStatus btStepPhysXPatchContact(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	btPhysXTgsRigidBodyState (&bodies)[2], btPhysXPatchContactResult& result, btPhysXContactPatchCache* cache)
{
	btPhysXTgsRigidBody working[2];
	btPhysXHardContactTgs solver;
	btConstraintStatus status = stepContact(frame, dt, positions, velocities, bodies, working, solver, ContactStepMode::Patch, cache);
	if (status.isOk() && cache) status = cache->commit(frame, solver.getPatchStates());
	if (!status.isOk()) return status;
	bodies[0] = working[0].getState();
	bodies[1] = working[1].getState();
	result.m_normalImpulses = solver.getImpulses();
	result.m_frictionImpulses = solver.getFrictionImpulses();
	result.m_patches = solver.getPatchStates();
	result.m_torsionalImpulses = solver.getTorsionalImpulses();
	return btConstraintStatus();
}
