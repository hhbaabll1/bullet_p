// PhysX 5.6.1 CPU articulation internal constraints, adapted for Bullet.
// Reference: DyCpuGpuArticulation.h, DyFeatherstoneArticulation.cpp,
// DyFeatherstoneForwardDynamic.cpp and DyFeatherstoneInverseDynamic.cpp
// at 7845321d31fa3619917ebe127ab5e08e73de0bdb.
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
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "btPhysXArticulationTgs.h"
#include "LinearMath/btMinMax.h"

#include <limits>

namespace
{
btConstraintStatus invalid(const char* message, int link)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, link);
}

bool hasAxisFriction(const btPhysXArticulationJointAxisParameters& axis)
{
	return axis.m_staticFrictionEffort != 0 || axis.m_viscousFrictionCoefficient != 0;
}

struct ImpulseBounds
{
	btScalar m_low, m_high;
};

ImpulseBounds positiveDriveBounds(btScalar velocityDeviation, btScalar maxVelocity,
	btScalar lowerSlope, btScalar upperSlope, btScalar impulse)
{
	// These comparisons use the tolerance of the PhysX float kernel.
	const btScalar epsilon = std::numeric_limits<float>::epsilon();
	const btScalar unbounded = std::numeric_limits<btScalar>::max();
	if (btFabs(upperSlope) < epsilon) return ImpulseBounds{-unbounded, unbounded};
	const btScalar upper = (velocityDeviation + maxVelocity) / upperSlope;
	if (btFabs(lowerSlope) < epsilon)
	{
		const btScalar difference = velocityDeviation - maxVelocity;
		return ImpulseBounds{difference >= epsilon ? unbounded : btScalar(0), upper};
	}
	const btScalar lower = (velocityDeviation - maxVelocity) / lowerSlope;
	if (lowerSlope >= 0)
		return ImpulseBounds{btMax(btScalar(0), lower), btMin(upper, impulse)};
	return ImpulseBounds{0, btMin(btMin(lower, upper), impulse)};
}

btScalar clampDriveToEnvelope(const btPhysXArticulationDriveEnvelope& envelope, btScalar dt,
	btScalar response, btScalar speed, btScalar previous, btScalar impulse)
{
	// Reflect the negative branch around the origin so both signs share the bounds.
	const btScalar sign = impulse > 0 ? btScalar(1) : btScalar(-1);
	const btScalar request = sign * impulse;
	const btScalar deviation = sign * (previous * response - speed);
	const btScalar gradient = envelope.m_speedEffortGradient / dt;
	const ImpulseBounds speedBounds = positiveDriveBounds(deviation, envelope.m_maxActuatorVelocity,
		response - gradient, response + gradient, request);
	const btScalar maxImpulse = dt * envelope.m_maxEffort;
	ImpulseBounds effortBounds = {-maxImpulse, maxImpulse};
	const btScalar resistance = dt * envelope.m_velocityDependentResistance;
	if (resistance != 0)
	{
		const btScalar slope = btScalar(1) / resistance;
		effortBounds = positiveDriveBounds(deviation, maxImpulse * slope, response - slope, response + slope, request);
	}
	const btScalar low = btMax(speedBounds.m_low, effortBounds.m_low);
	const btScalar high = btMin(speedBounds.m_high, effortBounds.m_high);
	return low <= high ? sign * btClamped(request, low, high) : btScalar(0);
}

btVector3 sphericalDriveError(const btPhysXArticulation& tree, const btPhysXArticulationState& state,
	int link, const btPhysXArticulationJointParameters& parameters)
{
	const btPhysXArticulationJointData& joint = *tree.getInboundJoint(link);
	btVector3 targetVector(0, 0, 0);
	for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d)
	{
		const btPhysXArticulationDof& dof = *tree.getDof(d);
		const btPhysXArticulationJointAxisParameters& axis = parameters.m_axes[dof.m_axis];
		if (axis.m_driveType != BT_PHYSX_ART_DRIVE_NONE) targetVector += dof.m_axisInChildCom * axis.m_targetPosition;
	}
	const btScalar targetAngle = targetVector.length();
	btQuaternion target(0, 0, 0, 1);
	if (targetAngle >= btScalar(1e-12)) target = btQuaternion(targetVector / targetAngle, targetAngle);
	const btQuaternion relative = tree.getJointRotation(link, state);
	if (target.dot(relative) < 0) target = -target;
	const btQuaternion error = target.inverse() * relative;
	return btVector3(error.x(), error.y(), error.z()) * btScalar(-2);
}
}

void btPhysXArticulationTgs::clampInitialJointVelocities(const btPhysXArticulation& tree)
{
	// PhysX's frame-start speed scaling indexes the limit by packed DOF slot in
	// its angular-first axis array. The solver rows use the actual axis index.
	const btConstraintAxis nativeSlots[] = {BT_CONSTRAINT_TWIST, BT_CONSTRAINT_SWING1, BT_CONSTRAINT_SWING2};
	btScalar ratio = 1;
	for (int link = 1; link < tree.getLinkCount(); ++link)
	{
		const btPhysXArticulationJointParameters* p = tree.getJointParameters(link);
		if (!p) continue;
		const btPhysXArticulationJointData& joint = *tree.getInboundJoint(link);
		for (int j = 0; j < joint.m_dofCount; ++j)
		{
			const btScalar speed = btFabs(m_state.m_jointVelocity[joint.m_dofOffset + j]);
			const btScalar limit = p->m_axes[nativeSlots[j]].m_maxVelocity;
			if (ratio * speed > limit) ratio = limit / speed;
		}
	}
	if (ratio < 1)
		for (int d = 0; d < tree.getDofCount(); ++d) m_state.m_jointVelocity[d] *= ratio;
}

btPhysXArticulationTgs::SpatialRow btPhysXArticulationTgs::buildJointSpatialRow(
	const btPhysXArticulation& tree, int dofIndex) const
{
	const btPhysXArticulationDof& dof = *tree.getDof(dofIndex);
	SpatialRow row;
	row.m_link = dof.m_linkIndex;
	row.m_parent = tree.getLink(row.m_link)->m_parentIndex;
	const btTransform& childCom = m_initialLinks[row.m_link].m_comWorld;
	const btVector3 axis = childCom.getBasis() * dof.m_axisInChildCom;
	if (dof.m_axis <= BT_CONSTRAINT_Z)
	{
		const btPhysXArticulationJointData& joint = *tree.getInboundJoint(row.m_link);
		const btTransform& parentCom = m_initialLinks[row.m_parent].m_comWorld;
		row.m_parentJacobian.setVector((parentCom.getBasis() * joint.m_parentComPose.getOrigin()).cross(axis), axis);
		row.m_childJacobian.setVector((childCom.getBasis() * joint.m_childComPose.getOrigin()).cross(axis), axis);
	}
	else
	{
		row.m_parentJacobian.setAngular(axis);
		row.m_childJacobian.setAngular(axis);
	}
	return row;
}

btConstraintStatus btPhysXArticulationTgs::computeRowResponse(const SpatialRow& row, btScalar impulse,
	btPhysXArticulationVelocityDelta& result)
{
	const btAlignedObjectArray<btScalar> noJointImpulse;
	row.addImpulse(m_rowLinkImpulses, impulse);
	const btConstraintStatus status = m_response.computeImpulseResponse(m_rowLinkImpulses, noJointImpulse, result);
	m_rowLinkImpulses[row.m_parent].setZero();
	m_rowLinkImpulses[row.m_link].setZero();
	return status;
}

btConstraintStatus btPhysXArticulationTgs::prepareLinkCfm(const btPhysXArticulation& tree, int link, btScalar& cfm)
{
	if (m_linkCfms[link] >= 0)
	{
		cfm = m_linkCfms[link];
		return btConstraintStatus();
	}
	cfm = 0;
	const btScalar scale = m_linkCfmScales.size() ? m_linkCfmScales[link] : btScalar(0.025);
	if (scale > 0 && (link != 0 || !tree.hasFixedBase()))
	{
		// PhysX scales the authored CFM by the largest diagonal entry of
		// the link's world-space linear impulse response at its COM.
		btPhysXArticulationVelocityDelta delta;
		btScalar maxResponse = 0;
		for (int axis = 0; axis < 3; ++axis)
		{
			btVector3 unit(0, 0, 0);
			unit[axis] = 1;
			const btConstraintStatus status = computeLinkResponse(link, btSpatialForceVector(btVector3(0, 0, 0), unit), delta);
			if (!status.isOk()) return status;
			maxResponse = btMax(maxResponse, delta.m_links[link].getLinear()[axis]);
		}
		cfm = scale / m_lengthScale * maxResponse;
		if (!btConstraintScalarFinite(cfm)) return invalid("articulation link CFM overflow", link);
	}
	m_linkCfms[link] = cfm;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::prepareInternalRows(const btPhysXArticulation& tree,
	const btPhysXArticulationTgsInput& input, const btAlignedObjectArray<btSpatialForceVector>& external,
	const btAlignedObjectArray<btSpatialForceVector>& internal,
	const btPhysXArticulationVelocityDelta& internalAcceleration)
{
	m_internalRows.resize(0);
	m_linkDeltaMotion.resize(0);
	bool hasRows = tree.m_jointParameters.size() != 0 || (tree.usesNativeJointDefaults() && tree.getDofCount() != 0);
	for (int d = 0; !hasRows && d < tree.getDofCount(); ++d)
	{
		const btPhysXArticulationDof& dof = *tree.getDof(d);
		hasRows = tree.getLink(dof.m_linkIndex)->m_motion[dof.m_axis] == BT_CONSTRAINT_LIMITED;
	}
	if (!hasRows) return btConstraintStatus();

	const int linkCount = tree.getLinkCount();
	const btScalar h = m_step.m_positionDt;
	const btScalar dt = m_step.m_dt;
	trackLinkMotion();
	m_rowLinkImpulses.resize(linkCount, btSpatialForceVector());

	btAlignedObjectArray<btSpatialForceVector> transmitted;
	for (int i = 1; !transmitted.size() && i < linkCount; ++i)
	{
		const btPhysXArticulationJointParameters* p = tree.getJointParameters(i);
		if (p && p->m_frictionCoefficient > 0) transmitted.resize(linkCount);
	}
	if (transmitted.size())
	{
		// Transmitted load in the frame-start unconstrained solve. Per-substep
		// forces are absent from that solve in the native TGS force mode.
		for (int i = 1; i < linkCount; ++i)
		{
			const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
			btSpatialMotionVector acceleration = internalAcceleration.m_links[i];
			transmitted[i] = -internal[i];
			if (!m_substepForces)
			{
				acceleration += m_externalAcceleration.m_links[i];
				transmitted[i] -= external[i];
			}
			const btMatrix3x3& basis = m_initialLinks[i].m_comWorld.getBasis();
			const btVector3 torque = basis * (link.m_inertia * (basis.transpose() * acceleration.getAngular()));
			transmitted[i].addVector(torque, acceleration.getLinear() * link.m_mass);
		}
		for (int i = linkCount - 1; i > 0; --i)
		{
			const btPhysXArticulationResponse::LinkFactor& factor = m_response.m_links[i];
			factor.m_fromParent.transformInverse(transmitted[i], transmitted[factor.m_parent], btSpatialTransformationMatrix::Add);
		}
	}

	// Native CPU visits the parent before its subtrees and keeps sibling order.
	btAlignedObjectArray<int> firstChild, nextSibling;
	firstChild.resize(linkCount, -1);
	nextSibling.resize(linkCount, -1);
	for (int i = linkCount - 1; i > 0; --i)
	{
		const int parent = tree.getLink(i)->m_parentIndex;
		nextSibling[i] = firstChild[parent];
		firstChild[parent] = i;
	}

	btPhysXArticulationVelocityDelta delta;
	for (int link = firstChild[0]; link > 0;)
	{
		const btPhysXArticulationLinkDesc& desc = *tree.getLink(link);
		const btPhysXArticulationJointData& joint = *tree.getInboundJoint(link);
		const btPhysXArticulationJointParameters* params = tree.getJointParameters(link);
		const int parent = desc.m_parentIndex;
		const bool sphericalDrive = joint.m_parametersIndex >= 0 &&
			desc.m_jointType == BT_CONSTRAINT_ART_SPHERICAL && joint.m_dofCount > 1;
		const btVector3 rotationError = sphericalDrive ? sphericalDriveError(tree, m_state, link, *params) : btVector3(0, 0, 0);
		btScalar parentCfm, linkCfm;
		btConstraintStatus cfmStatus = prepareLinkCfm(tree, parent, parentCfm);
		if (cfmStatus.isOk()) cfmStatus = prepareLinkCfm(tree, link, linkCfm);
		if (!cfmStatus.isOk()) return cfmStatus;
		const btScalar cfm = btMax(parentCfm, linkCfm);

		for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d)
		{
			const btPhysXArticulationDof& dof = *tree.getDof(d);
			InternalRow row = {};
			row.m_limited = desc.m_motion[dof.m_axis] == BT_CONSTRAINT_LIMITED;
			if (!params && !row.m_limited) continue;
			row.m_spatial = buildJointSpatialRow(tree, d);
			row.m_parameters = params ? &params->m_axes[dof.m_axis] : 0;
			const btConstraintStatus status = computeRowResponse(row.m_spatial, 1, delta);
			if (!status.isOk()) return status;
			row.m_response = row.m_spatial.project(delta.m_links);
			row.m_inverseResponse = row.m_response > 0 ? btScalar(1) / (row.m_response + cfm) : btScalar(0);
			const btScalar position = m_state.m_jointPosition[d];
			const btPhysXArticulationJointAxisParameters defaults;
			const btPhysXArticulationJointAxisParameters& p = row.m_parameters ? *row.m_parameters : defaults;
			row.m_errorLow = position - p.m_lower;
			row.m_errorHigh = p.m_upper - position;
			if (params && !hasAxisFriction(p) && params->m_frictionCoefficient > 0)
			{
				const btSpatialForceVector& load = transmitted[link];
				row.m_legacyFrictionImpulse = params->m_frictionCoefficient * h * (load.getAngular().length() + load.getLinear().length());
			}
			if (params && p.m_driveType != BT_PHYSX_ART_DRIVE_NONE)
			{
				const btScalar error = sphericalDrive ? rotationError[dof.m_axis - BT_CONSTRAINT_TWIST] : p.m_targetPosition - position;
				const btScalar a = h * (h * p.m_stiffness + p.m_damping);
				const btScalar x = p.m_driveType == BT_PHYSX_ART_DRIVE_ACCELERATION ? row.m_inverseResponse / (1 + a) :
					(row.m_response > 0 ? btScalar(1) / (1 + a * row.m_response) : btScalar(0));
				row.m_driveVelocityMultiplier = -x * a;
				row.m_driveBias = p.m_stiffness * x * h;
				row.m_driveRhs = x * h * p.m_damping * p.m_targetVelocity +
					row.m_driveBias * (error - (dt - h) * p.m_targetVelocity);
				row.m_driveElapsedBias = row.m_driveBias * p.m_targetVelocity;
			}
			row.m_maxDriveImpulse = p.m_maxForce * (input.m_driveLimitsAreForces ? dt : btScalar(1));
			if (input.m_jointForces.size()) row.m_externalJointForce = input.m_jointForces[d];
			if (!btConstraintScalarFinite(row.m_response) ||
				!btConstraintScalarFinite(row.m_inverseResponse) || !btConstraintScalarFinite(row.m_errorLow) ||
				!btConstraintScalarFinite(row.m_errorHigh) || !btConstraintScalarFinite(row.m_legacyFrictionImpulse) ||
				!btConstraintScalarFinite(row.m_driveVelocityMultiplier) || !btConstraintScalarFinite(row.m_driveBias) ||
				!btConstraintScalarFinite(row.m_driveRhs) || !btConstraintScalarFinite(row.m_driveElapsedBias) ||
				!btConstraintScalarFinite(row.m_maxDriveImpulse))
				return invalid("internal articulation row preparation overflow", link);
			m_internalRows.push_back(row);
		}
		if (firstChild[link] > 0) link = firstChild[link];
		else
		{
			while (link > 0 && nextSibling[link] < 0) link = tree.getLink(link)->m_parentIndex;
			link = nextSibling[link];
		}
	}
	return btConstraintStatus();
}

btScalar btPhysXArticulationTgs::InternalRow::solveLimit(btScalar speed, btScalar positionDelta,
	btScalar dt, btScalar erp, bool velocityIteration)
{
	const btScalar lowError = m_errorLow + positionDelta;
	const btScalar highError = m_errorHigh - positionDelta;
	const btScalar movement = speed * dt;
	if (lowError < 0 || lowError + movement < 0)
	{
		if (lowError < 0 && velocityIteration) return 0;
		const btScalar target = -lowError / dt * (lowError < 0 ? erp : btScalar(1));
		const btScalar delta = btMax((target - speed) * m_inverseResponse, -m_lowImpulse);
		m_lowImpulse += delta;
		return delta;
	}
	if (highError < 0 || highError - movement < 0)
	{
		if (highError < 0 && velocityIteration) return 0;
		const btScalar target = highError / dt * (highError < 0 ? erp : btScalar(1));
		const btScalar delta = btMin((target - speed) * m_inverseResponse, -m_highImpulse);
		m_highImpulse += delta;
		return delta;
	}
	// Allow a limit impulse to unwind when the axis moves away from the stop.
	const btScalar stop = -speed * m_inverseResponse;
	btScalar& previous = speed > 0 ? m_lowImpulse : m_highImpulse;
	const btScalar delta = speed > 0 ? btMax(stop, -previous) : btMin(stop, -previous);
	previous += delta;
	return delta;
}

btScalar btPhysXArticulationTgs::InternalRow::solveDrive(btScalar speed, btScalar positionDelta,
	btScalar elapsed, btScalar effectiveDt, bool perSubstep, bool velocityIteration)
{
	const btPhysXArticulationDriveEnvelope& envelope = m_parameters->m_envelope;
	const bool hasEnvelope = envelope.m_maxEffort > 0;
	const btScalar previous = hasEnvelope && perSubstep ? btScalar(0) : m_driveImpulse;
	const btScalar request = velocityIteration ? previous : previous + speed * m_driveVelocityMultiplier +
		m_driveRhs - positionDelta * m_driveBias + elapsed * m_driveElapsedBias;
	btScalar clamped;
	if (hasEnvelope)
	{
		const btScalar external = m_externalJointForce * effectiveDt;
		clamped = clampDriveToEnvelope(envelope, effectiveDt, m_response, speed, previous + external, request + external) - external;
	}
	else clamped = btClamped(request, -m_maxDriveImpulse, m_maxDriveImpulse);
	const btScalar delta = clamped - previous;
	m_driveImpulse += delta;
	return delta;
}

btConstraintStatus btPhysXArticulationTgs::solveInternalRows(bool velocityIteration)
{
	if (!m_internalRows.size()) return btConstraintStatus();
	const btScalar h = m_step.m_positionDt;
	const btScalar elapsed = m_step.elapsedPositionTime(m_iteration);
	const btScalar erp = 2 * btSqrt(btScalar(1) / m_step.m_positions);
	const bool perSubstep = m_substepForces && !velocityIteration;
	const btScalar effectiveDt = perSubstep ? h : m_step.m_dt;
	btPhysXArticulationVelocityDelta delta;
	for (int i = 0; i < m_internalRows.size(); ++i)
	{
		InternalRow& row = m_internalRows[i];
		const btScalar projection = row.m_spatial.project(m_linkDeltaMotion);
		btScalar speed = row.m_spatial.project(m_linkVelocity);
		if (!btConstraintScalarFinite(projection) || !btConstraintScalarFinite(speed))
			return invalid("internal articulation row motion overflow", row.m_spatial.m_link);
		btScalar impulse = 0;
		if (row.m_parameters)
		{
			const btPhysXArticulationJointAxisParameters& p = *row.m_parameters;
			const bool modernFriction = hasAxisFriction(p);
			if (!modernFriction)
			{
				impulse = btClamped(-speed * row.m_inverseResponse, -row.m_legacyFrictionImpulse, row.m_legacyFrictionImpulse);
				speed += impulse * row.m_response;
			}
			const btScalar drive = row.solveDrive(speed, projection, elapsed, effectiveDt, perSubstep, velocityIteration);
			impulse += drive;
			speed += drive * row.m_response;
			if (modernFriction)
			{
				const btScalar previous = perSubstep ? btScalar(0) : row.m_frictionImpulse;
				btScalar desired = previous - speed * row.m_inverseResponse;
				if (btFabs(desired) > p.m_staticFrictionEffort * effectiveDt)
				{
					const btScalar cap = (p.m_dynamicFrictionEffort + p.m_viscousFrictionCoefficient * btFabs(speed)) * effectiveDt;
					desired = btClamped(desired, -cap, cap);
				}
				const btScalar friction = desired - previous;
				row.m_frictionImpulse += friction;
				impulse += friction;
				speed += friction * row.m_response;
			}
		}
		if (row.m_limited)
		{
			const btScalar limit = row.solveLimit(speed, projection, h, erp, velocityIteration);
			impulse += limit;
			speed += limit * row.m_response;
		}
		if (row.m_parameters)
		{
			const btScalar cap = row.m_parameters->m_maxVelocity;
			impulse += (btClamped(speed, -cap, cap) - speed) * row.m_inverseResponse;
		}
		if (!btConstraintScalarFinite(impulse)) return invalid("internal articulation impulse overflow", row.m_spatial.m_link);
		if (impulse == 0) continue;
		btConstraintStatus status = computeRowResponse(row.m_spatial, impulse, delta);
		if (status.isOk()) status = addVelocity(delta, 1);
		if (!status.isOk()) return status;
	}
	return btConstraintStatus();
}
