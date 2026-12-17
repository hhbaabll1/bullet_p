// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// PhysX 5.6.1 CPU 1D joint row semantics adapted for Bullet bodies.
#include "btPhysXExtendedJointTgs.h"

namespace
{
btConstraintStatus invalid(const char* why, int row = -1) { return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, why, row); }
btConstraintStatus stale() { return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "extended joint has stale endpoint or iteration"); }
bool positiveOrZero(btScalar x) { return btConstraintScalarFinite(x) && x >= 0; }
}

btConstraintStatus btPhysXExtendedJointTgs::prepare(uint64_t serial, const btPhysXTgsStep& step,
	const btPhysXTgsJointRows& source, const btPhysXTgsEndpoint& a, const btPhysXTgsEndpoint& b,
	const btPhysXTgsSettings& settings, bool coupled, btScalar lengthScale)
{
	if (!serial || !(step.m_dt > 0) || !btConstraintScalarFinite(step.m_dt) || step.m_positions < 1 ||
		step.m_iterations < step.m_positions || step.m_positionDt != step.m_dt / step.m_positions ||
		!(step.m_positionDt > 0) || !btConstraintScalarFinite(1 / step.m_positionDt) ||
		!(lengthScale > 0) || !btConstraintScalarFinite(lengthScale) || !positiveOrZero(settings.m_minResponseThreshold) ||
		!positiveOrZero(source.m_breakForce) || !positiveOrZero(source.m_breakTorque) ||
		!btConstraintVectorFinite(source.m_anchorA) || !btConstraintVectorFinite(source.m_anchorB) ||
		!btConstraintVectorFinite(source.m_body0WorldOffset) || (!a.isLink() && !b.isLink()) || a.sameObject(b))
		return invalid("invalid extended joint block");
	btPhysXExtendedJointTgs next;
	next.m_step = step;
	next.m_serial = serial;
	next.m_breakForce = source.m_breakForce;
	next.m_breakTorque = source.m_breakTorque;
	next.m_offset = source.m_body0WorldOffset;
	next.m_endpoints[0] = a;
	next.m_endpoints[1] = b;
	next.m_linear[0] = source.m_linearMassScaleA;
	next.m_linear[1] = source.m_linearMassScaleB;
	next.m_angular[0] = source.m_angularMassScaleA;
	next.m_angular[1] = source.m_angularMassScaleB;
	btPhysXTgsEndpointState states[2];
	btScalar cfm = 0;
	for (int i = 0; i < 2; ++i)
	{
		if (!positiveOrZero(next.m_linear[i]) || !positiveOrZero(next.m_angular[i])) return invalid("invalid mass scale");
		btConstraintStatus status = next.m_endpoints[i].read(serial, step, -1, states[i]);
		if (!status.isOk()) return status;
		if (states[i].m_positionSteps != 0) return stale();
		next.m_versions[i] = states[i].m_version;
		btScalar value;
		status = next.m_endpoints[i].cfm(value);
		if (!status.isOk()) return status;
		cfm = btMax(cfm, value);
	}
	if (a.isLink() && b.isLink() && !a.sameTree(b) && states[0].m_object.m_id == states[1].m_object.m_id)
		return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID, "duplicate articulation ID");
	const btScalar erp = 1 / btSqrt(btScalar(step.m_positions));
	next.m_rows.reserve(source.m_rows.size());
	for (int j = 0; j < source.m_rows.size(); ++j)
	{
		Row row;
		row.reportResiduals = source.m_reportResiduals;
		row.index = j;
		row.impulse = row.pending = 0;
		btPhysXTgs1DRow& s = row.source;
		s = source.m_rows[j];
		if (!btPhysXTgsValidJointRow(s)) return invalid("invalid extended joint row", j);
		if (s.m_driveLimitIsForce)
		{
			s.m_minImpulse *= step.m_dt;
			s.m_maxImpulse *= step.m_dt;
			if (!btConstraintScalarFinite(s.m_minImpulse) || !btConstraintScalarFinite(s.m_maxImpulse))
				return invalid("drive bound overflow", j);
		}
		row.arm[0] = (s.m_hasAnchors ? s.m_anchorA : source.m_anchorA) - states[0].m_initial.m_pose.getOrigin();
		row.arm[1] = (s.m_hasAnchors ? s.m_anchorB : source.m_anchorB) - states[1].m_initial.m_pose.getOrigin();
		const btSpatialForceVector world[] = {btSpatialForceVector(s.m_angularA, s.m_linearA),
			btSpatialForceVector(s.m_angularB, s.m_linearB)};
		btScalar dynamic = 0, kinematic = 0;
		for (int i = 0; i < 2; ++i)
		{
			row.jac[i] = next.m_endpoints[i].solverJacobian(world[i]);
			if (states[i].m_type == BT_PHYSX_TGS_KINEMATIC)
				kinematic += states[i].m_initial.m_linearVelocity.dot(world[i].getLinear()) +
					states[i].m_initial.m_angularVelocity.dot(world[i].getAngular());
			else dynamic += states[i].m_velocity.dot(row.jac[i]);
		}
		btConstraintStatus status = btPhysXTgsEndpoint::computePairResponse(next.m_endpoints, row.jac,
			next.m_linear, next.m_angular, coupled, row.delta, row.response);
		if (!status.isOk()) return status;
		if (row.response < btScalar(1e-12)) continue;
		row.response += cfm;
		row.reciprocal = row.response > settings.m_minResponseThreshold ? 1 / row.response : 0;
		if (!btConstraintScalarFinite(row.response) || !btPreparePhysXTgsConstants(row, s, step.m_dt, step.m_positionDt,
			lengthScale, erp, row.response, settings.m_minResponseThreshold, dynamic, kinematic, true, false))
			return invalid("invalid extended row constants", j);
		// Stable solve-hint order, without the rigid-only orthogonalization.
		int pos = next.m_rows.size();
		next.m_rows.push_back(row);
		while (pos && btPhysXTgsRowKey(next.m_rows[pos - 1].source) > btPhysXTgsRowKey(s))
		{
			next.m_rows[pos] = next.m_rows[pos - 1];
			--pos;
		}
		next.m_rows[pos] = row;
	}
	*this = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXExtendedJointTgs::solveIteration(btPhysXTgsRigidBody* a, btPhysXTgsRigidBody* b)
{
	if (!m_serial || m_iteration >= m_step.m_iterations) return stale();
	btPhysXTgsRigidBody* rigid[] = {a,b};
	btPhysXTgsEndpointState state[2];
	btSpatialForceVector impulses[2];
	btMatrix3x3 rotation[2];
	for (int i = 0; i < 2; ++i)
	{
		btConstraintStatus status = m_endpoints[i].read(m_serial, m_step, m_iteration, state[i], m_versions[i]);
		if (!status.isOk()) return status;
		if (state[i].m_version != m_versions[i] || (state[i].m_type == BT_PHYSX_TGS_DYNAMIC &&
			state[i].m_positionSteps != btMin(m_iteration, m_step.m_positions))) return stale();
		rotation[i] = state[i].m_pose.getBasis() * state[i].m_initial.m_pose.getBasis().transpose();
		impulses[i].setZero();
	}
	const bool position = m_step.isPositionIteration(m_iteration);
	for (int j = 0; j < m_rows.size(); ++j)
	{
		Row& row = m_rows[j];
		const btPhysXTgs1DRow& s = row.source;
		btScalar speed = 0, motion = 0;
		for (int i = 0; i < 2; ++i)
		{
			const btVector3 shift = rotation[i] * row.arm[i] + state[i].m_motion.getLinear() - row.arm[i];
			motion += row.jac[i].getLinear().dot(shift);
			if (s.m_angular) motion += row.jac[i].getAngular().dot(state[i].m_motion.getAngular());
			speed += state[i].m_velocity.dot(row.jac[i]);
		}
		if (!s.m_spring) motion -= row.targetVelocity * m_step.elapsedPositionTime(m_iteration);
		const btScalar bias = position || s.m_keepBias ? btClamped(row.initialBias + row.biasScale * motion,
			(s.m_solveHint & 1) ? -SIMD_INFINITY : -row.maxBias, row.maxBias) : 0;
		btScalar change = bias + row.targetVelocity + row.velocityMultiplier * speed;
		if (s.m_spring) { if (!position) change = 0; }
		else change *= row.reciprocal;
		if (!btConstraintScalarFinite(change)) return invalid("extended impulse overflow", j);
		row.pending = btClamped(row.impulse + change, s.m_minImpulse, s.m_maxImpulse);
		const btScalar delta = row.pending - row.impulse;
		if (row.reportResiduals) row.recordResidual(position,delta,s.m_spring ? row.velocityMultiplier : row.velocityMultiplier * row.reciprocal);
		for (int i = 0; i < 2; ++i)
		{
			state[i].m_velocity += row.delta[i] * delta;
			if (m_endpoints[i].isLink())
				impulses[i] += btSpatialForceVector(row.jac[i].getAngular() * (m_angular[i] * delta),
					row.jac[i].getLinear() * (m_linear[i] * delta));
		}
	}
	for (int i = 0; i < 2; ++i)
	{
		const btConstraintStatus status = m_endpoints[i].checkVelocity(rigid[i], state[i].m_velocity);
		if (!status.isOk()) return status;
	}
	const btConstraintStatus status = btPhysXTgsEndpoint::applyTreeImpulses(m_endpoints, impulses);
	if (!status.isOk()) return status;
	for (int i = 0; i < 2; ++i) m_endpoints[i].writeVelocity(rigid[i], state[i].m_velocity);
	for (int j = 0; j < m_rows.size(); ++j) m_rows[j].impulse = m_rows[j].pending;
	++m_iteration;
	return btConstraintStatus();
}

btConstraintStatus btPhysXExtendedJointTgs::finish(btPhysXTgsFeedback& feedback) const
{
	if (!m_serial || m_iteration != m_step.m_iterations) return stale();
	btPhysXTgsFeedback result;
	for (int i = 0; i < m_rows.size(); ++i)
	{
		const Row& row = m_rows[i];
		const btPhysXTgs1DRow& s = row.source;
		result.m_residual.add(row.residual);
		if (!s.m_outputForce) continue;
		const btScalar force = row.impulse / m_step.m_dt;
		result.m_forceA += s.m_linearA * force;
		result.m_forceB += s.m_linearB * force;
		result.m_torqueA += s.m_angularA * force;
		result.m_torqueB += s.m_angularB * force;
		result.m_linearImpulse += row.jac[0].getLinear() * row.impulse;
		result.m_angularImpulse += (row.jac[0].getAngular() + row.jac[0].getLinear().cross(row.arm[0])) * row.impulse;
	}
	btPhysXFinishJointFeedback(result, m_offset, m_breakForce, m_breakTorque, m_step.m_dt);
	feedback = result;
	return btConstraintStatus();
}
