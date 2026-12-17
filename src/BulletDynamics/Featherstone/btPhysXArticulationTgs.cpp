// PhysX 5.6.1 CPU Articulation dynamics and TGS step, adapted for Bullet.
// Reference: DyFeatherstoneForwardDynamic.cpp, DyFeatherstoneArticulation.cpp
// and DyTGSDynamics.cpp at 7845321d31fa3619917ebe127ab5e08e73de0bdb.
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
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
// USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "btPhysXArticulationTgs.h"
#include "btPhysXArticulationMath.h"
#include "LinearMath/btMinMax.h"

namespace
{
btConstraintStatus invalid(const char* message, int index = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

btConstraintStatus stale()
{
	return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "articulation TGS iteration is out of sequence or its input state changed");
}

using namespace btPhysXArticulationMath;

bool correctMomentum(const btPhysXArticulation& tree, const btAlignedObjectArray<btPhysXArticulationLinkState>& geometry,
	const Momentum& target, const Momentum& measured, btAlignedObjectArray<btSpatialMotionVector>& velocities)
{
	// The source matches angular momentum magnitude, then linear momentum.
	const btScalar magnitude = measured.m_angular.length();
	const btScalar angularRatio = magnitude > 0 ? target.m_angular.length() / magnitude : btScalar(1);
	btMatrix3x3 inverse;
	if (!invertInertia(measured.m_inertia, inverse) || !btConstraintScalarFinite(angularRatio) ||
		!(measured.m_inverseMass > 0) || !btConstraintScalarFinite(measured.m_inverseMass)) return false;
	const btVector3 angularDelta = inverse * (measured.m_angular * (angularRatio - 1));
	btVector3 linearMomentum = measured.m_linear;
	for (int i = 0; i < velocities.size(); ++i)
	{
		const btVector3 linearDelta = angularDelta.cross(geometry[i].m_comWorld.getOrigin() - measured.m_center);
		velocities[i].addAngular(angularDelta);
		velocities[i].addLinear(linearDelta);
		linearMomentum += linearDelta * tree.getLink(i)->m_mass;
	}
	const btVector3 linearDelta = (target.m_linear - linearMomentum) * measured.m_inverseMass;
	for (int i = 0; i < velocities.size(); ++i)
	{
		velocities[i].addLinear(linearDelta);
		if (!finiteSpatial(velocities[i])) return false;
	}
	return true;
}

void readLinkVelocities(const btAlignedObjectArray<btPhysXArticulationLinkState>& geometry,
	btAlignedObjectArray<btSpatialMotionVector>& velocities)
{
	velocities.resize(geometry.size());
	for (int i = 0; i < geometry.size(); ++i)
		velocities[i].setVector(geometry[i].m_angularVelocity, geometry[i].m_linearVelocity);
}

btVector3 shortestRotationVector(btQuaternion rotation)
{
	rotation.normalize();
	if (rotation.w() < 0) rotation = -rotation;
	const btVector3 imaginary(rotation.x(), rotation.y(), rotation.z());
	const btScalar sine = imaginary.length();
	return imaginary * (sine > SIMD_EPSILON ? 2 * btAtan2(sine, rotation.w()) / sine : btScalar(2));
}
}

btSpatialMotionVector btPhysXArticulationResponse::LinkFactor::jointMotion(const btAlignedObjectArray<btScalar>& velocities) const
{
	btSpatialMotionVector motion;
	for (int d = 0; d < m_dofCount; ++d)
		motion += m_motion[d] * velocities[m_dofOffset + d];
	return motion;
}

btConstraintStatus btPhysXArticulationResponse::prepare(const btPhysXArticulation& tree,
	const btAlignedObjectArray<btScalar>& armature)
{
	if (tree.getLinkCount() == 0) return invalid("articulation is not initialized");
	if (armature.size() && armature.size() != tree.getDofCount()) return invalid("joint armature size does not match the tree");
	for (int i = 0; i < armature.size(); ++i)
		if (!btConstraintScalarFinite(armature[i]) || armature[i] < 0) return invalid("armature must be finite and nonnegative", i);

	btPhysXArticulationResponse next;
	next.m_fixedBase = tree.hasFixedBase();
	next.m_dofCount = tree.getDofCount();
	next.m_links.reserve(tree.getLinkCount());
	const btMatrix3x3 zero = diagonal(btVector3(0, 0, 0));
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
		const btTransform& com = tree.getLinkState(i)->m_comWorld;
		LinkFactor factor;
		factor.m_parent = link.m_parentIndex;
		factor.m_dofOffset = factor.m_dofCount = 0;
		factor.m_inverseJointInertia.setIdentity();
		factor.m_fromParent.m_rotMat.setIdentity();
		factor.m_fromParent.m_trnVec.setZero();
		factor.m_reducedInertia.setMatrix(zero, diagonal(btVector3(link.m_mass, link.m_mass, link.m_mass)), worldInertia(link, com));
		if (i > 0)
		{
			const btTransform& parentCom = tree.getLinkState(link.m_parentIndex)->m_comWorld;
			factor.m_fromParent.m_trnVec = com.getOrigin() - parentCom.getOrigin();
			const btPhysXArticulationJointData& joint = *tree.getInboundJoint(i);
			factor.m_dofOffset = joint.m_dofOffset;
			factor.m_dofCount = joint.m_dofCount;
			for (int d = 0; d < joint.m_dofCount; ++d)
				factor.m_motion[d] = tree.getJointMotion(joint.m_dofOffset + d, com);
		}
		next.m_links.push_back(factor);
	}

	// Tip-to-root elimination sums siblings before eliminating the parent's DOF.
	for (int i = next.m_links.size() - 1; i > 0; --i)
	{
		LinkFactor& link = next.m_links[i];
		if (link.m_dofCount)
		{
			btMatrix3x3 inertia = zero;
			for (int d = 0; d < link.m_dofCount; ++d)
				link.m_inertiaMotion[d] = link.m_reducedInertia * link.m_motion[d];
			for (int d = 0; d < link.m_dofCount; ++d)
			{
				for (int e = 0; e <= d; ++e)
					inertia[d][e] = inertia[e][d] = link.m_motion[d].dot(link.m_inertiaMotion[e]);
				if (armature.size()) inertia[d][d] += armature[link.m_dofOffset + d];
				if (!(inertia[d][d] > 0) || !btConstraintScalarFinite(inertia[d][d]))
					return invalid("invalid articulation joint inertia", i);
			}
			if (link.m_dofCount == 1)
			{
				link.m_inverseJointInertia[0][0] = btScalar(1) / inertia[0][0];
				if (!btConstraintScalarFinite(link.m_inverseJointInertia[0][0]))
					return invalid("articulation joint inverse inertia overflow", i);
			}
			else
			{
				if (link.m_dofCount == 2) inertia[2][2] = btMax(inertia[0][0], inertia[1][1]);
				if (!invertInertia(inertia, link.m_inverseJointInertia))
					return invalid("singular articulation joint inertia", i);
			}
			for (int d = 0; d < link.m_dofCount; ++d)
			{
				btSpatialForceVector scaled;
				for (int e = 0; e < link.m_dofCount; ++e)
					scaled += link.m_inertiaMotion[e] * link.m_inverseJointInertia[e][d];
				link.m_reducedInertia -= symmetricSpatialOuterProduct(link.m_inertiaMotion[d], scaled);
			}
		}
		link.m_fromParent.transformInverse(link.m_reducedInertia, next.m_links[link.m_parent].m_reducedInertia, btSpatialTransformationMatrix::Add);
	}

	if (!next.m_fixedBase)
	{
		const btSymmetricSpatialDyad& root = next.m_links[0].m_reducedInertia;
		if (!invertInertia(root.m_topRightMat, next.m_inverseLinear)) return invalid("singular floating-base linear inertia", 0);
		next.m_forceToTorque = root.m_topLeftMat.transpose() * next.m_inverseLinear;
		if (!invertInertia(root.m_bottomLeftMat - next.m_forceToTorque * root.m_topLeftMat, next.m_inverseAngularSchur))
			return invalid("singular floating-base angular inertia", 0);
	}
	*this = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationResponse::computeImpulseResponse(const btAlignedObjectArray<btSpatialForceVector>& linkImpulses,
	const btAlignedObjectArray<btScalar>& jointImpulses, btPhysXArticulationVelocityDelta& result) const
{
	return solve(linkImpulses, jointImpulses, 0, result);
}

btConstraintStatus btPhysXArticulationResponse::computeGeneralizedImpulseResponse(const btSpatialForceVector& rootImpulse,
	const btAlignedObjectArray<btScalar>& jointImpulses, btPhysXArticulationVelocityDelta& result) const
{
	if (!finiteSpatial(rootImpulse)) return invalid("nonfinite root impulse", 0);
	const btAlignedObjectArray<btSpatialForceVector> noLinkImpulses;
	return solve(noLinkImpulses, jointImpulses, 0, result, &rootImpulse);
}

btConstraintStatus btPhysXArticulationResponse::solve(const btAlignedObjectArray<btSpatialForceVector>& wrenches,
	const btAlignedObjectArray<btScalar>& efforts, const btAlignedObjectArray<btSpatialMotionVector>* bias,
	btPhysXArticulationVelocityDelta& result, const btSpatialForceVector* rootImpulse,
	btAlignedObjectArray<btSpatialForceVector>* articulatedLoads) const
{
	const int linkCount = m_links.size();
	if (!linkCount) return stale();
	if ((wrenches.size() && wrenches.size() != linkCount) || (efforts.size() && efforts.size() != m_dofCount))
		return invalid("load array size does not match the tree");
	btAlignedObjectArray<btSpatialForceVector> rhs;
	rhs.resize(linkCount);
	for (int i = 0; i < wrenches.size(); ++i)
	{
		if (!finiteSpatial(wrenches[i])) return invalid("nonfinite link load", i);
		rhs[i] = wrenches[i];
	}
	if (rootImpulse) rhs[0] = *rootImpulse;
	for (int i = 0; i < efforts.size(); ++i)
		if (!btConstraintScalarFinite(efforts[i])) return invalid("nonfinite joint load", i);

	btPhysXArticulationVelocityDelta next;
	next.m_links.resize(linkCount);
	next.m_joints.resize(m_dofCount, btScalar(0));
	for (int i = linkCount - 1; i > 0; --i)
	{
		const LinkFactor& link = m_links[i];
		btSpatialForceVector propagated = rhs[i];
		if (bias) propagated -= link.m_reducedInertia * (*bias)[i];
		if (link.m_dofCount)
		{
			btVector3 jointRhs(0, 0, 0);
			for (int d = 0; d < link.m_dofCount; ++d)
			{
				const int index = link.m_dofOffset + d;
				jointRhs[d] = link.m_motion[d].dot(rhs[i]) + (efforts.size() ? efforts[index] : 0);
			}
			const btVector3 scaled = link.m_inverseJointInertia * jointRhs;
			for (int d = 0; d < link.m_dofCount; ++d)
			{
				next.m_joints[link.m_dofOffset + d] = scaled[d];
				propagated -= link.m_inertiaMotion[d] * scaled[d];
			}
		}
		link.m_fromParent.transformInverse(propagated, rhs[link.m_parent], btSpatialTransformationMatrix::Add);
	}

	if (!m_fixedBase)
	{
		const btVector3 angular = m_inverseAngularSchur * (rhs[0].getAngular() - m_forceToTorque * rhs[0].getLinear());
		const btVector3 linear = m_inverseLinear * (rhs[0].getLinear() - m_links[0].m_reducedInertia.m_topLeftMat * angular);
		next.m_links[0].setVector(angular, linear);
	}
	for (int i = 1; i < linkCount; ++i)
	{
		const LinkFactor& link = m_links[i];
		btSpatialMotionVector& motion = next.m_links[i];
		link.m_fromParent.transform(next.m_links[link.m_parent], motion);
		if (bias) motion += (*bias)[i];
		if (!link.m_dofCount) continue;
		btVector3 projection(0, 0, 0);
		for (int d = 0; d < link.m_dofCount; ++d)
			projection[d] = motion.dot(link.m_inertiaMotion[d]);
		const btVector3 correction = link.m_inverseJointInertia * projection;
		for (int d = 0; d < link.m_dofCount; ++d)
		{
			btScalar& joint = next.m_joints[link.m_dofOffset + d];
			joint -= correction[d];
			if (!btConstraintScalarFinite(joint)) return invalid("joint response overflow", i);
		}
		motion += link.jointMotion(next.m_joints);
	}
	for (int i = 0; i < next.m_links.size(); ++i)
		if (!finiteSpatial(next.m_links[i])) return invalid("link response overflow", i);
	if (articulatedLoads) *articulatedLoads = rhs;
	result = next;
	return btConstraintStatus();
}

btPhysXArticulationTgs::btPhysXArticulationTgs()
	: m_tree(0), m_stateVersion(0), m_stepVersion(0), m_step(0, 1, 0), m_iteration(0), m_iterationOpen(false),
	  m_substepForces(false), m_lateExternalDelta(false), m_inverseTotalMass(0), m_positionComDelta(0, 0, 0) {}

bool btPhysXArticulationTgs::current() const { return m_tree && m_tree->m_stateVersion == m_stateVersion; }

btPhysXArticulationTgs::Phase btPhysXArticulationTgs::getPhase() const
{
	if (!current()) return Idle;
	if (m_iteration == m_step.m_iterations) return Writeback;
	return m_step.isPositionIteration(m_iteration) ? Position : Velocity;
}

const btSpatialMotionVector* btPhysXArticulationTgs::getLinkVelocity(int linkIndex) const
{
	return current() && linkIndex >= 0 && linkIndex < m_linkVelocity.size() ? &m_linkVelocity[linkIndex] : 0;
}

btConstraintStatus btPhysXArticulationTgs::addVelocity(const btPhysXArticulationVelocityDelta& delta, btScalar scale)
{
	for (int i = 0; i < m_linkVelocity.size(); ++i)
	{
		const btSpatialMotionVector change = delta.m_links[i] * scale;
		m_linkVelocity[i] += change;
		// begin() publishes m_tree only after the unconstrained velocity,
		// momentum correction and acceleration have been computed.
		if (m_tree) m_solverDeltaVelocity[i] += change;
		if (!finiteSpatial(m_linkVelocity[i])) { cancel(); return invalid("TGS link velocity overflow", i); }
	}
	for (int i = 0; i < m_state.m_jointVelocity.size(); ++i)
	{
		m_state.m_jointVelocity[i] += delta.m_joints[i] * scale;
		if (!btConstraintScalarFinite(m_state.m_jointVelocity[i])) { cancel(); return invalid("TGS joint velocity overflow", i); }
	}
	m_state.m_rootLinearVelocity = m_linkVelocity[0].getLinear();
	m_state.m_rootAngularVelocity = m_linkVelocity[0].getAngular();
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::validateInput(const btPhysXArticulation& tree, const btPhysXArticulationTgsInput& input)
{
	if (!tree.getLinkCount()) return invalid("articulation is not initialized");
	if (!btPhysXTgsValidIterationCounts(input.m_positionIterations, input.m_velocityIterations) ||
		input.m_positionIterations > 255 || input.m_velocityIterations > 255 || !btConstraintVectorFinite(input.m_gravity))
		return invalid("invalid CPU articulation TGS iteration count or gravity");
	if ((input.m_linkForces.size() && input.m_linkForces.size() != tree.getLinkCount()) ||
		(input.m_jointForces.size() && input.m_jointForces.size() != tree.getDofCount()))
		return invalid("TGS input force dimensions do not match the tree");
	if (!btConstraintScalarFinite(input.m_lengthScale) || input.m_lengthScale <= 0 ||
		(input.m_linkCfmScales.size() && input.m_linkCfmScales.size() != tree.getLinkCount()))
		return invalid("invalid articulation CFM scale or dimensions");
	for (int i = 0; i < input.m_linkCfmScales.size(); ++i)
		if (!btConstraintScalarFinite(input.m_linkCfmScales[i]) || input.m_linkCfmScales[i] < 0 || input.m_linkCfmScales[i] > 1)
			return invalid("link CFM scale must be in [0, 1]", i);
	for (int i = 0; i < input.m_linkForces.size(); ++i)
		if (!finiteSpatial(input.m_linkForces[i])) return invalid("nonfinite link load", i);
	for (int i = 0; i < input.m_jointForces.size(); ++i)
		if (!btConstraintScalarFinite(input.m_jointForces[i])) return invalid("nonfinite joint load", i);
	return btConstraintStatus();
}

bool btPhysXArticulationTgsInput::hasLoads() const
{
	for (int i = 0; i < m_linkForces.size(); ++i)
		if (!m_linkForces[i].getLinear().isZero() || !m_linkForces[i].getAngular().isZero()) return true;
	for (int i = 0; i < m_jointForces.size(); ++i) if (m_jointForces[i] != 0) return true;
	return false;
}

btConstraintStatus btPhysXArticulationTgs::begin(btPhysXArticulation& tree, btScalar dt, const btPhysXArticulationTgsInput& source)
{
	if (current()) return stale();
	cancel();
	if (!btConstraintScalarFinite(dt) || dt <= 0) return invalid("invalid CPU articulation TGS time step");
	btConstraintStatus status = validateInput(tree, source);
	if (!status.isOk()) return status;
	btPhysXArticulationTgsInput combined;
	const bool cached = tree.m_cacheJointForces.size() || tree.m_cacheLinkForces.size() || tree.m_linkLoads.size();
	if (cached)
	{
		combined = source;
		combined.m_jointForces.resize(tree.getDofCount(),btScalar(0));
		combined.m_linkForces.resize(tree.getLinkCount());
		for (int d=0; d<tree.m_cacheJointForces.size(); ++d) combined.m_jointForces[d] += tree.m_cacheJointForces[d];
		for (int i=0; i<tree.getLinkCount(); ++i)
		{
			// BodySim updates the complete acceleration slot of a dirty link
			// after applyCache. User input wrenches remain independent.
			if (tree.m_linkLoads.size() && tree.m_linkLoads[i].m_accelerationDirty)
			{
				const auto& load=tree.m_linkLoads[i];
				const auto& link=*tree.getLink(i);
				combined.m_linkForces[i].addLinear(load.m_linear*link.m_mass);
				combined.m_linkForces[i].addAngular(worldInertia(link,tree.getLinkState(i)->m_comWorld)*load.m_angular);
			}
			else if (tree.m_cacheLinkForces.size()) combined.m_linkForces[i] += tree.m_cacheLinkForces[i];
		}
		status = validateInput(tree,combined);
		if (!status.isOk()) return status;
	}
	const auto& input = cached ? combined : source;
	if (tree.isSleeping())
	{
		if (!input.hasLoads()) return invalid("wake the articulation before staging a manual TGS step");
		tree.wakeUp();
	}
	m_step = btPhysXTgsStep(dt, input.m_positionIterations, input.m_velocityIterations);
	if (!(m_step.m_positionDt > 0)) return invalid("articulation TGS substep underflow");
	status = m_response.prepare(tree, input.m_armature);
	if (!status.isOk()) return status;
	m_state = tree.getState();
	tree.clampJointVelocities(m_state.m_jointVelocity);
	m_initialJointVelocity = m_state.m_jointVelocity;
	m_residual = btPhysXArticulationResidual();
	m_reportResiduals = input.m_enableSolverResidualReporting;
	m_nativeScalarJointPositions = input.m_nativeScalarJointPositions;
	if (tree.hasFixedBase())
	{
		m_state.m_rootAngularVelocity.setZero();
		m_state.m_rootLinearVelocity.setZero();
	}
	status = tree.evaluateState(m_state, m_initialLinks);
	if (!status.isOk()) return status;
	m_rootComPose = m_initialLinks[0].m_comWorld;
	m_comToActor = m_rootComPose.inverseTimes(m_initialLinks[0].m_actorWorld);
	readLinkVelocities(m_initialLinks, m_linkVelocity);

	const int linkCount = tree.getLinkCount();
	m_linkCfmScales = input.m_linkCfmScales;
	m_lengthScale = input.m_lengthScale;
	m_linkCfms.resize(0);
	m_linkCfms.resize(linkCount, btScalar(-1));
	m_positionLinkCom.resize(0);
	for (int i = 1; i < linkCount; ++i)
		if (tree.getLink(i)->m_jointType == BT_CONSTRAINT_ART_SPHERICAL)
		{
			m_positionLinkCom.resize(linkCount);
			for (int j = 0; j < linkCount; ++j) m_positionLinkCom[j] = m_initialLinks[j].m_comWorld;
			break;
		}
	if (tree.m_hasPartialSpherical && m_state.m_sphericalPositionResidual.size() == 0)
		m_state.m_sphericalPositionResidual.resize(linkCount, btVector3(0, 0, 0));
	btAlignedObjectArray<btSpatialForceVector> external, internal, damping;
	if (tree.m_runtime.enabled() && input.m_externalForcesEveryPositionIteration) damping.resize(linkCount);
	btAlignedObjectArray<btSpatialMotionVector> bias;
	external.resize(linkCount);
	internal.resize(linkCount);
	bias.resize(linkCount);
	for (int i = 0; i < linkCount; ++i)
	{
		const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
		if (input.m_linkForces.size()) external[i] = input.m_linkForces[i];
		const btVector3& omega = m_linkVelocity[i].getAngular();
		const btMatrix3x3 inertia = worldInertia(link,m_initialLinks[i].m_comWorld);
		internal[i].setAngular(-omega.cross(inertia * omega));
		if (!tree.m_runtime.enabled()) external[i].addLinear(input.m_gravity * link.m_mass);
		else
		{
			// DyFeatherstoneArticulation: velocity limits are correction wrenches
			// evaluated at the start of the step, before the coupled tree response.
			const btPhysXMotionSettings& p = tree.m_runtime.m_motion[i];
			const btVector3 v = m_linkVelocity[i].getLinear();
			const btScalar ld = btMin(p.m_linearDamping,1/dt), ad = btMin(p.m_angularDamping,1/dt);
			const btScalar speed = v.length(), spin = omega.length();
			const btScalar lc = speed > p.m_maxLinearVelocity ? (1 - p.m_maxLinearVelocity/speed)/dt : 0;
			const btScalar ac = spin > p.m_maxAngularVelocity ? (1 - p.m_maxAngularVelocity/spin)/dt : 0;
			if (!p.m_disableGravity) external[i].addLinear(input.m_gravity * link.m_mass);
			external[i].setLinear(external[i].getLinear() * (1 - ld*dt));
			external[i].setAngular(external[i].getAngular() * (1 - ad*dt));
			const btSpatialForceVector drag(-(inertia*omega)*(ad+ac), -v*(link.m_mass*(ld+lc)));
			if (damping.size()) damping[i] = drag;
			else external[i] += drag;
		}
		if (i == 0) continue;
		const btPhysXArticulationResponse::LinkFactor& factor = m_response.m_links[i];
		const btVector3& parentOmega = m_linkVelocity[factor.m_parent].getAngular();
		const btSpatialMotionVector jointVelocity = factor.jointMotion(m_state.m_jointVelocity);
		bias[i] = jointBias(parentOmega, factor.m_fromParent.m_trnVec, jointVelocity);
	}

	m_appliedForces = external;
	m_externalImpulses.resize(0);
	m_externalImpulses.resize(linkCount);
	for (int i=0; i<linkCount; ++i)
	{
		m_appliedForces[i] += internal[i];
		if (damping.size()) m_appliedForces[i] += damping[i];
	}
	const btAlignedObjectArray<btScalar> noJointLoad;
	m_substepForces = input.m_externalForcesEveryPositionIteration;
	status = m_response.solve(external, m_substepForces ? input.m_jointForces : noJointLoad, 0, m_externalAcceleration,
		nullptr, m_substepForces ? &m_substepLoads : nullptr);
	if (!status.isOk()) return status;
	btPhysXArticulationVelocityDelta internalAcceleration;
	status = m_response.solve(internal, m_substepForces ? noJointLoad : input.m_jointForces, &bias, internalAcceleration);
	if (!status.isOk()) return status;
	m_motionAcceleration = internalAcceleration.m_links;
	if (!m_substepForces)
		for (int i=0; i<linkCount; ++i) m_motionAcceleration[i] += m_externalAcceleration.m_links[i];
	m_rowLinkImpulses.resize(0);
	status = prepareInternalRows(tree, input, external, internal, internalAcceleration);
	if (!status.isOk()) return status;
	status = prepareCoupledConstraints(tree);
	if (!status.isOk()) return status;
	if ((m_internalRows.size() || m_spatialTendonRows.size()) && !m_positionLinkCom.size())
	{
		m_positionLinkCom.resize(linkCount);
		for (int i = 0; i < linkCount; ++i) m_positionLinkCom[i] = m_initialLinks[i].m_comWorld;
	}
	if (damping.size())
	{
		// Only forces and gravity are distributed over the position steps.
		btPhysXArticulationVelocityDelta drag;
		status = m_response.solve(damping,noJointLoad,0,drag);
		if (status.isOk()) status = addVelocity(drag,dt);
		if (status.isOk())
			for (int i=0; i<linkCount; ++i) m_motionAcceleration[i] += drag.m_links[i];
		if (!status.isOk()) return status;
	}
	if (!m_substepForces)
	{
		status = addVelocity(m_externalAcceleration, dt);
		if (!status.isOk()) return status;
	}
	Momentum before;
	if (!tree.hasFixedBase()) before = measureMomentum(tree, m_initialLinks, m_linkVelocity);
	status = addVelocity(internalAcceleration, dt);
	if (!status.isOk()) return status;
	if (!tree.hasFixedBase())
	{
		const Momentum after = measureMomentum(tree, m_initialLinks, m_linkVelocity);
		if (!correctMomentum(tree, m_initialLinks, before, after, m_linkVelocity)) return invalid("TGS initial momentum correction failed");
		m_inverseTotalMass = after.m_inverseMass;
		m_state.m_rootLinearVelocity = m_linkVelocity[0].getLinear();
		m_state.m_rootAngularVelocity = m_linkVelocity[0].getAngular();
	}
	// Match PhysX incrementSolverSpatialDeltaVel. Subtracting the two
	// rounded velocities loses small impulses before conversion to force.
	m_solverDeltaVelocity.resize(0);
	m_solverDeltaVelocity.resize(linkCount,btSpatialMotionVector());
	m_positionComDelta.setZero();
	m_stateVersion = tree.m_stateVersion;
	if (++m_stepVersion == 0) ++m_stepVersion;
	m_tree = &tree;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::startIteration()
{
	const Phase phase = getPhase();
	if (m_iterationOpen || (phase != Position && phase != Velocity)) return stale();
	if (phase == Position && m_substepForces)
	{
		const btConstraintStatus status = addVelocity(m_externalAcceleration, m_step.m_positionDt);
		if (!status.isOk()) return status;
	}
	m_internalDone = m_deferVelocityLimit = false;
	m_sceneResidual = nullptr;
	m_iterationOpen = true;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::applyImpulse(const btAlignedObjectArray<btSpatialForceVector>& linkImpulses,
	const btAlignedObjectArray<btScalar>& jointImpulses)
{
	if (!current() || !m_iterationOpen) return stale();
	btPhysXArticulationVelocityDelta delta;
	const btConstraintStatus status = m_response.computeImpulseResponse(linkImpulses, jointImpulses, delta);
	if (!status.isOk()) return status;
	const auto applied = addVelocity(delta, 1);
	if (applied.isOk())
		for (int i = 0; i < linkImpulses.size(); ++i) m_externalImpulses[i] += linkImpulses[i];
	return applied;
}

void btPhysXArticulationTgs::trackLinkMotion()
{
	const int count = m_initialLinks.size();
	m_linkDeltaMotion.resize(count, btSpatialMotionVector());
	if (m_positionLinkCom.size()) return;
	m_positionLinkCom.resize(count);
	for (int i = 0; i < count; ++i) m_positionLinkCom[i] = m_initialLinks[i].m_comWorld;
}

btConstraintStatus btPhysXArticulationTgs::computeLinkResponse(int link, const btSpatialForceVector& impulse,
	btPhysXArticulationVelocityDelta& result, int otherLink, const btSpatialForceVector& otherImpulse)
{
	m_rowLinkImpulses.resize(m_initialLinks.size(), btSpatialForceVector());
	m_rowLinkImpulses[link] += impulse;
	if (otherLink >= 0) m_rowLinkImpulses[otherLink] += otherImpulse;
	const btAlignedObjectArray<btScalar> noJointImpulse;
	const btConstraintStatus status = m_response.computeImpulseResponse(m_rowLinkImpulses, noJointImpulse, result);
	m_rowLinkImpulses[link].setZero();
	if (otherLink >= 0) m_rowLinkImpulses[otherLink].setZero();
	return status;
}

btConstraintStatus btPhysXArticulationTgs::validateContactDelta(const btPhysXArticulationVelocityDelta& delta) const
{
	if (!current() || !m_iterationOpen) return stale();
	for (int i = 0; i < m_linkVelocity.size(); ++i)
		if (!finiteSpatial(m_linkVelocity[i] + delta.m_links[i])) return invalid("contact link velocity overflow", i);
	for (int i = 0; i < m_state.m_jointVelocity.size(); ++i)
		if (!btConstraintScalarFinite(m_state.m_jointVelocity[i] + delta.m_joints[i])) return invalid("contact joint velocity overflow", i);
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::applyPreparedVelocityDelta(const btSpatialMotionVector& root,
	const btAlignedObjectArray<btScalar>& joints)
{
	const Phase phase = getPhase();
	if (phase == Idle || (!m_iterationOpen && phase != Writeback)) return stale();
	if (joints.size() != m_state.m_jointVelocity.size() || !finiteSpatial(root))
		return invalid("invalid prepared articulation velocity delta");

	btPhysXArticulationVelocityDelta delta;
	delta.m_links.resize(m_response.m_links.size());
	delta.m_joints = joints;
	if (!m_tree->hasFixedBase()) delta.m_links[0] = root;
	for (int i = 1; i < delta.m_links.size(); ++i)
	{
		const btPhysXArticulationResponse::LinkFactor& link = m_response.m_links[i];
		link.m_fromParent.transform(delta.m_links[link.m_parent], delta.m_links[i]);
		delta.m_links[i] += link.jointMotion(joints);
	}
	const btConstraintStatus status = addVelocity(delta, 1);
	if (status.isOk() && phase == Writeback) m_lateExternalDelta = true;
	return status;
}

btConstraintStatus btPhysXArticulationTgs::advanceJointPositions(btScalar dt)
{
	if (m_positionLinkCom.size()) m_positionLinkCom[0] = m_rootComPose;
	for (int i = 1; i < m_tree->getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkDesc& link = *m_tree->getLink(i);
		const btPhysXArticulationJointData& joint = *m_tree->getInboundJoint(i);
		if (link.m_jointType == BT_CONSTRAINT_ART_SPHERICAL)
		{
			const btVector3& omega = m_linkVelocity[i].getAngular();
			const btScalar angle = omega.length() * dt;
			if (!btConstraintScalarFinite(angle)) return invalid("TGS spherical rotation overflow", i);
			const btQuaternion oldChild = m_positionLinkCom[i].getRotation();
			const btQuaternion child = angle > btScalar(1e-6) ? btPhysXTgsAdvanceRotation(oldChild, omega, dt) : oldChild;
			const btQuaternion parentJoint = m_positionLinkCom[link.m_parentIndex].getRotation() * joint.m_parentComPose.getRotation();
			const btQuaternion childJoint = child * joint.m_childComPose.getRotation();
			btVector3 rotation = shortestRotationVector(parentJoint.inverse() * childJoint);
			for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d)
			{
				const int axis = m_tree->getDof(d)->m_axis - BT_CONSTRAINT_TWIST;
				m_state.m_jointPosition[d] = rotation[axis];
				rotation[axis] = 0;
			}
			if (joint.m_dofCount < 3) m_state.m_sphericalPositionResidual[i] = rotation;
		}
		else if (joint.m_dofCount)
		{
			const int d = joint.m_dofOffset;
			// PxReal is written at each position iteration, before clamping and
			// recomputing link motion. The next solve observes that displacement.
			btScalar& q = m_state.m_jointPosition[d];
			if (m_nativeScalarJointPositions)
			{
				if (btFabs(q) > FLT_MAX || btFabs(m_state.m_jointVelocity[d]) > FLT_MAX || dt > FLT_MAX)
					return invalid("scalar joint integration exceeds PxReal range", i);
				q = float(q) + float(m_state.m_jointVelocity[d]) * float(dt);
			}
			else q += m_state.m_jointVelocity[d] * dt;
			if (!btConstraintScalarFinite(m_state.m_jointPosition[d])) return invalid("TGS joint position overflow", i);
			const btConstraintAxis axis = m_tree->getDof(d)->m_axis;
			if (link.m_jointType == BT_CONSTRAINT_ART_PRISMATIC && link.m_motion[axis] == BT_CONSTRAINT_LIMITED)
			{
				const btPhysXArticulationJointParameters* p = m_tree->getJointParameters(i);
				m_state.m_jointPosition[d] = p ? btClamped(m_state.m_jointPosition[d], p->m_axes[axis].m_lower, p->m_axes[axis].m_upper) : btScalar(0);
			}
		}
		if (m_positionLinkCom.size())
		{
			m_positionLinkCom[i] = m_tree->computeLinkComPose(i, m_positionLinkCom[link.m_parentIndex], m_state);
			if (!btConstraintTransformValid(m_positionLinkCom[i])) return invalid("TGS link position overflow", i);
		}
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::solveSceneInternal(bool contactLast, btPhysXCpuResidual* errors)
{
	if (!current() || !m_iterationOpen || m_internalDone) return stale();
	m_deferVelocityLimit=contactLast;
	m_sceneResidual=errors;
	m_internalDone=true;
	return solveTreeConstraints(getPhase()==Velocity);
}

btConstraintStatus btPhysXArticulationTgs::endIteration()
{
	if (!current() || !m_iterationOpen) return stale();
	const bool position = getPhase() == Position;
	btConstraintStatus status;
	if (!m_internalDone) status=solveTreeConstraints(!position);
	else if (m_deferVelocityLimit) status=solveInternalRows(!position,true);
	m_sceneResidual=nullptr;
	if (!status.isOk()) { cancel(); return status; }
	if (position)
	{
		const btScalar dt = m_step.m_positionDt;
		if (!m_tree->hasFixedBase())
		{
			const btVector3& omega = m_state.m_rootAngularVelocity;
			if (!btConstraintScalarFinite(omega.length() * dt)) { cancel(); return invalid("TGS root rotation overflow"); }
			btPhysXTgsAdvancePose(m_rootComPose, m_state.m_rootLinearVelocity, omega, dt);
			m_state.m_rootPose = m_rootComPose * m_comToActor;
			btVector3 momentum(0, 0, 0);
			for (int i = 0; i < m_linkVelocity.size(); ++i)
				momentum += m_linkVelocity[i].getLinear() * m_tree->getLink(i)->m_mass;
			m_positionComDelta += momentum * (dt * m_inverseTotalMass);
			if (!btConstraintTransformValid(m_state.m_rootPose) || !btConstraintVectorFinite(m_positionComDelta))
			{ cancel(); return invalid("TGS root position overflow"); }
		}
		status = advanceJointPositions(dt);
		if (!status.isOk()) { cancel(); return status; }
		for (int i = 0; i < m_linkDeltaMotion.size(); ++i)
		{
			m_linkDeltaMotion[i].addAngular(m_linkVelocity[i].getAngular() * dt);
			m_linkDeltaMotion[i].setLinear(m_positionLinkCom[i].getOrigin() - m_initialLinks[i].m_comWorld.getOrigin());
			if (!finiteSpatial(m_linkDeltaMotion[i])) { cancel(); return invalid("TGS link motion overflow", i); }
		}
	}
	m_iterationOpen = false;
	++m_iteration;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::endExternalSweep()
{
	if (getPhase() != Writeback) return stale();
	if (!m_lateExternalDelta) return btConstraintStatus();
	m_lateExternalDelta = false;
	const btConstraintStatus status = solveTreeConstraints(true);
	if (!status.isOk()) cancel();
	return status;
}

btConstraintStatus btPhysXArticulationTgs::collectStepData(btPhysXArticulationStepData& data) const
{
	const btScalar invDt = btScalar(1)/m_step.m_dt;
	data.m_residual = m_residual;
	data.m_rootAcceleration = m_motionAcceleration[0];
	data.m_jointAcceleration.resize(m_state.m_jointVelocity.size());
	for (int d=0; d<data.m_jointAcceleration.size(); ++d)
	{
		data.m_jointAcceleration[d] = (m_state.m_jointVelocity[d]-m_initialJointVelocity[d])*invDt;
		if (!btConstraintScalarFinite(data.m_jointAcceleration[d])) return invalid("joint acceleration overflow",d);
	}
	// Read the last solver velocities before reprojection at the new pose.
	// Reconstruct the force transmitted across every cut from the actual
	// per-link accelerations, loads, gyroscopic terms and external impulses.
	const int count = m_initialLinks.size();
	data.m_linkAcceleration.resize(count);
	data.m_linkIncomingJointForce.resize(count);
	btAlignedObjectArray<btSpatialForceVector> wrench;
	wrench.resize(count);
	for (int i=0; i<count; ++i)
	{
		const auto& start = m_initialLinks[i];
		const auto& link = *m_tree->getLink(i);
		auto& acc = data.m_linkAcceleration[i];
		acc = m_motionAcceleration[i] + m_solverDeltaVelocity[i]*invDt;
		if (!finiteSpatial(acc)) return invalid("link acceleration overflow",i);
		wrench[i].setAngular(worldInertia(link,start.m_comWorld)*acc.getAngular());
		wrench[i].setLinear(acc.getLinear()*link.m_mass);
		wrench[i] -= m_appliedForces[i];
		wrench[i] -= m_externalImpulses[i]*invDt;
	}
	btAlignedObjectArray<btPhysXArticulationLinkState> finalLinks;
	const auto status = m_tree->evaluateState(m_state,finalLinks);
	if (!status.isOk()) return status;
	for (int i=count-1; i>0; --i)
	{
		const auto& f = m_response.m_links[i];
		f.m_fromParent.transformInverse(wrench[i],wrench[f.m_parent],btSpatialTransformationMatrix::Add);
		// With per-iteration loads the native cache includes their delta
		// velocity, but the articulated ZA term contains only frame loads.
		// The inward ABA pass already computed the missing per-cut RHS.
		if (m_substepForces) wrench[i] += m_substepLoads[i];
		const auto& com = finalLinks[i].m_comWorld;
		const auto& child = m_tree->getInboundJoint(i)->m_childComPose;
		const auto rotate = (com.getBasis()*child.getBasis()).transpose();
		const auto arm = com.getBasis()*child.getOrigin();
		const auto& force = wrench[i].getLinear();
		data.m_linkIncomingJointForce[i].setLinear(rotate*force);
		data.m_linkIncomingJointForce[i].setAngular(rotate*(wrench[i].getAngular()-arm.cross(force)));
		if (!finiteSpatial(data.m_linkIncomingJointForce[i])) return invalid("incoming joint force overflow",i);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::finish(bool sceneManaged)
{
	const btConstraintStatus late = endExternalSweep();
	if (!late.isOk()) return late;
	btPhysXArticulation& tree = *m_tree;
	btPhysXArticulationStepData data;
	const auto sample = collectStepData(data);
	if (!sample.isOk()) { cancel(); return sample; }
	for (int i = 1; i < tree.getLinkCount(); ++i)
		if (tree.getLink(i)->m_jointType == BT_CONSTRAINT_ART_REVOLUTE)
		{
			btScalar& angle = m_state.m_jointPosition[tree.getInboundJoint(i)->m_dofOffset];
			const btScalar fourPi = 2 * SIMD_2_PI;
			if (angle > SIMD_2_PI) angle -= fourPi;
			else if (angle < -SIMD_2_PI) angle += fourPi;
			angle = btClamped(angle, -fourPi, fourPi);
		}
	if (!tree.hasFixedBase())
	{
		const Momentum before = measureMomentum(tree, m_initialLinks, m_linkVelocity);
		btAlignedObjectArray<btPhysXArticulationLinkState> geometry;
		const btConstraintStatus status = tree.evaluateState(m_state, geometry);
		if (!status.isOk()) { cancel(); return status; }
		readLinkVelocities(geometry, m_linkVelocity);
		const Momentum after = measureMomentum(tree, geometry, m_linkVelocity);
		if (!correctMomentum(tree, geometry, before, after, m_linkVelocity))
		{ cancel(); return invalid("TGS final momentum correction failed"); }
		m_state.m_rootPose.getOrigin() += before.m_center + m_positionComDelta - after.m_center;
		m_state.m_rootLinearVelocity = m_linkVelocity[0].getLinear();
		m_state.m_rootAngularVelocity = m_linkVelocity[0].getAngular();
	}
	btConstraintStatus status = tree.commitState(m_state);
	if (status.isOk())
	{
		tree.m_lastStep = data;
		tree.m_cacheLinkForces.resize(0);
		for (int i=0; i<tree.m_linkLoads.size(); ++i) tree.m_linkLoads[i].consume();
	}
	if (status.isOk() && !sceneManaged && tree.m_runtime.enabled())
	{
		tree.updateRuntime(m_step.m_dt,0);

	}
	cancel();
	return status;
}

void btPhysXArticulationTgs::cancel()
{
	m_tree = 0;
	m_iteration = 0;
	m_iterationOpen = false;
	m_lateExternalDelta = false;
}

btConstraintStatus btPhysXArticulationTgs::step(btPhysXArticulation& tree, btScalar dt, const btPhysXArticulationTgsInput& input)
{
	if ((tree.isSleeping() || tree.m_runtime.m_readyForSleep) && !input.hasLoads() && !tree.hasCachedLoads() && !current())
	{
		if (!btConstraintScalarFinite(dt) || dt <= 0) return invalid("invalid time step");
		const btConstraintStatus check = validateInput(tree,input);
		return check.isOk() && !tree.isSleeping() ? tree.putToSleep() : check;
	}
	btConstraintStatus status = begin(tree, dt, input);
	if (!status.isOk()) return status;
	while (getPhase() != Writeback)
	{
		status = startIteration();
		if (status.isOk()) status = endIteration();
		if (!status.isOk()) { cancel(); return status; }
	}
	return finish();
}
