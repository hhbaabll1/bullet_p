// PhysX 5.6.1 CPU articulation tendons and mimic joints, adapted for Bullet.
// Reference: DyFeatherstoneArticulation.cpp, DyArticulationMimicJoint.cpp
// and DyCpuGpuArticulation.h at 7845321d31fa3619917ebe127ab5e08e73de0bdb.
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
#include "LinearMath/btMinMax.h"

namespace
{
btConstraintStatus invalid(const char* message, int index)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

btScalar tendonLimitError(btScalar length, const btPhysXArticulationTendonLength& parameters)
{
	if (parameters.m_lower > parameters.m_upper) return 0;
	return length - btClamped(length, parameters.m_lower, parameters.m_upper);
}

template <typename Node>
void tendonOrder(const btAlignedObjectArray<Node>& nodes, btAlignedObjectArray<int>& order, btAlignedObjectArray<int>& firstChild)
{
	btAlignedObjectArray<int> nextSibling;
	firstChild.resize(nodes.size(), -1);
	nextSibling.resize(nodes.size(), -1);
	for (int i = nodes.size() - 1; i > 0; --i)
	{
		const int parent = nodes[i].m_parent;
		nextSibling[i] = firstChild[parent];
		firstChild[parent] = i;
	}
	for (int node = firstChild[0]; node > 0;)
	{
		order.push_back(node);
		if (firstChild[node] > 0) node = firstChild[node];
		else
		{
			while (node > 0 && nextSibling[node] < 0) node = nodes[node].m_parent;
			node = nextSibling[node];
		}
	}
}
}

btScalar btPhysXArticulationTgs::TendonRow::solve(btScalar speed, btScalar error, btScalar limitError, btScalar effortScale)
{
	const btScalar previous = m_appliedImpulse;
	const btScalar previousLimit = m_appliedLimitImpulse;
	m_appliedImpulse += (speed * m_velocityMultiplier + error * m_bias) * effortScale;
	m_appliedLimitImpulse += limitError * m_limitBias * effortScale;
	return (m_appliedImpulse - previous) + (m_appliedLimitImpulse - previousLimit);
}

btConstraintStatus btPhysXArticulationTgs::prepareTendonRow(TendonRow& row, const btPhysXArticulationTendonSpring& spring)
{
	btPhysXArticulationVelocityDelta delta;
	const btConstraintStatus status = computeRowResponse(row.m_spatial, 1, delta);
	if (!status.isOk()) return status;
	const btScalar response = row.m_spatial.project(delta.m_links);
	const btScalar h = m_step.m_positionDt;
	const btScalar a = h * (h * spring.m_stiffness + spring.m_damping);
	const btScalar limitA = h * (h * spring.m_limitStiffness + spring.m_damping);
	// The CPU tendon solver uses the raw response in its implicit spring.
	const btScalar x = response > 0 ? btScalar(1) / (1 + a * response) : btScalar(0);
	const btScalar limitX = response > 0 ? btScalar(1) / (1 + limitA * response) : btScalar(0);
	row.m_velocityMultiplier = -x * a;
	row.m_bias = -spring.m_stiffness * x * h;
	row.m_limitBias = -spring.m_limitStiffness * limitX * h;
	row.m_appliedImpulse = row.m_appliedLimitImpulse = 0;
	if (!btConstraintScalarFinite(response) || !btConstraintScalarFinite(row.m_velocityMultiplier) ||
		!btConstraintScalarFinite(row.m_bias) || !btConstraintScalarFinite(row.m_limitBias))
		return invalid("articulation tendon preparation overflow", row.m_spatial.m_link);
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::prepareMimicRows(const btPhysXArticulation& tree)
{
	const btAlignedObjectArray<btPhysXArticulationMimicJoint>& definitions = tree.getCouplings().m_mimicJoints;
	if (!definitions.size()) return btConstraintStatus();
	m_rowJointImpulses.resize(0);
	m_rowJointImpulses.resize(tree.getDofCount(), btScalar(0));
	const btScalar h = m_step.m_positionDt;
	const btScalar hardErp = 2 * btSqrt(btScalar(1) / m_step.m_positions);
	const btAlignedObjectArray<btSpatialForceVector> noLinkImpulse;
	btPhysXArticulationVelocityDelta delta;
	for (int i = 0; i < definitions.size(); ++i)
	{
		const btPhysXArticulationMimicJoint& definition = definitions[i];
		MimicRow row;
		row.m_a = tree.getDofIndex(definition.m_a.m_link, definition.m_a.m_axis);
		row.m_b = tree.getDofIndex(definition.m_b.m_link, definition.m_b.m_axis);
		row.m_ratio = definition.m_ratio;
		row.m_offset = definition.m_offset;
		// One combined effort gives J M^-1 J^T including both cross terms.
		m_rowJointImpulses[row.m_a] = 1;
		m_rowJointImpulses[row.m_b] = row.m_ratio;
		const btConstraintStatus status = m_response.computeImpulseResponse(noLinkImpulse, m_rowJointImpulses, delta);
		m_rowJointImpulses[row.m_a] = m_rowJointImpulses[row.m_b] = 0;
		if (!status.isOk()) return status;
		const btScalar response = delta.m_joints[row.m_a] + row.m_ratio * delta.m_joints[row.m_b];
		if (!(response > 0) || !btConstraintScalarFinite(response)) return invalid("invalid mimic effective inertia", i);
		btScalar erp = hardErp;
		btScalar cfm = 0;
		if (definition.m_naturalFrequency > 0 && definition.m_dampingRatio > 0)
		{
			const btScalar frequency = definition.m_naturalFrequency;
			const btScalar stiffnessDt = h * frequency * frequency / response;
			const btScalar damping = 2 * frequency * definition.m_dampingRatio / response;
			cfm = btScalar(1) / (h * (stiffnessDt + damping));
			erp = stiffnessDt / (stiffnessDt + damping);
		}
		row.m_velocityMultiplier = -btScalar(1) / response;
		row.m_positionVelocityMultiplier = -btScalar(1) / (response + cfm);
		row.m_positionBias = erp / h * row.m_positionVelocityMultiplier;
		if (!btConstraintScalarFinite(row.m_positionVelocityMultiplier) ||
			!btConstraintScalarFinite(row.m_velocityMultiplier) || !btConstraintScalarFinite(row.m_positionBias))
			return invalid("articulation mimic preparation overflow", i);
		m_mimicRows.push_back(row);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::prepareFixedTendons(const btPhysXArticulation& tree)
{
	for (const btPhysXArticulationFixedTendon& tendon : tree.getCouplings().m_fixedTendons)
	{
		const int count = tendon.m_joints.size();
		if (count <= 1) continue;
		btAlignedObjectArray<int> order, firstChild;
		btAlignedObjectArray<btSpatialForceVector> rootJacobians;
		tendonOrder(tendon.m_joints, order, firstChild);
		rootJacobians.resize(count);
		FixedTendon prepared = {&tendon, m_fixedTendonRows.size(), 0};
		for (int j = 0; j < order.size(); ++j)
		{
			const int node = order[j];
			const btPhysXArticulationTendonJoint& member = tendon.m_joints[node];
			FixedTendonRow row;
			row.m_dof = tree.getDofIndex(member.m_joint.m_link, member.m_joint.m_axis);
			row.m_row.m_spatial = buildJointSpatialRow(tree, row.m_dof);
			row.m_parentLink = row.m_row.m_spatial.m_parent;
			row.m_coefficient = member.m_coefficient;
			row.m_recipCoefficient = member.m_recipCoefficient;
			if (member.m_parent == 0) rootJacobians[node] = row.m_row.m_spatial.m_parentJacobian;
			else rootJacobians[node] = rootJacobians[member.m_parent];
			row.m_row.m_spatial.m_parent = tendon.m_joints[0].m_joint.m_link;
			row.m_row.m_spatial.m_parentJacobian = rootJacobians[node];
			const btConstraintStatus status = prepareTendonRow(row.m_row, tendon.m_spring);
			if (!status.isOk()) return status;
			m_fixedTendonRows.push_back(row);
		}
		prepared.m_end = m_fixedTendonRows.size();
		m_fixedTendons.push_back(prepared);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::prepareSpatialTendons(const btPhysXArticulation& tree)
{
	for (const btPhysXArticulationSpatialTendon& tendon : tree.getCouplings().m_spatialTendons)
	{
		const int count = tendon.m_attachments.size();
		if (count <= 1) continue;
		const int start = m_spatialTendonNodes.size();
		btAlignedObjectArray<int> branchRoots, order, firstChild;
		branchRoots.resize(count, 0);
		for (int j = 0; j < count; ++j)
		{
			const btPhysXArticulationAttachment& point = tendon.m_attachments[j];
			SpatialTendonNode& node = m_spatialTendonNodes.expand();
			node.m_link = point.m_link;
			node.m_parent = j > 0 ? start + point.m_parent : -1;
			node.m_coefficient = point.m_coefficient;
			const btTransform& comLocal = tree.getLink(point.m_link)->m_comLocalPose;
			node.m_offset = point.m_offsetFrame == BT_CONSTRAINT_ACTOR_FRAME ? comLocal * point.m_offset : point.m_offset;
			node.m_worldPoint = m_initialLinks[node.m_link].m_comWorld * node.m_offset;
			node.m_length = j == 0 ? tendon.m_spring.m_offset * point.m_coefficient : btScalar(0);
			if (!btConstraintVectorFinite(node.m_worldPoint) || !btConstraintScalarFinite(node.m_length))
				return invalid("articulation spatial attachment preparation overflow", node.m_link);
			if (j > 0) branchRoots[j] = point.m_parent == 0 ? j : branchRoots[point.m_parent];
		}
		tendonOrder(tendon.m_attachments, order, firstChild);
		const SpatialTendonNode& root = m_spatialTendonNodes[start];
		for (int j = 0; j < order.size(); ++j)
		{
			const int local = order[j];
			if (firstChild[local] >= 0) continue;
			const SpatialTendonNode& leaf = m_spatialTendonNodes[start + local];
			const btVector3 rootSegment = root.m_worldPoint - m_spatialTendonNodes[start + branchRoots[local]].m_worldPoint;
			const btVector3 leafSegment = m_spatialTendonNodes[leaf.m_parent].m_worldPoint - leaf.m_worldPoint;
			const btScalar rootDistance = rootSegment.length(), leafDistance = leafSegment.length();
			if (!btConstraintScalarFinite(rootDistance) || !btConstraintScalarFinite(leafDistance))
				return invalid("articulation spatial tendon segment overflow", leaf.m_link);
			const btVector3 rootDirection = rootDistance > 0 ? rootSegment / rootDistance : btVector3(0, 0, 0);
			const btVector3 leafDirection = leafDistance > btScalar(0.001) ? leafSegment / leafDistance : btVector3(0, 0, 0);
			const btVector3 rootArm = m_initialLinks[root.m_link].m_comWorld.getBasis() * root.m_offset;
			const btVector3 leafArm = m_initialLinks[leaf.m_link].m_comWorld.getBasis() * leaf.m_offset;
			SpatialTendonRow row;
			row.m_leaf = start + local;
			row.m_length = &tendon.m_attachments[local].m_length;
			row.m_row.m_spatial.m_parent = root.m_link;
			row.m_row.m_spatial.m_link = leaf.m_link;
			row.m_row.m_spatial.m_parentJacobian.setVector(rootArm.cross(rootDirection), rootDirection);
			row.m_row.m_spatial.m_childJacobian.setVector(leafArm.cross(leafDirection), leafDirection);
			const btConstraintStatus status = prepareTendonRow(row.m_row, tendon.m_spring);
			if (!status.isOk()) return status;
			m_spatialTendonRows.push_back(row);
		}
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::prepareCoupledConstraints(const btPhysXArticulation& tree)
{
	m_mimicRows.resize(0);
	m_fixedTendons.resize(0);
	m_fixedTendonRows.resize(0);
	m_spatialTendonNodes.resize(0);
	m_spatialTendonRows.resize(0);
	if (tree.getCouplings().empty()) return btConstraintStatus();
	if (!tree.getCouplings().m_fixedTendons.empty() || !tree.getCouplings().m_spatialTendons.empty())
		m_rowLinkImpulses.resize(tree.getLinkCount(), btSpatialForceVector());
	btConstraintStatus status = prepareSpatialTendons(tree);
	if (status.isOk()) status = prepareFixedTendons(tree);
	if (status.isOk()) status = prepareMimicRows(tree);
	return status;
}

btConstraintStatus btPhysXArticulationTgs::updateSpatialTendonLengths()
{
	for (int i = 0; i < m_spatialTendonNodes.size(); ++i)
	{
		SpatialTendonNode& node = m_spatialTendonNodes[i];
		node.m_worldPoint = m_positionLinkCom[node.m_link] * node.m_offset;
		if (node.m_parent >= 0)
		{
			const SpatialTendonNode& parent = m_spatialTendonNodes[node.m_parent];
			node.m_length = parent.m_length + (parent.m_worldPoint - node.m_worldPoint).length() * node.m_coefficient;
		}
		if (!btConstraintVectorFinite(node.m_worldPoint) || !btConstraintScalarFinite(node.m_length))
			return invalid("articulation spatial tendon length overflow", node.m_link);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::solveSpatialTendons()
{
	if (!m_spatialTendonRows.size()) return btConstraintStatus();
	btConstraintStatus status = updateSpatialTendonLengths();
	if (!status.isOk()) return status;
	btPhysXArticulationVelocityDelta delta;
	for (int i = 0; i < m_spatialTendonRows.size(); ++i)
	{
		SpatialTendonRow& row = m_spatialTendonRows[i];
		const btScalar length = m_spatialTendonNodes[row.m_leaf].m_length;
		const btScalar impulse = row.m_row.solve(row.m_row.m_spatial.project(m_linkVelocity),
			row.m_length->m_restLength - length, -tendonLimitError(length, *row.m_length), 1);
		if (!btConstraintScalarFinite(impulse)) return invalid("articulation spatial tendon impulse overflow", row.m_row.m_spatial.m_link);
		if (impulse == 0) continue;
		status = computeRowResponse(row.m_row.m_spatial, impulse, delta);
		if (status.isOk()) status = addVelocity(delta, 1);
		if (!status.isOk()) return status;
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::solveFixedTendons()
{
	const btAlignedObjectArray<btScalar> noJointImpulse;
	btPhysXArticulationVelocityDelta delta;
	for (int i = 0; i < m_fixedTendons.size(); ++i)
	{
		const FixedTendon& tendon = m_fixedTendons[i];
		btScalar speed = 0, length = 0;
		for (int j = tendon.m_start; j < tendon.m_end; ++j)
		{
			const FixedTendonRow& row = m_fixedTendonRows[j];
			const SpatialRow& spatial = row.m_row.m_spatial;
			// The branch root Jacobian is projected against the member's
			// actual parent speed in the native fixed tendon measurement.
			const btScalar memberSpeed = m_linkVelocity[spatial.m_link].dot(spatial.m_childJacobian) -
				m_linkVelocity[row.m_parentLink].dot(spatial.m_parentJacobian);
			speed += memberSpeed * row.m_coefficient;
			length += m_state.m_jointPosition[row.m_dof] * row.m_coefficient;
		}
		const btPhysXArticulationTendonLength& parameters = tendon.m_definition->m_length;
		length += tendon.m_definition->m_spring.m_offset;
		const btScalar average = btScalar(1) / (tendon.m_end - tendon.m_start);
		const btScalar error = (length - parameters.m_restLength) * average;
		const btScalar limitError = tendonLimitError(length, parameters) * average;
		bool applied = false;
		for (int j = tendon.m_start; j < tendon.m_end; ++j)
		{
			FixedTendonRow& row = m_fixedTendonRows[j];
			const btScalar impulse = row.m_row.solve(speed * average, error, limitError, row.m_recipCoefficient);
			if (!btConstraintScalarFinite(impulse)) return invalid("articulation fixed tendon impulse overflow", row.m_row.m_spatial.m_link);
			if (impulse == 0) continue;
			row.m_row.m_spatial.addImpulse(m_rowLinkImpulses, impulse);
			applied = true;
		}
		if (!applied) continue;
		btConstraintStatus status = m_response.computeImpulseResponse(m_rowLinkImpulses, noJointImpulse, delta);
		m_rowLinkImpulses[m_fixedTendonRows[tendon.m_start].m_row.m_spatial.m_parent].setZero();
		for (int j = tendon.m_start; j < tendon.m_end; ++j)
			m_rowLinkImpulses[m_fixedTendonRows[j].m_row.m_spatial.m_link].setZero();
		if (status.isOk()) status = addVelocity(delta, 1);
		if (!status.isOk()) return status;
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::solveMimicRows(bool velocityIteration)
{
	const btAlignedObjectArray<btSpatialForceVector> noLinkImpulse;
	btPhysXArticulationVelocityDelta delta;
	for (int i = 0; i < m_mimicRows.size(); ++i)
	{
		const MimicRow& row = m_mimicRows[i];
		const btScalar speed = m_state.m_jointVelocity[row.m_a] + row.m_ratio * m_state.m_jointVelocity[row.m_b];
		btScalar impulse = row.m_velocityMultiplier * speed;
		if (!velocityIteration)
		{
			const btScalar error = m_state.m_jointPosition[row.m_a] + row.m_ratio * m_state.m_jointPosition[row.m_b] + row.m_offset;
			impulse = row.m_positionVelocityMultiplier * speed + row.m_positionBias * error;
		}
		if (!btConstraintScalarFinite(impulse)) return invalid("articulation mimic impulse overflow", i);
		if (impulse == 0) continue;
		m_rowJointImpulses[row.m_a] = impulse;
		m_rowJointImpulses[row.m_b] = row.m_ratio * impulse;
		btConstraintStatus status = m_response.computeImpulseResponse(noLinkImpulse, m_rowJointImpulses, delta);
		m_rowJointImpulses[row.m_a] = m_rowJointImpulses[row.m_b] = 0;
		if (status.isOk()) status = addVelocity(delta, 1);
		if (!status.isOk()) return status;
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationTgs::solveTreeConstraints(bool velocityIteration)
{
	btConstraintStatus status = solveSpatialTendons();
	if (status.isOk()) status = solveFixedTendons();
	if (status.isOk()) status = solveMimicRows(velocityIteration);
	if (status.isOk()) status = solveInternalRows(velocityIteration);
	return status;
}
