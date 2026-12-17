/* Articulation cache lifecycle and selective state transfer. Bullet zlib license. */
#include "btPhysXArticulation.h"
#include <climits>
#include <initializer_list>

namespace
{
typedef btPhysXArticulationCacheFlag Flag;
const unsigned targets = Flag::eJOINT_TARGET_POSITIONS | Flag::eJOINT_TARGET_VELOCITIES;
const unsigned links = Flag::eLINK_FORCE | Flag::eLINK_TORQUE;
const unsigned writable = Flag::ePOSITION | Flag::eVELOCITY | Flag::eROOT_TRANSFORM | Flag::eROOT_VELOCITIES |
	Flag::eFORCE | targets | links;
const unsigned known = Flag::eALL | writable | Flag::eLINK_INCOMING_JOINT_FORCE;

btConstraintStatus invalid(const char* text, int i = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, text, i);
}
template<class T> void reset(btAlignedObjectArray<T>& array, int size, const T& value)
{
	array.resize(0);
	array.resize(size, value);
}
int maximumSlot(const btPhysXArticulationDof& d)
{
	// PxArticulationAxis is angular first, btConstraintAxis linear first.
	return 6*(d.m_linkIndex-1) + (int(d.m_axis)+3)%6;
}
}

void btPhysXArticulationCache::release()
{
	m_jointPosition.clear(); m_jointVelocity.clear(); m_jointAcceleration.clear(); m_jointForce.clear();
	m_jointTargetPositions.clear(); m_jointTargetVelocities.clear();
	m_linkVelocity.clear(); m_linkAcceleration.clear(); m_linkIncomingJointForce.clear();
	m_externalForces.clear(); m_linkForce.clear(); m_linkTorque.clear(); m_sphericalPositionResidual.clear();
	m_denseJacobian.clear(); m_massMatrix.clear(); m_gravityCompensationForce.clear();
	m_coriolisForce.clear(); m_centroidalMomentumMatrix.clear(); m_centroidalMomentumBias.clear();
	m_owner = nullptr;
	m_definition = m_generation = 0;
	m_jacobianRows = m_jacobianCols = m_massMatrixSize = 0;
	m_rootLinkData = btPhysXArticulationRootLinkData();
}

uint64_t btPhysXArticulation::getCacheDataSize() const
{
	const uint64_t n = getLinkCount(), d = getDofCount(), cols = d + (m_fixedBase ? 0 : 6);
	if (!n) return 0;
	const uint64_t rows = 6*(n - (m_fixedBase ? 1 : 0));
	// Logical payload in project precision, excluding array headers and capacity.
	return sizeof(btPhysXArticulationRootLinkData) + n*(2*sizeof(btSpatialMotionVector) +
		2*sizeof(btSpatialForceVector) + (2 + int(m_hasPartialSpherical))*sizeof(btVector3)) +
		sizeof(btScalar)*(d*6 + cols*(rows+cols+2) + (m_fixedBase ? 0 : 6*cols+6));
}

btConstraintStatus btPhysXArticulation::createCache(btPhysXArticulationCache& c) const
{
	if (!getLinkCount()) return invalid("empty articulation");
	const uint64_t cols = uint64_t(getDofCount()) + (m_fixedBase ? 0 : 6);
	if (6*uint64_t(getLinkCount()) > INT_MAX || cols*cols > INT_MAX || cols*6*getLinkCount() > INT_MAX)
		return invalid("articulation cache dimensions overflow");
	c.m_owner = this;
	c.m_definition = m_definitionVersion;
	c.m_generation = m_cacheGeneration;
	c.m_fixed = m_fixedBase;
	return zeroCache(c);
}

btConstraintStatus btPhysXArticulation::zeroCache(btPhysXArticulationCache& c) const
{
	if (c.m_owner != this || c.m_definition != m_definitionVersion || c.m_generation != m_cacheGeneration ||
		c.m_fixed != m_fixedBase) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"foreign or stale articulation cache");
	const int d = getDofCount(), n = getLinkCount(), cols = d + (m_fixedBase ? 0 : 6);
	c.m_rootLinkData = btPhysXArticulationRootLinkData();
	c.m_jacobianRows = 6*(n-int(m_fixedBase));
	c.m_massMatrixSize = c.m_jacobianCols = cols;
	for (auto* a : {&c.m_jointPosition,&c.m_jointVelocity,&c.m_jointAcceleration,&c.m_jointForce,
		&c.m_jointTargetPositions,&c.m_jointTargetVelocities}) reset(*a,d,btScalar(0));
	reset(c.m_linkVelocity,n,btSpatialMotionVector());
	reset(c.m_linkAcceleration,n,btSpatialMotionVector());
	reset(c.m_externalForces,n,btSpatialForceVector());
	reset(c.m_linkIncomingJointForce,n,btSpatialForceVector());
	reset(c.m_linkForce,n,btVector3(0,0,0));
	reset(c.m_linkTorque,n,btVector3(0,0,0));
	reset(c.m_sphericalPositionResidual,m_hasPartialSpherical ? n : 0,btVector3(0,0,0));
	reset(c.m_denseJacobian,cols*c.m_jacobianRows,btScalar(0));
	reset(c.m_massMatrix,cols*cols,btScalar(0));
	reset(c.m_coriolisForce,cols,btScalar(0));
	reset(c.m_gravityCompensationForce,cols,btScalar(0));
	reset(c.m_centroidalMomentumMatrix,m_fixedBase ? 0 : cols*6,btScalar(0));
	reset(c.m_centroidalMomentumBias,m_fixedBase ? 0 : 6,btScalar(0));
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::checkCache(const btPhysXArticulationCache& c) const
{
	if (c.m_owner != this || c.m_definition != m_definitionVersion || c.m_generation != m_cacheGeneration ||
		c.m_fixed != m_fixedBase) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"foreign or stale articulation cache");
	const int d = getDofCount(), n = getLinkCount(), cols = d + (m_fixedBase ? 0 : 6);
	if (c.m_jointPosition.size()!=d || c.m_jointVelocity.size()!=d || c.m_jointAcceleration.size()!=d ||
		c.m_jointForce.size()!=d || c.m_jointTargetPositions.size()!=d || c.m_jointTargetVelocities.size()!=d ||
		c.m_linkVelocity.size()!=n || c.m_linkAcceleration.size()!=n || c.m_linkIncomingJointForce.size()!=n ||
		c.m_linkForce.size()!=n || c.m_linkTorque.size()!=n || c.m_externalForces.size()!=n ||
		c.m_sphericalPositionResidual.size()!=(m_hasPartialSpherical ? n : 0) ||
		c.m_jacobianCols!=cols || c.m_jacobianRows!=6*(n-int(m_fixedBase)) ||
		(c.m_massMatrixSize!=cols && c.m_massMatrixSize!=d) ||
		c.m_denseJacobian.size()!=cols*6*(n-int(m_fixedBase)) ||
		c.m_massMatrix.size()!=c.m_massMatrixSize*c.m_massMatrixSize ||
		c.m_gravityCompensationForce.size()!=cols || c.m_coriolisForce.size()!=cols ||
		c.m_centroidalMomentumMatrix.size()!=(m_fixedBase ? 0 : 6*cols) ||
		c.m_centroidalMomentumBias.size()!=(m_fixedBase ? 0 : 6)) return invalid("invalid articulation cache dimensions");
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::getLinkAcceleration(int link, btSpatialMotionVector& value) const
{
	if (!getLink(link)) return invalid("invalid articulation link",link);
	value = m_lastStep.m_linkAcceleration.size() ? m_lastStep.m_linkAcceleration[link] : btSpatialMotionVector();
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::copyInternalStateToCache(btPhysXArticulationCache& c, unsigned flags) const
{
	const auto status = checkCache(c);
	if (!status.isOk()) return status;
	if (flags & ~known) return invalid("unknown articulation cache flags");
	if (flags & Flag::ePOSITION)
	{
		c.m_jointPosition = m_state.m_jointPosition;
		if (m_state.m_sphericalPositionResidual.size()) c.m_sphericalPositionResidual = m_state.m_sphericalPositionResidual;
		else for (int i=0; i<c.m_sphericalPositionResidual.size(); ++i) c.m_sphericalPositionResidual[i].setZero();
	}
	if (flags & Flag::eVELOCITY) c.m_jointVelocity = m_state.m_jointVelocity;
	if (flags & Flag::eROOT_TRANSFORM) c.m_rootLinkData.m_transform = m_state.m_rootPose;
	if (flags & Flag::eROOT_VELOCITIES)
	{
		c.m_rootLinkData.m_worldLinVel = m_state.m_rootLinearVelocity;
		c.m_rootLinkData.m_worldAngVel = m_state.m_rootAngularVelocity;
		c.m_rootLinkData.m_worldLinAccel = m_lastStep.m_rootAcceleration.getLinear();
		c.m_rootLinkData.m_worldAngAccel = m_lastStep.m_rootAcceleration.getAngular();
	}
	for (int d=0; d<getDofCount(); ++d)
	{
		if (flags & Flag::eFORCE) c.m_jointForce[d] = m_cacheJointForces.size() ? m_cacheJointForces[d] : 0;
		if (flags & Flag::eACCELERATION)
			c.m_jointAcceleration[d] = m_lastStep.m_jointAcceleration.size() ? m_lastStep.m_jointAcceleration[d] : 0;
		if (!(flags & targets)) continue;
		const auto& dof = m_dofs[d];
		const auto* p = getJointParameters(dof.m_linkIndex);
		if (flags & Flag::eJOINT_TARGET_POSITIONS) c.m_jointTargetPositions[d] = p ? p->m_axes[dof.m_axis].m_targetPosition : 0;
		if (flags & Flag::eJOINT_TARGET_VELOCITIES) c.m_jointTargetVelocities[d] = p ? p->m_axes[dof.m_axis].m_targetVelocity : 0;
	}
	for (int i=0; i<getLinkCount(); ++i)
	{
		if (flags & Flag::eLINK_VELOCITY)
			c.m_linkVelocity[i].setVector(m_linkStates[i].m_angularVelocity,m_linkStates[i].m_linearVelocity);
		if (flags & Flag::eLINK_ACCELERATION) getLinkAcceleration(i,c.m_linkAcceleration[i]);
		if (flags & Flag::eLINK_INCOMING_JOINT_FORCE)
			c.m_linkIncomingJointForce[i] = m_lastStep.m_linkIncomingJointForce.size() ?
				m_lastStep.m_linkIncomingJointForce[i] : btSpatialForceVector();
	}
	// LINK_FORCE and LINK_TORQUE are write-only. externalForces belongs to the query caller.
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::applyCache(const btPhysXArticulationCache& c, unsigned flags, bool autowake)
{
	auto status = checkCache(c);
	if (!status.isOk()) return status;
	if (flags & ~known) return invalid("unknown articulation cache flags");
	if (!(flags & writable)) return btConstraintStatus();
	// Validate every selected field before publishing. The definition and
	// active world binding must survive an in-place state/target update.
	btPhysXArticulationState state = m_state;
	bool wake = false;
	if (flags & Flag::ePOSITION)
	{
		state.m_jointPosition = c.m_jointPosition;
		state.m_sphericalPositionResidual = c.m_sphericalPositionResidual;
	}
	if (flags & Flag::eVELOCITY)
	{
		state.m_jointVelocity = c.m_jointVelocity;
		for (int i=0; i<getDofCount(); ++i) wake |= state.m_jointVelocity[i]!=0;
	}
	if (flags & Flag::eROOT_TRANSFORM) state.m_rootPose = c.m_rootLinkData.m_transform;
	if (flags & Flag::eROOT_VELOCITIES)
	{
		state.m_rootLinearVelocity = c.m_rootLinkData.m_worldLinVel;
		state.m_rootAngularVelocity = c.m_rootLinkData.m_worldAngVel;
		wake |= !state.m_rootLinearVelocity.isZero() || !state.m_rootAngularVelocity.isZero();
	}
	for (int d=0; d<getDofCount() && (flags & Flag::eFORCE); ++d)
	{
		if (!btConstraintScalarFinite(c.m_jointForce[d])) return invalid("nonfinite joint force",d);
		wake |= c.m_jointForce[d]!=0;
	}
	btAlignedObjectArray<btSpatialForceVector> loads;
	if (flags & links)
	{
		loads = m_cacheLinkForces;
		loads.resize(getLinkCount());
		for (int i=0; i<getLinkCount(); ++i)
		{
			if (flags & Flag::eLINK_FORCE) loads[i].setLinear(c.m_linkForce[i]);
			if (flags & Flag::eLINK_TORQUE) loads[i].setAngular(c.m_linkTorque[i]);
			if (!btConstraintVectorFinite(loads[i].getLinear()) || !btConstraintVectorFinite(loads[i].getAngular()))
				return invalid("nonfinite cached link load",i);
			wake |= !loads[i].getAngular().isZero() || !loads[i].getLinear().isZero();
		}
	}
	btPhysXArticulation staged;
	if (flags & targets)
	{
		staged = *this;
		for (int i=1; i<getLinkCount(); ++i)
		{
			const auto& joint = m_joints[i-1];
			if (!joint.m_dofCount) continue;
			const auto* previous = getJointParameters(i);
			btPhysXArticulationJointParameters p;
			if (previous) p = *previous;
			else p.m_frictionCoefficient = 0;
			for (int d=joint.m_dofOffset; d<joint.m_dofOffset+joint.m_dofCount; ++d)
			{
				auto& axis = p.m_axes[m_dofs[d].m_axis];
				if (flags & Flag::eJOINT_TARGET_POSITIONS)
					wake |= (axis.m_targetPosition = c.m_jointTargetPositions[d]) != state.m_jointPosition[d];
				if (flags & Flag::eJOINT_TARGET_VELOCITIES)
					wake |= (axis.m_targetVelocity = c.m_jointTargetVelocities[d]) != state.m_jointVelocity[d];
			}
			status = staged.setJointParameters(i,p,false);
			if (!status.isOk()) return status;
		}
	}
	if (flags & (Flag::ePOSITION | Flag::eVELOCITY | Flag::eROOT_TRANSFORM | Flag::eROOT_VELOCITIES))
	{
		status = commitState(state);
		if (!status.isOk()) return status;
	}
	else ++m_stateVersion;
	if (flags & targets)
	{
		m_joints = staged.m_joints;
		m_jointParameters = staged.m_jointParameters;
	}
	if (flags & Flag::eFORCE) m_cacheJointForces = c.m_jointForce;
	if (flags & links) m_cacheLinkForces = loads;
	autoWake(autowake,wake);
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::packJointData(const btAlignedObjectArray<btScalar>& maximum,
	btAlignedObjectArray<btScalar>& reduced) const
{
	if (!getLinkCount() || maximum.size()!=6*(getLinkCount()-1)) return invalid("invalid maximum joint array");
	btAlignedObjectArray<btScalar> result;
	for (int d=0; d<getDofCount(); ++d) result.push_back(maximum[maximumSlot(m_dofs[d])]);
	reduced = result;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::unpackJointData(const btAlignedObjectArray<btScalar>& reduced,
	btAlignedObjectArray<btScalar>& maximum) const
{
	if (!getLinkCount() || reduced.size()!=getDofCount()) return invalid("invalid reduced joint array");
	btAlignedObjectArray<btScalar> result;
	result.resize(6*(getLinkCount()-1),btScalar(0));
	for (int d=0; d<getDofCount(); ++d) result[maximumSlot(m_dofs[d])] = reduced[d];
	maximum = result;
	return btConstraintStatus();
}

bool btPhysXArticulation::hasCachedLoads() const
{
	for (int i=0; i<m_linkLoads.size(); ++i) if (m_linkLoads[i].loaded()) return true;
	for (int d=0; d<m_cacheJointForces.size(); ++d)
		if (m_cacheJointForces[d]!=0) return true;
	for (int i=0; i<m_cacheLinkForces.size(); ++i)
		if (!m_cacheLinkForces[i].getLinear().isZero() || !m_cacheLinkForces[i].getAngular().isZero()) return true;
	return false;
}

void btPhysXArticulation::clampJointVelocities(btAlignedObjectArray<btScalar>& velocities) const
{
	// PhysX's frame-start speed scaling indexes the limit by packed DOF slot in
	// its angular-first axis array. The solver rows use the actual axis index.
	const btConstraintAxis nativeSlots[] = {BT_CONSTRAINT_TWIST, BT_CONSTRAINT_SWING1, BT_CONSTRAINT_SWING2};
	btScalar ratio = 1;
	for (int link = 1; link < getLinkCount(); ++link)
	{
		const btPhysXArticulationJointParameters* p = getJointParameters(link);
		if (!p) continue;
		const btPhysXArticulationJointData& joint = *getInboundJoint(link);
		for (int j = 0; j < joint.m_dofCount; ++j)
		{
			const btScalar speed = btFabs(velocities[joint.m_dofOffset + j]);
			const btScalar limit = p->m_axes[nativeSlots[j]].m_maxVelocity;
			if (ratio * speed > limit) ratio = limit / speed;
		}
	}
	if (ratio < 1)
		for (int d = 0; d < getDofCount(); ++d) velocities[d] *= ratio;
}
