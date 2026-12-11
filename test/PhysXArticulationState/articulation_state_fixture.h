#ifndef ARTICULATION_STATE_FIXTURE_H
#define ARTICULATION_STATE_FIXTURE_H

#include "BulletDynamics/Featherstone/btPhysXArticulation.h"

namespace ArticulationStateFixture
{
inline btTransform pose(const btVector3& axis, btScalar angle, const btVector3& position)
{
	return btTransform(btQuaternion(axis, angle), position);
}

inline btAlignedObjectArray<btPhysXArticulationLinkDesc> slider(btScalar mass)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	links[1].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	links[1].m_mass = mass;
	return links;
}

inline btAlignedObjectArray<btPhysXArticulationLinkDesc> branch()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(6);
	const int parents[] = {-1, 0, 1, 0, 2, 3};
	for (int i = 0; i < links.size(); ++i)
	{
		btPhysXArticulationLinkDesc& link = links[i];
		link.m_parentIndex = parents[i];
		link.m_mass = btScalar(1.2 + 0.6 * i);
		link.m_inertia.setValue(btScalar(0.8 + 0.1 * i), btScalar(1.1), btScalar(1.3));
		link.m_comLocalPose = pose(btVector3(2, 3, -1), btScalar(0.14 + 0.13 * i), btVector3(btScalar(0.07 * i), btScalar(0.13), btScalar(-0.09)));
		if (i == 0) continue;
		link.m_parentPose = pose(btVector3(1, -2, 3), btScalar(0.31 * i), btVector3(btScalar(0.2 * i), btScalar(-0.15), btScalar(0.12 * i)));
		link.m_childPose = pose(btVector3(2, 1, 1), btScalar(-0.2 * i), btVector3(btScalar(-0.19), btScalar(0.14 * i), btScalar(-0.06 * i)));
	}
	for (int i = 2; i < links.size(); ++i) links[i].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[2].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	links[3].m_motion[BT_CONSTRAINT_Y] = BT_CONSTRAINT_LIMITED;
	links[4].m_motion[BT_CONSTRAINT_Z] = BT_CONSTRAINT_FREE;
	return links;
}

inline btAlignedObjectArray<btPhysXArticulationLinkDesc> freeBranch()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = branch();
	links[3].m_motion[BT_CONSTRAINT_Y] = BT_CONSTRAINT_FREE;
	return links;
}

inline btPhysXArticulationState state(int dofs, bool movingBase, int sample)
{
	btPhysXArticulationState state;
	state.m_rootPose = pose(btVector3(1, 4, 2), btScalar(0.2 + 0.39 * sample), btVector3(btScalar(0.7), btScalar(-0.35 * sample), btScalar(0.1)));
	if (movingBase)
	{
		state.m_rootLinearVelocity.setValue(btScalar(0.7), btScalar(-0.4 * sample), btScalar(1.1));
		state.m_rootAngularVelocity.setValue(btScalar(-0.64), btScalar(0.53), btScalar(0.29 * sample));
	}
	for (int i = 0; i < dofs; ++i)
	{
		state.m_jointPosition.push_back(btScalar(i % 2 ? -0.73 * sample : 0.21 * (i + sample)));
		state.m_jointVelocity.push_back(btScalar(i % 2 ? 1.9 : -0.4 * (i + sample)));
	}
	return state;
}

inline btAlignedObjectArray<btPhysXArticulationLinkDesc> rotationalBranch()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = branch();
	links.resize(8);
	links[6] = links[5];
	links[7] = links[5];
	links[6].m_parentIndex = 5;
	links[7].m_parentIndex = 4;
	const btConstraintArticulationJointType types[] = {BT_CONSTRAINT_ART_REVOLUTE, BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED,
		BT_CONSTRAINT_ART_SPHERICAL, BT_CONSTRAINT_ART_SPHERICAL, BT_CONSTRAINT_ART_SPHERICAL, BT_CONSTRAINT_ART_PRISMATIC};
	const int axes[] = {1 << BT_CONSTRAINT_SWING2, 1 << BT_CONSTRAINT_TWIST,
		(1 << BT_CONSTRAINT_TWIST) | (1 << BT_CONSTRAINT_SWING1) | (1 << BT_CONSTRAINT_SWING2),
		(1 << BT_CONSTRAINT_TWIST) | (1 << BT_CONSTRAINT_SWING2), 1 << BT_CONSTRAINT_SWING1, 1 << BT_CONSTRAINT_Z};
	for (int i = 2; i < links.size(); ++i)
	{
		links[i].m_jointType = types[i - 2];
		for (int axis = 0; axis < 6; ++axis)
			links[i].m_motion[axis] = (axes[i - 2] & (1 << axis)) ? BT_CONSTRAINT_FREE : BT_CONSTRAINT_LOCKED;
	}
	return links;
}

inline btPhysXArticulationState rotationalState(bool floating, int sample)
{
	btPhysXArticulationState next = state(9, floating, sample);
	next.m_jointPosition[0] = SIMD_2_PI - btScalar(0.005 * sample);
	next.m_jointVelocity[0] = btScalar(.65);
	next.m_jointPosition[1] += 3 * SIMD_2_PI;
	return next;
}
}

#endif
