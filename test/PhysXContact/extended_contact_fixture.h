#ifndef EXTENDED_CONTACT_FIXTURE_H
#define EXTENDED_CONTACT_FIXTURE_H

#include "contact_test_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"

namespace ExtendedContactFixture
{
struct Link
{
	btPhysXArticulation* m_tree;
	const btPhysXArticulationTgsInput* m_input;
	int m_index;
	Link() : m_tree(0), m_input(0), m_index(-1) {}
	Link(btPhysXArticulation& tree, int index, const btPhysXArticulationTgsInput& input)
		: m_tree(&tree), m_input(&input), m_index(index) {}
};

inline void bindLink(btPhysXContactEndpoint& endpoint, const Link& link)
{
	endpoint.m_type = BT_PHYSX_CONTACT_ARTICULATION;
	endpoint.m_shape.m_object = btConstraintObjectRef(link.m_tree->getId(), BT_CONSTRAINT_MULTIBODY_LINK, link.m_index - 1);
}

inline bool slider(btPhysXArticulation& tree, uint64_t id, btScalar offset, btScalar mass, btScalar speed, bool fixedBase = true)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	links[1].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[1].m_parentPose.getOrigin().setX(offset);
	links[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	links[1].m_mass = mass;
	btPhysXArticulationState state;
	state.m_jointPosition.push_back(0);
	state.m_jointVelocity.push_back(speed);
	const btConstraintStatus status = tree.initialize(id, fixedBase, links, &state);
	if (status.isOk()) tree.setUseNativeJointDefaults(false);
	return status.isOk();
}

inline bool floating(btPhysXArticulation& tree, uint64_t id, int count, const btVector3& origin,
	const btVector3& velocity, const btVector3& spin = btVector3(0, 0, 0), btScalar mass = 1)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(count);
	for (int i = 0; i < count; ++i)
	{
		links[i].m_mass = mass;
		links[i].m_parentIndex = i - 1;
		if (i) links[i].m_parentPose.getOrigin().setX(btScalar(.45));
	}
	btPhysXArticulationState state;
	state.m_rootPose.setOrigin(origin);
	state.m_rootLinearVelocity = velocity;
	state.m_rootAngularVelocity = spin;
	return tree.initialize(id, false, links, &state).isOk();
}

inline btConstraintStatus step(const btPhysXContactFrame& frame, btScalar dt, int positions, int velocities,
	const Link (&links)[2], btPhysXTgsRigidBodyState (&states)[2], btPhysXPatchContactResult& result, bool patch = false)
{
	btPhysXArticulationTgs treeSteps[2];
	btPhysXTgsRigidBody work[2];
	btPhysXTgsRigidBody* rigids[2] = {0, 0};
	btPhysXTgsContactBody endpoints[2];
	const bool sameTree = links[0].m_tree && links[0].m_tree == links[1].m_tree;
	for (int i = 0; i < 2; ++i)
	{
		if (links[i].m_tree)
		{
			const int slot = sameTree ? 0 : i;
			if (slot == i)
			{
				btPhysXArticulationTgsInput input = *links[i].m_input;
				input.m_positionIterations = positions;
				input.m_velocityIterations = velocities;
				const btConstraintStatus status = treeSteps[i].begin(*links[i].m_tree, dt, input);
				if (!status.isOk()) return status;
			}
			endpoints[i] = btPhysXTgsContactBody(treeSteps[slot], links[i].m_index);
		}
		else
		{
			const btConstraintStatus status = work[i].initialize(frame.m_input.m_step, frame.m_input.m_endpoints[i], states[i]);
			if (!status.isOk()) return status;
			endpoints[i] = btPhysXTgsContactBody(work[i]);
			rigids[i] = &work[i];
		}
	}
	btPhysXHardContactTgs solver;
	btConstraintStatus status = patch ? solver.preparePatch(frame, endpoints[0], endpoints[1], dt, positions, velocities) :
		solver.prepareNormal(frame, endpoints[0], endpoints[1], dt, positions, velocities);
	if (!status.isOk()) return status;
	for (int iteration = 0; iteration < positions + velocities; ++iteration)
	{
		for (int i = 0; status.isOk() && i < 2; ++i)
			if (treeSteps[i].getPhase() != btPhysXArticulationTgs::Idle) status = treeSteps[i].startIteration();
		if (status.isOk()) status = solver.solveIteration(rigids[0], rigids[1]);
		for (int i = 0; status.isOk() && i < 2; ++i)
		{
			if (treeSteps[i].getPhase() != btPhysXArticulationTgs::Idle) status = treeSteps[i].endIteration();
			if (rigids[i] && iteration < positions) status = rigids[i]->advance(dt / btScalar(positions));
		}
		if (!status.isOk()) return status;
	}
	for (int i = 0; i < 2; ++i)
	{
		if (treeSteps[i].getPhase() == btPhysXArticulationTgs::Writeback)
		{
			status = treeSteps[i].finish();
			if (!status.isOk()) return status;
		}
		if (rigids[i]) states[i] = rigids[i]->getState();
	}
	result.m_normalImpulses = solver.getImpulses();
	result.m_frictionImpulses = solver.getFrictionImpulses();
	result.m_torsionalImpulses = solver.getTorsionalImpulses();
	result.m_patches = solver.getPatchStates();
	return btConstraintStatus();
}
}

#endif
