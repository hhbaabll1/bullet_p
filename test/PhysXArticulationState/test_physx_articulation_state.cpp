#include "articulation_state_fixture.h"
#include <algorithm>
#include <cstring>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const uint64_t kTreeId = UINT64_C(0xf0123456789abcde);
const btScalar kTolerance = btScalar(3e-6);

bool near(const btVector3& a, const btVector3& b)
{
	return (a - b).length() < kTolerance;
}

bool topology()
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> links = ArticulationStateFixture::branch();
	btPhysXArticulation tree;
	CHECK(tree.initialize(kTreeId, true, links).isOk());
	CHECK(tree.getId() == kTreeId && tree.hasFixedBase());
	CHECK(tree.getLinkCount() == 6 && tree.getDofCount() == 3);
	CHECK(tree.getLink(0)->m_parentIndex == -1 && tree.getInboundJoint(0) == 0);
	CHECK(tree.getInboundJoint(1)->m_dofCount == 0);
	CHECK(tree.getLink(5)->m_jointType == BT_CONSTRAINT_ART_FIXED && tree.getInboundJoint(5)->m_dofCount == 0);
	CHECK(tree.getLink(3)->m_motion[BT_CONSTRAINT_Y] == BT_CONSTRAINT_LIMITED);
	for (int axis = 0; axis < 3; ++axis)
	{
		const int linkIndex = axis + 2;
		CHECK(tree.getDofIndex(linkIndex, btConstraintAxis(axis)) == axis);
		CHECK(tree.getDofIndex(linkIndex, btConstraintAxis((axis + 1) % 3)) == -1);
		CHECK(tree.getDof(axis)->m_linkIndex == linkIndex && tree.getDof(axis)->m_axis == btConstraintAxis(axis));
		CHECK(tree.getState().m_jointPosition[axis] == 0 && tree.getState().m_jointVelocity[axis] == 0);
	}
	CHECK(tree.getDof(-1) == 0 && tree.getDof(3) == 0);
	CHECK(tree.getLink(-1) == 0 && tree.getLinkState(6) == 0 && tree.getInboundJoint(6) == 0);
	CHECK(tree.getDofIndex(1, BT_CONSTRAINT_X) == -1);
	CHECK(tree.getLink(4)->m_mass == links[4].m_mass && tree.getLink(4)->m_inertia == links[4].m_inertia);

	const btPhysXArticulationState state = ArticulationStateFixture::state(3, true, 2);
	CHECK(tree.setState(state).isOk());
	btAlignedObjectArray<btConstraintObjectRef> refs;
	refs.push_back(btConstraintObjectRef(kTreeId, BT_CONSTRAINT_MULTIBODY_LINK, -1));
	refs.push_back(btConstraintObjectRef(kTreeId, BT_CONSTRAINT_MULTIBODY_LINK, 2));
	refs.push_back(btConstraintObjectRef(kTreeId, BT_CONSTRAINT_MULTIBODY_LINK, 4));
	btConstraintFrameSnapshot snapshot;
	CHECK(snapshot.capture(1, btScalar(1.0 / 60), refs, tree).isOk());
	CHECK(snapshot.m_states[0].m_position.size() == 0 && snapshot.m_states[2].m_position.size() == 0);
	CHECK(snapshot.m_states[1].m_position.size() == 1 && snapshot.m_states[1].m_velocity.size() == 1);
	CHECK(snapshot.m_states[1].m_position[0] == state.m_jointPosition[1] && snapshot.m_states[1].m_velocity[0] == state.m_jointVelocity[1]);
	CHECK(near(snapshot.m_states[1].m_comWorld.getOrigin(), tree.getLinkState(3)->m_comWorld.getOrigin()));
	btConstraintCoordinateState unchanged;
	unchanged.m_position.push_back(42);
	CHECK(tree.read(btConstraintObjectRef(1, BT_CONSTRAINT_MULTIBODY_LINK, -1), unchanged).m_code == BT_CONSTRAINT_MISSING_REFERENCE);
	CHECK(tree.read(btConstraintObjectRef(kTreeId, BT_CONSTRAINT_MULTIBODY_LINK, std::numeric_limits<int>::max()), unchanged).m_code == BT_CONSTRAINT_MISSING_REFERENCE);
	CHECK(tree.read(btConstraintObjectRef(kTreeId, BT_CONSTRAINT_RIGID_BODY), unchanged).m_code == BT_CONSTRAINT_MISSING_REFERENCE);
	CHECK(unchanged.m_position.size() == 1 && unchanged.m_position[0] == 42);
	return true;
}

bool kinematics()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(3);
	links[0].m_comLocalPose.setOrigin(btVector3(1, 0, 0));
	links[1].m_parentIndex = 0;
	links[1].m_parentPose = ArticulationStateFixture::pose(btVector3(0, 0, 1), SIMD_HALF_PI, btVector3(0, 1, 0));
	links[1].m_comLocalPose.setOrigin(btVector3(1, 0, 0));
	links[2].m_parentIndex = 1;
	links[2].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[2].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	links[2].m_childPose.setOrigin(btVector3(1, 0, 0));
	btPhysXArticulationState state;
	state.m_rootLinearVelocity.setValue(1, 2, 3);
	state.m_rootAngularVelocity.setValue(0, 0, 2);
	state.m_jointPosition.push_back(btScalar(0.5));
	state.m_jointVelocity.push_back(-2);
	btPhysXArticulation tree;
	CHECK(tree.initialize(kTreeId, false, links, &state).isOk());
	const btPhysXArticulationLinkState& fixed = *tree.getLinkState(1);
	const btPhysXArticulationLinkState& slider = *tree.getLinkState(2);
	CHECK(near(fixed.m_actorWorld.getOrigin(), btVector3(0, 1, 0)));
	CHECK(near(fixed.m_comWorld.getOrigin(), btVector3(0, 2, 0)));
	CHECK(near(fixed.m_linearVelocity, btVector3(-3, 0, 3)));
	CHECK(near(slider.m_actorWorld.getOrigin(), btVector3(0, btScalar(0.5), 0)));
	CHECK(near(slider.m_comWorld.getOrigin(), btVector3(0, btScalar(0.5), 0)));
	CHECK(near(slider.m_linearVelocity, btVector3(0, -2, 3)));
	CHECK(near(slider.m_angularVelocity, btVector3(0, 0, 2)));
	CHECK(near(slider.m_actorWorld.getBasis().getColumn(0), btVector3(0, 1, 0)));
	state.m_rootPose.setOrigin(btVector3(2, 3, 4));
	state.m_jointPosition[0] = btScalar(-0.25);
	state.m_jointVelocity[0] = btScalar(0.75);
	CHECK(tree.setState(state).isOk());
	CHECK(near(tree.getLinkState(2)->m_comWorld.getOrigin(), btVector3(2, btScalar(2.75), 4)));
	CHECK(near(tree.getLinkState(2)->m_linearVelocity, btVector3(btScalar(1.5), btScalar(0.75), 3)));
	return true;
}

bool motion()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	for (int kind = BT_CONSTRAINT_ART_FIXED; kind <= BT_CONSTRAINT_ART_SPHERICAL; ++kind)
	{
		links[1].m_jointType = btConstraintArticulationJointType(kind);
		for (int code = 0; code < 729; ++code)
		{
			int digits = code;
			int linear = 0, angular = 0;
			for (int axis = 0; axis < 6; ++axis)
			{
				links[1].m_motion[axis] = btConstraintMotion(digits % 3);
				digits /= 3;
				if (links[1].m_motion[axis] != BT_CONSTRAINT_LOCKED)
				{
					if (axis <= BT_CONSTRAINT_Z) ++linear;
					else ++angular;
				}
			}
			const bool accepted = linear + angular == 0 ||
				(kind == BT_CONSTRAINT_ART_PRISMATIC && linear == 1 && angular == 0) ||
				((kind == BT_CONSTRAINT_ART_REVOLUTE || kind == BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED) && linear == 0 && angular == 1) ||
				(kind == BT_CONSTRAINT_ART_SPHERICAL && linear == 0);
			btPhysXArticulation tree;
			const btConstraintStatus status = tree.initialize(kTreeId, true, links);
			CHECK(status.isOk() == accepted);
			if (status.isOk())
			{
				CHECK(tree.getDofCount() == linear + angular);
				CHECK(tree.getLink(1)->m_jointType == (code ? kind : BT_CONSTRAINT_ART_FIXED));
				int dof = 0;
				for (int axis = 0; axis < 6; ++axis)
					if (links[1].m_motion[axis] != BT_CONSTRAINT_LOCKED)
					{
						CHECK(tree.getDofIndex(1, btConstraintAxis(axis)) == dof);
						++dof;
					}
			}
		}
	}
	return true;
}

bool validation()
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> valid = ArticulationStateFixture::branch();
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = valid;
	const btPhysXArticulationState state = ArticulationStateFixture::state(3, true, 2);
	btPhysXArticulation tree;
	CHECK(tree.initialize(kTreeId, false, valid, &state).isOk());
	CHECK(tree.initialize(0, true, valid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	links[1].m_parentIndex = -1;
	CHECK(tree.initialize(2, true, links).m_index == 1);
	links[1].m_parentIndex = 3;
	CHECK(tree.initialize(2, true, links).m_index == 1);
	links = valid;
	links[3].m_jointType = BT_CONSTRAINT_ART_REVOLUTE;
	CHECK(tree.initialize(2, true, links).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	links[3].m_jointType = btConstraintArticulationJointType(BT_CONSTRAINT_ART_SPHERICAL + 1);
	CHECK(tree.initialize(2, true, links).m_code == BT_CONSTRAINT_UNSUPPORTED);
	links = valid;
	links[0].m_childPose.setOrigin(btVector3(1, 0, 0));
	CHECK(tree.initialize(2, true, links).m_index == 0);
	links = valid;
	links[3].m_mass = 0;
	CHECK(tree.initialize(2, true, links).m_index == 3);
	links = valid;
	links[3].m_inertia.setX(-1);
	CHECK(tree.initialize(2, true, links).m_index == 3);
	links = valid;
	links[2].m_parentPose.getBasis()[2][2] *= -1;
	CHECK(tree.initialize(2, true, links).m_index == 2);

	btPhysXArticulationState bad = state;
	bad.m_jointPosition.pop_back();
	CHECK(tree.setState(bad).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	bad = state;
	bad.m_jointVelocity[1] = std::numeric_limits<btScalar>::infinity();
	CHECK(tree.setState(bad).m_index == 3);
	bad = state;
	bad.m_rootAngularVelocity.setX(std::numeric_limits<btScalar>::quiet_NaN());
	CHECK(tree.setState(bad).m_index == 0);
	bad = state;
	bad.m_rootAngularVelocity.setValue(std::numeric_limits<btScalar>::max(), std::numeric_limits<btScalar>::max(), std::numeric_limits<btScalar>::max());
	bad.m_jointPosition[0] = 10;
	CHECK(tree.setState(bad).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(tree.getId() == kTreeId && !tree.hasFixedBase());
	CHECK(tree.getState().m_jointPosition[0] == state.m_jointPosition[0] && tree.getState().m_rootAngularVelocity == state.m_rootAngularVelocity);
	CHECK(tree.setState(tree.getState()).isOk());
	return true;
}

bool archive()
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> links = ArticulationStateFixture::branch();
	const btPhysXArticulationState state = ArticulationStateFixture::state(3, true, 4);
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(kTreeId, false, links, &state).isOk());
	btAlignedObjectArray<unsigned char> bytes;
	CHECK(tree.writeBinary(bytes).isOk());
	CHECK(std::memcmp(&bytes[0], "BTPXART1", 8) == 0);
	btPhysXArticulation restored;
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(restored.getId() == kTreeId && !restored.hasFixedBase() && !restored.usesNativeJointDefaults());
	btAlignedObjectArray<unsigned char> again;
	CHECK(restored.writeBinary(again).isOk());
	CHECK(again.size() == bytes.size() && std::memcmp(&again[0], &bytes[0], bytes.size()) == 0);
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		CHECK(near(restored.getLinkState(i)->m_comWorld.getOrigin(), tree.getLinkState(i)->m_comWorld.getOrigin()));
		CHECK(near(restored.getLinkState(i)->m_linearVelocity, tree.getLinkState(i)->m_linearVelocity));
	}
	const btPhysXArticulationState next = ArticulationStateFixture::state(3, true, 5);
	CHECK(restored.setState(next).isOk() && tree.setState(next).isOk());
	CHECK(near(restored.getLinkState(4)->m_comWorld.getOrigin(), tree.getLinkState(4)->m_comWorld.getOrigin()));
	CHECK(restored.readBinary(0, bytes.size()).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	for (int i = 0; i < bytes.size(); ++i) CHECK(restored.readBinary(&bytes[0], i).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	again.push_back(0);
	CHECK(restored.readBinary(&again[0], again.size()).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	again = bytes;
	again[24] = 255;  // link count exceeds the bytes supplied
	CHECK(restored.readBinary(&again[0], again.size()).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	again = bytes;
	again[184 + 384] = 2;  // First child cannot be its own parent.
	CHECK(restored.readBinary(&again[0], again.size()).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	again = bytes;
	for (int i = again.size() - 8; i < again.size(); ++i) again[i] = 255;  // Nonfinite joint velocity.
	CHECK(restored.readBinary(&again[0], again.size()).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	CHECK(restored.getId() == kTreeId && restored.getState().m_jointVelocity[2] == next.m_jointVelocity[2]);
	btAlignedObjectArray<btPhysXArticulationLinkDesc> base;
	base.resize(1);
	CHECK(tree.initialize(2, true, base).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(restored.hasFixedBase() && restored.getLinkCount() == 1 && restored.getDofCount() == 0);
	return true;
}
}

int main(int argc, char** argv)
{
	struct Case { const char* name; bool (*run)(); };
	const Case cases[] = {{"topology", topology}, {"kinematics", kinematics}, {"motion", motion}, {"validation", validation}, {"archive", archive}};
	if (argc == 2)
		for (const Case& test : cases)
			if (std::strcmp(test.name, argv[1]) == 0) return test.run() ? 0 : 1;
	return 2;
}
