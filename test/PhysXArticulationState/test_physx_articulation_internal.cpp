#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include <cstring>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kTolerance = btScalar(2e-5);
bool near(btScalar a, btScalar b) { return btFabs(a - b) < kTolerance; }

btAlignedObjectArray<btPhysXArticulationLinkDesc> twoLinks(btConstraintArticulationJointType type,
	btConstraintAxis axis, btConstraintMotion motion)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	links[1].m_jointType = type;
	links[1].m_motion[axis] = motion;
	links[1].m_mass = 4;
	return links;
}

btPhysXArticulationTgsInput inputFor(int links, int positions = 1, int velocities = 1)
{
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = positions;
	input.m_velocityIterations = velocities;
	input.m_linkCfmScales.resize(links, btScalar(0));
	return input;
}

bool limits()
{
	const btConstraintArticulationJointType types[] = {BT_CONSTRAINT_ART_PRISMATIC, BT_CONSTRAINT_ART_REVOLUTE,
		BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED, BT_CONSTRAINT_ART_SPHERICAL};
	btPhysXArticulationTgs tgs;
	for (int i = 0; i < 4; ++i)
	{
		const btConstraintAxis axis = i == 0 ? BT_CONSTRAINT_X : BT_CONSTRAINT_SWING2;
		btAlignedObjectArray<btPhysXArticulationLinkDesc> links = twoLinks(types[i], axis, BT_CONSTRAINT_LIMITED);
		if (types[i] == BT_CONSTRAINT_ART_SPHERICAL) links[1].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
		btPhysXArticulation tree;
		CHECK(tree.initialize(16 + i, true, links).isOk());
		const int d = tree.getDofIndex(1, axis);
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient = 0;
		for (int sign = -1; sign <= 1; sign += 2)
		{
			const btScalar offset = types[i] == BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED ? btScalar(8) : btScalar(0);
			p.m_axes[axis].m_lower = offset - btScalar(0.25);
			p.m_axes[axis].m_upper = offset + btScalar(0.25);
			CHECK(tree.setJointParameters(1, p).isOk());
			btPhysXArticulationState state = tree.getState();
			state.m_jointPosition[d] = offset + sign * btScalar(0.225);
			state.m_jointVelocity[d] = sign * btScalar(2);
			CHECK(tree.setState(state).isOk());
			CHECK(tgs.begin(tree, btScalar(0.2), inputFor(2, 4)).isOk());
			CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
			CHECK(near(tgs.getWorkingState().m_jointPosition[d], offset + sign * btScalar(0.25)));
			CHECK(near(tgs.getWorkingState().m_jointVelocity[d], sign * btScalar(0.5)));
			while (tgs.getPhase() != btPhysXArticulationTgs::Writeback)
				CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
			CHECK(tgs.finish().isOk());
			CHECK(near(tree.getState().m_jointPosition[d], offset + sign * btScalar(0.25)));
			CHECK(near(tree.getState().m_jointVelocity[d], 0));
		}
	}
	std::cout << "predictive_limit_joint_types=4 lower_upper_cases=8\n";
	return true;
}

bool drives()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = twoLinks(BT_CONSTRAINT_ART_PRISMATIC, BT_CONSTRAINT_Z, BT_CONSTRAINT_FREE);
	btPhysXArticulation tree;
	btPhysXArticulationTgs tgs;
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient = 0;
	btPhysXArticulationJointAxisParameters& z = p.m_axes[BT_CONSTRAINT_Z];
	z.m_stiffness = 30;
	z.m_damping = 5;
	z.m_targetPosition = btScalar(0.8);
	z.m_targetVelocity = btScalar(0.3);
	z.m_maxForce = 100;
	z.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
	btPhysXArticulationTgsInput input = inputFor(2);
	const btScalar dt = btScalar(0.1);
	CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
	CHECK(tgs.step(tree, dt, input).isOk());
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar(0.53125)));
	CHECK(near(tree.getState().m_jointPosition[0], btScalar(0.053125)));
	z.m_driveType = BT_PHYSX_ART_DRIVE_ACCELERATION;
	for (int mass = 1; mass <= 4; mass *= 4)
	{
		links[1].m_mass = btScalar(mass);
		CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
		CHECK(tgs.step(tree, dt, input).isOk());
		CHECK(near(tree.getState().m_jointVelocity[0], btScalar(2.55 / 1.8)));
	}
	// Fixed slider: the largest linear response at the child COM is 1/4.
	input.m_linkCfmScales[1] = btScalar(0.4);
	input.m_lengthScale = 2;
	CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
	CHECK(tgs.step(tree, dt, input).isOk());
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar((2.55 / 1.8) / 1.2)));
	input.m_linkCfmScales[1] = 0;
	input.m_lengthScale = 1;
	z.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
	z.m_maxForce = 1;
	for (int forceUnits = 0; forceUnits < 2; ++forceUnits)
	{
		input.m_driveLimitsAreForces = forceUnits != 0;
		CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
		CHECK(tgs.step(tree, dt, input).isOk());
		CHECK(near(tree.getState().m_jointVelocity[0], (forceUnits ? dt : btScalar(1)) / 4));
	}
	z.m_envelope.m_maxEffort = 2;
	z.m_envelope.m_maxActuatorVelocity = 50;
	CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
	CHECK(tgs.step(tree, dt, input).isOk());
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar(0.05)));
	z.m_envelope = btPhysXArticulationDriveEnvelope();
	z.m_maxVelocity = btScalar(0.015);
	CHECK(tree.initialize(25, true, links).isOk() && tree.setJointParameters(1, p).isOk());
	CHECK(tgs.step(tree, dt, input).isOk());
	CHECK(near(tree.getState().m_jointVelocity[0], z.m_maxVelocity));
	std::cout << "implicit_force_and_acceleration=ok impulse_and_force_caps=ok envelope_and_velocity_caps=ok\n";
	return true;
}

bool friction()
{
	btPhysXArticulation tree;
	btPhysXArticulationTgs tgs;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = twoLinks(BT_CONSTRAINT_ART_PRISMATIC, BT_CONSTRAINT_X, BT_CONSTRAINT_FREE);
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient = 0;
	btPhysXArticulationJointAxisParameters& x = p.m_axes[BT_CONSTRAINT_X];
	x.m_staticFrictionEffort = 2;
	x.m_dynamicFrictionEffort = 1;
	x.m_viscousFrictionCoefficient = btScalar(0.5);
	btPhysXArticulationTgsInput input = inputFor(2, 1, 0);
	const btScalar dt = btScalar(0.1);
	for (int slide = 0; slide < 2; ++slide)
	{
		btPhysXArticulationState initial;
		initial.m_jointPosition.push_back(0);
		initial.m_jointVelocity.push_back(slide ? btScalar(2) : btScalar(0.03));
		CHECK(tree.initialize(26, true, links, &initial).isOk() && tree.setJointParameters(1, p).isOk());
		CHECK(tgs.step(tree, dt, input).isOk());
		CHECK(near(tree.getState().m_jointVelocity[0], slide ? btScalar(1.95) : btScalar(0)));
	}

	links.resize(3);
	links[2].m_parentIndex = 1;
	links[2].m_mass = 2;
	links[2].m_parentPose.setOrigin(btVector3(2, 0, 0));
	btPhysXArticulationState initial;
	initial.m_jointPosition.push_back(0);
	initial.m_jointVelocity.push_back(1);
	p = btPhysXArticulationJointParameters();
	p.m_frictionCoefficient = btScalar(0.25);
	input = inputFor(3, 1, 0);
	input.m_gravity.setValue(0, -10, 0);
	for (int substep = 0; substep < 2; ++substep)
	{
		input.m_externalForcesEveryPositionIteration = substep != 0;
		CHECK(tree.initialize(26, true, links, &initial).isOk() && tree.setJointParameters(1, p).isOk());
		CHECK(tgs.step(tree, dt, input).isOk());
		// The descendant adds 20 units of force and 40 units of torque at the joint.
		CHECK(near(tree.getState().m_jointVelocity[0], substep ? btScalar(1) : btScalar(1. - 2.5 / 6)));
	}
	std::cout << "static_stick=ok dynamic_viscous_slide=ok legacy_subtree_force_and_torque=ok\n";
	return true;
}

bool archive()
{
	using namespace ArticulationStateFixture;
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> links = rotationalBranch();
	btPhysXArticulation tree, restored;
	CHECK(tree.initialize(27, false, links).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_sphericalPositionResidual.resize(links.size(), btVector3(0, 0, 0));
	initial.m_sphericalPositionResidual[5].setY(btScalar(0.02));
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient = 0;
	btPhysXArticulationJointAxisParameters& swivel = p.m_axes[BT_CONSTRAINT_SWING2];
	swivel.m_driveType = BT_PHYSX_ART_DRIVE_ACCELERATION;
	swivel.m_targetPosition = btScalar(0.25);
	swivel.m_targetVelocity = btScalar(-0.03);
	swivel.m_stiffness = 25;
	swivel.m_envelope.m_maxEffort = 2;
	swivel.m_envelope.m_speedEffortGradient = btScalar(0.4);
	swivel.m_envelope.m_maxActuatorVelocity = 3;
	swivel.m_envelope.m_velocityDependentResistance = btScalar(0.1);
	swivel.m_staticFrictionEffort = btScalar(0.2);
	swivel.m_dynamicFrictionEffort = btScalar(0.1);
	swivel.m_maxVelocity = 5;
	CHECK(tree.setJointParameters(5, p).isOk());
	CHECK(tree.setJointParameters(2, *tree.getJointParameters(5)).isOk());
	btAlignedObjectArray<unsigned char> bytes, roundTrip;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART3", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(!restored.usesNativeJointDefaults());
	CHECK(restored.writeBinary(roundTrip).isOk() && roundTrip.size() == bytes.size());
	CHECK(std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size() - 1).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	CHECK(restored.writeBinary(roundTrip).isOk() && std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);

	const uint64_t version = tree.getDefinitionVersion();
	btPhysXArticulationTgsInput input = inputFor(tree.getLinkCount(), 4, 2);
	btPhysXArticulationTgs solver, other;
	input.m_linkCfmScales[0] = 2;
	CHECK(solver.begin(tree, btScalar(0.01), input).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_linkCfmScales[0] = btScalar(0.05);
	swivel.m_lower = 2;
	swivel.m_upper = 1;
	CHECK(tree.setJointParameters(5, p).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	swivel.m_upper = swivel.m_lower = 0;
	swivel.m_staticFrictionEffort = 0;
	CHECK(tree.setJointParameters(5, p).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	swivel.m_staticFrictionEffort = btScalar(0.2);
	swivel.m_targetPosition = std::numeric_limits<btScalar>::infinity();
	CHECK(tree.setJointParameters(5, p).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	swivel.m_targetPosition = btScalar(0.25);
	CHECK(solver.begin(tree, btScalar(0.01), input).isOk() && solver.startIteration().isOk());
	CHECK(tree.setJointParameters(5, p).isOk() && tree.getDefinitionVersion() == version);
	CHECK(solver.endIteration().m_code == BT_CONSTRAINT_STALE_FRAME);
	for (int i = 0; i < 30; ++i)
	{
		CHECK(solver.step(tree, btScalar(0.01), input).isOk());
		CHECK(other.step(restored, btScalar(0.01), input).isOk());
	}
	CHECK(tree.writeBinary(bytes).isOk() && restored.writeBinary(roundTrip).isOk());
	CHECK(bytes.size() == roundTrip.size() && std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	std::cout << "archive_version=3 step_continuation=30\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*test)(); } cases[] = {
		{"limits", limits}, {"drives", drives}, {"friction", friction}, {"archive", archive}
	};
	if (argc == 2)
		for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
			if (std::strcmp(argv[1], cases[i].name) == 0) return cases[i].test() ? 0 : 1;
	return 2;
}
