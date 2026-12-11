#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include <cstring>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }

btAlignedObjectArray<btPhysXArticulationLinkDesc> sliders(bool chain)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(4);
	for (int i = 1; i < links.size(); ++i)
	{
		links[i].m_parentIndex = i == 2 && chain ? 1 : 0;
		links[i].m_mass = btScalar(i + 1);
		links[i].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
		links[i].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	}
	return links;
}

btPhysXArticulationMimicJoint mimicJoint()
{
	btPhysXArticulationMimicJoint joint;
	joint.m_a = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_X);
	joint.m_b = btPhysXArticulationAxisRef(2, BT_CONSTRAINT_X);
	joint.m_ratio = btScalar(-0.7);
	joint.m_offset = btScalar(0.03);
	return joint;
}

btPhysXArticulationFixedTendon fixedBranch()
{
	btPhysXArticulationFixedTendon tendon;
	tendon.m_spring.m_offset = btScalar(0.33);
	tendon.m_spring.m_stiffness = 25;
	tendon.m_spring.m_damping = 2;
	tendon.m_spring.m_limitStiffness = 37;
	tendon.m_length.m_restLength = btScalar(0.2);
	tendon.m_length.m_lower = btScalar(0.05);
	tendon.m_length.m_upper = btScalar(0.35);
	tendon.m_joints.resize(4);
	const int linkOrder[] = {0, 1, 3, 2};
	const int parent[] = {-1, 0, 0, 1};
	const btScalar measure[] = {8, 1, 0, btScalar(-0.5)};
	const btScalar effort[] = {9, btScalar(1.6), btScalar(-0.8), 0};
	for (int i = 0; i < 4; ++i)
	{
		btPhysXArticulationTendonJoint& node = tendon.m_joints[i];
		node.m_joint = btPhysXArticulationAxisRef(linkOrder[i], BT_CONSTRAINT_X);
		node.m_parent = parent[i];
		node.m_coefficient = measure[i];
		node.m_recipCoefficient = effort[i];
	}
	return tendon;
}

btPhysXArticulationSpatialTendon spatialBranch()
{
	btPhysXArticulationSpatialTendon tendon;
	tendon.m_spring.m_offset = btScalar(0.2);
	tendon.m_spring.m_stiffness = 12;
	tendon.m_spring.m_damping = 1;
	tendon.m_spring.m_limitStiffness = 30;
	tendon.m_attachments.resize(4);
	const btScalar coefficients[] = {btScalar(0.5), btScalar(0.5), 2, btScalar(-0.25)};
	for (int i = 0; i < 4; ++i)
	{
		btPhysXArticulationAttachment& node = tendon.m_attachments[i];
		node.m_link = i;
		node.m_parent = i < 2 ? i - 1 : 1;
		node.m_coefficient = coefficients[i];
	}
	btPhysXArticulationTendonLength& leafA = tendon.m_attachments[2].m_length;
	leafA.m_restLength = btScalar(4.3);
	leafA.m_lower = 4;
	leafA.m_upper = btScalar(4.4);
	btPhysXArticulationTendonLength& leafB = tendon.m_attachments[3].m_length;
	leafB.m_restLength = btScalar(-0.35);
	leafB.m_lower = btScalar(-0.3);
	leafB.m_upper = btScalar(0.5);
	return tendon;
}

bool mimic()
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(60, true, sliders(true)).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointPosition[0] = btScalar(0.12);
	initial.m_jointPosition[1] = btScalar(-0.09);
	initial.m_jointVelocity[0] = btScalar(0.3);
	initial.m_jointVelocity[1] = btScalar(-0.5);
	btPhysXArticulationCouplings definition;
	definition.m_mimicJoints.push_back(mimicJoint());
	btPhysXArticulationMimicJoint& joint = definition.m_mimicJoints[0];
	btPhysXArticulationTgsInput input;
	btPhysXArticulationTgs tgs;
	const btScalar h = btScalar(0.02);
	for (int mode = 0; mode < 4; ++mode)
	{
		joint.m_ratio = mode % 2 ? btScalar(0.6) : btScalar(-0.7);
		joint.m_naturalFrequency = mode != 0 ? btScalar(7) : btScalar(0);
		joint.m_dampingRatio = mode == 0 || mode == 3 ? btScalar(1.2) : btScalar(-1);
		CHECK(tree.setCouplings(definition).isOk() && tree.setState(initial).isOk());
		CHECK(tgs.begin(tree, 4 * h, input).isOk());
		CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
		// Two serial sliders with masses 2 and 3. The inverse generalized
		// mass has off-diagonal entries -1/2 even with a fixed base.
		const btScalar responseA = btScalar(0.5) - btScalar(0.5) * joint.m_ratio;
		const btScalar responseB = -btScalar(0.5) + btScalar(5. / 6) * joint.m_ratio;
		const btScalar response = responseA + joint.m_ratio * responseB;
		const btScalar error = initial.m_jointPosition[0] + joint.m_ratio * initial.m_jointPosition[1] + joint.m_offset;
		const btScalar speed = initial.m_jointVelocity[0] + joint.m_ratio * initial.m_jointVelocity[1];
		btScalar erp = 1, cfm = 0;
		if (mode == 3)
		{
			const btScalar a = h * 49;
			const btScalar damping = btScalar(14) * joint.m_dampingRatio;
			erp = a / (a + damping);
			cfm = response / (h * (a + damping));
		}
		const btScalar impulse = -(speed + erp * error / h) / (response + cfm);
		const btPhysXArticulationState& staged = tgs.getWorkingState();
		CHECK(near(staged.m_jointVelocity[0], initial.m_jointVelocity[0] + responseA * impulse));
		CHECK(near(staged.m_jointVelocity[1], initial.m_jointVelocity[1] + responseB * impulse));
		CHECK(near(staged.m_jointPosition[0], initial.m_jointPosition[0] + staged.m_jointVelocity[0] * h));
		while (tgs.getPhase() != btPhysXArticulationTgs::Writeback)
			CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
		CHECK(tgs.finish().isOk());
		CHECK(near(tree.getState().m_jointVelocity[0] + joint.m_ratio * tree.getState().m_jointVelocity[1], 0));
	}
	std::cout << "mimic_cross_response=ok hard_soft_signed_ratio=ok velocity_phase=ok\n";
	return true;
}

btScalar implicitTerm(btScalar response, btScalar dt, btScalar k, btScalar d, btScalar speed, btScalar error)
{
	const btScalar a = dt * (dt * k + d);
	return -(a * speed + k * dt * error) / (1 + response * a);
}

bool fixedTendon()
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(61, true, sliders(true)).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointPosition[0] = btScalar(0.2);
	initial.m_jointPosition[1] = btScalar(0.1);
	initial.m_jointPosition[2] = btScalar(0.7);
	initial.m_jointVelocity[0] = btScalar(0.3);
	initial.m_jointVelocity[1] = btScalar(-0.2);
	initial.m_jointVelocity[2] = btScalar(0.9);
	btPhysXArticulationCouplings definition;
	definition.m_fixedTendons.push_back(fixedBranch());
	btPhysXArticulationFixedTendon& tendon = definition.m_fixedTendons[0];
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 1;
	input.m_velocityIterations = 0;
	btPhysXArticulationTgs tgs;
	const btScalar h = btScalar(0.08);
	for (int side = 0; side < 2; ++side)
	{
		tendon.m_spring.m_offset = side ? btScalar(-0.3) : btScalar(0.33);
		CHECK(tree.setCouplings(definition).isOk() && tree.setState(initial).isOk());
		CHECK(tgs.step(tree, h, input).isOk());
		const btScalar length = btScalar(0.2 - 0.05) + tendon.m_spring.m_offset;
		const btScalar speed = btScalar((0.3 + 0.1) / 3);
		const btScalar error = (length - tendon.m_length.m_restLength) / 3;
		const btScalar limitError = (length - (side ? tendon.m_length.m_lower : tendon.m_length.m_upper)) / 3;
		const btPhysXArticulationTendonSpring& spring = tendon.m_spring;
		const btScalar responses[] = {btScalar(0.5), btScalar(0.25)};
		btScalar impulse[2];
		for (int member = 0; member < 2; ++member)
			impulse[member] = tendon.m_joints[member + 1].m_recipCoefficient *
				(implicitTerm(responses[member], h, spring.m_stiffness, spring.m_damping, speed, error) +
					implicitTerm(responses[member], h, spring.m_limitStiffness, spring.m_damping, 0, limitError));
		CHECK(near(tree.getState().m_jointVelocity[0], initial.m_jointVelocity[0] + impulse[0] / 2));
		CHECK(near(tree.getState().m_jointVelocity[1], initial.m_jointVelocity[1] - impulse[0] / 2));
		CHECK(near(tree.getState().m_jointVelocity[2], initial.m_jointVelocity[2] + impulse[1] / 4));
		CHECK(near(tree.getLinkState(2)->m_linearVelocity.x(), initial.m_jointVelocity[0] + initial.m_jointVelocity[1]));
	}
	std::cout << "fixed_tendon_branched=ok independent_zero_measure_and_effort=ok upper_lower=ok\n";
	return true;
}

bool spatialTendon()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = sliders(false);
	links[1].m_parentPose.setOrigin(btVector3(1, 0, 0));
	links[2].m_parentPose.setOrigin(btVector3(3, 0, 0));
	links[3].m_parentPose.setOrigin(btVector3(5, 0, 0));
	btPhysXArticulation tree;
	CHECK(tree.initialize(62, true, links).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointVelocity[0] = btScalar(0.7);
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationCouplings definition;
	definition.m_spatialTendons.push_back(spatialBranch());
	CHECK(tree.setCouplings(definition).isOk());
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 2;
	input.m_velocityIterations = 0;
	btPhysXArticulationTgs tgs;
	const btScalar h = btScalar(0.04);
	CHECK(tgs.begin(tree, 2 * h, input).isOk());
	btScalar x[] = {1, 3, 5};
	btScalar v[] = {btScalar(0.7), 0, 0};
	const btPhysXArticulationSpatialTendon& tendon = definition.m_spatialTendons[0];
	for (int step = 0; step < 2; ++step)
	{
		for (int leaf = 1; leaf < 3; ++leaf)
		{
			const btPhysXArticulationAttachment& point = tendon.m_attachments[leaf + 1];
			const btScalar length = btScalar(0.1) + x[0] * btScalar(0.5) + (x[leaf] - x[0]) * point.m_coefficient;
			const btScalar limit = leaf == 1 ? point.m_length.m_upper : point.m_length.m_lower;
			const btScalar response = btScalar(1) / (leaf + 2);
			const btScalar impulse = implicitTerm(response, h, 12, 1, -v[leaf], point.m_length.m_restLength - length) +
				implicitTerm(response, h, 30, 1, 0, limit - length);
			v[leaf] -= impulse * response;
		}
		for (int i = 0; i < 3; ++i) x[i] += h * v[i];
		CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
		for (int i = 0; i < 3; ++i) CHECK(near(tgs.getWorkingState().m_jointVelocity[i], v[i]));
	}
	CHECK(tgs.finish().isOk());
	CHECK(near(tree.getLinkState(1)->m_comWorld.getOrigin().x(), x[0]));

	// A coincident parent and leaf keep a finite spring with a zero leaf row.
	definition.m_spatialTendons[0].m_attachments[2].m_link = 1;
	CHECK(tree.setState(initial).isOk() && tree.setCouplings(definition).isOk());
	CHECK(tgs.step(tree, 2 * h, input).isOk());
	CHECK(near(tree.getState().m_jointVelocity[0], initial.m_jointVelocity[0]));
	std::cout << "spatial_branch_lengths=ok intermediate_load=0 moving_geometry=ok coincident_leaf=ok\n";
	return true;
}

bool validationArchive()
{
	btPhysXArticulation tree, restored;
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.initialize(63, false, sliders(true)).isOk());
	btPhysXArticulationCouplings definition;
	definition.m_mimicJoints.push_back(mimicJoint());
	definition.m_fixedTendons.push_back(fixedBranch());
	definition.m_spatialTendons.push_back(spatialBranch());
	definition.m_spatialTendons[0].m_attachments[1].m_offsetFrame = BT_CONSTRAINT_COM_FRAME;
	definition.m_spatialTendons[0].m_attachments[1].m_offset.setValue(btScalar(0.3), btScalar(0.4), btScalar(0.1));
	btAlignedObjectArray<unsigned char> bytes, roundTrip;
	CHECK(tree.setCouplings(definition).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(!restored.usesNativeJointDefaults() && restored.getJointParameters(1) == 0);
	CHECK(restored.getCouplings().m_mimicJoints.size() == 1);
	btPhysXArticulationJointParameters parameters;
	parameters.m_frictionCoefficient = 0;
	parameters.m_axes[BT_CONSTRAINT_X].m_maxVelocity = 13;
	CHECK(tree.setJointParameters(1, parameters).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART4", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(restored.writeBinary(roundTrip).isOk() && bytes.size() == roundTrip.size());
	CHECK(std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size() - 1).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	CHECK(restored.getJointParameters(1)->m_axes[BT_CONSTRAINT_X].m_maxVelocity == 13);
	CHECK(restored.getCouplings().m_fixedTendons[0].m_joints.size() == 4);

	btPhysXArticulationCouplings invalid = definition;
	invalid.m_mimicJoints[0].m_b = invalid.m_mimicJoints[0].m_a;
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalid = definition;
	invalid.m_mimicJoints[0].m_ratio = 0;
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalid = definition;
	invalid.m_fixedTendons[0].m_joints[3].m_parent = 0;
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalid = definition;
	invalid.m_fixedTendons[0].m_joints[3].m_joint.m_axis = BT_CONSTRAINT_TWIST;
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalid = definition;
	invalid.m_spatialTendons[0].m_attachments[1].m_parent = -1;
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalid = definition;
	invalid.m_spatialTendons[0].m_attachments[3].m_length = btPhysXArticulationTendonLength();
	CHECK(tree.setCouplings(invalid).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(tree.writeBinary(roundTrip).isOk() && bytes.size() == roundTrip.size() &&
		std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	const uint64_t version = tree.getDefinitionVersion();
	btPhysXArticulationTgs tgs, other;
	const btPhysXArticulationTgsInput input;
	CHECK(tgs.begin(tree, btScalar(0.01), input).isOk() && tgs.startIteration().isOk());
	CHECK(tree.setCouplings(definition).isOk() && tree.getDefinitionVersion() == version);
	CHECK(tgs.endIteration().m_code == BT_CONSTRAINT_STALE_FRAME);
	for (int i = 0; i < 30; ++i)
		CHECK(tgs.step(tree, btScalar(0.01), input).isOk() && other.step(restored, btScalar(0.01), input).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && restored.writeBinary(roundTrip).isOk());
	CHECK(bytes.size() == roundTrip.size() && std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	CHECK(tree.setCouplings(btPhysXArticulationCouplings()).isOk() && tree.getCouplings().empty());
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART3", 8) == 0);

	tree.setUseNativeJointDefaults(true);
	CHECK(tree.setCouplings(definition).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART5", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk() && restored.usesNativeJointDefaults());
	CHECK(restored.getJointParameters(1)->m_axes[BT_CONSTRAINT_X].m_maxVelocity == 13);
	CHECK(near(restored.getJointParameters(2)->m_frictionCoefficient, btScalar(.05)));
	CHECK(restored.getCouplings().m_mimicJoints.size() == 1);
	CHECK(restored.getCouplings().m_fixedTendons[0].m_joints.size() == 4);
	CHECK(restored.getCouplings().m_spatialTendons[0].m_attachments.size() == 4);
	for (int i = 0; i < 30; ++i)
		CHECK(tgs.step(tree, btScalar(0.01), input).isOk() && other.step(restored, btScalar(0.01), input).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && restored.writeBinary(roundTrip).isOk());
	CHECK(bytes.size() == roundTrip.size() && std::memcmp(&bytes[0], &roundTrip[0], bytes.size()) == 0);
	std::cout << "archive_v4_v5=ok continuation_each=30 atomic_validation=ok stale_frame=ok\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*test)(); } cases[] = {
		{"mimic", mimic}, {"fixed_tendon", fixedTendon}, {"spatial_tendon", spatialTendon}, {"validation_archive", validationArchive}
	};
	if (argc == 2)
		for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
			if (std::strcmp(argv[1], cases[i].name) == 0) return cases[i].test() ? 0 : 1;
	return 2;
}
