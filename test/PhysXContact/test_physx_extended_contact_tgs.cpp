#include "extended_contact_fixture.h"
#include <cstring>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
using namespace ExtendedContactFixture;
const btScalar kDt = btScalar(1) / 64;
const btVector3 kZero(0, 0, 0);

bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }

bool crossTreeResponse()
{
	btPhysXArticulation first, second;
	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	CHECK(floating(second, 2, 1, kZero, btVector3(1, 0, 0), kZero, 4));
	btPhysXArticulationTgsInput treeInput;
	const Link links[] = {Link(first, 1, treeInput), Link(second, 0, treeInput)};
	btPhysXContactPairInput input = ContactTestFixture::rigidContact();
	bindLink(input.m_endpoints[0], links[0]);
	bindLink(input.m_endpoints[1], links[1]);
	input.m_points[0].m_normal.setValue(1, 0, 0);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState states[2];
	btPhysXPatchContactResult result;
	CHECK(step(frame, kDt, 1, 1, links, states, result).isOk());
	const btScalar response = btScalar(.75), cfm = btScalar(.0125);
	const btScalar positionImpulse = 4 / (response + cfm);
	const btScalar total = positionImpulse + (4 - response * positionImpulse) / (response + cfm);
	CHECK(result.m_normalImpulses.size() == 1 && near(result.m_normalImpulses[0].m_impulse, total));
	CHECK(near(first.getState().m_jointPosition[0], kDt * (-3 + positionImpulse * btScalar(.5))));
	CHECK(near(first.getState().m_jointVelocity[0], -3 + total * btScalar(.5)));
	CHECK(first.getState().m_rootLinearVelocity == kZero);
	CHECK(near(second.getState().m_rootLinearVelocity.x(), 1 - total * btScalar(.25)));
	std::cout << "extended_cross_tree_impulse=" << total << " max_link_cfm=" << cfm << " fixed_and_floating=1\n";
	return true;
}

bool sameTreeCommit()
{
	btPhysXArticulation tree;
	CHECK(floating(tree, 1, 3, kZero, kZero));
	btPhysXArticulationTgsInput treeInput;
	treeInput.m_linkCfmScales.resize(3, btScalar(0));
	const Link links[] = {Link(tree, 0, treeInput), Link(tree, 2, treeInput)};
	btPhysXContactPairInput input = ContactTestFixture::rigidContact();
	bindLink(input.m_endpoints[0], links[0]);
	bindLink(input.m_endpoints[1], links[1]);
	input.m_points[0].m_normal.setValue(-1, 0, 0);
	input.m_points[0].m_position.setX(btScalar(.45));
	input.m_points[0].m_separation = btScalar(-.05);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState states[2];
	btPhysXPatchContactResult result;
	CHECK(step(frame, kDt, 1, 1, links, states, result).isOk());
	const btScalar normal = btScalar(.8) * btScalar(.05) / (kDt * (btScalar(2) / 3));
	CHECK(result.m_normalImpulses.size() == 1 && near(result.m_normalImpulses[0].m_impulse, normal));
	CHECK(tree.getState().m_rootLinearVelocity.length2() < btScalar(1e-12));
	CHECK(tree.getState().m_rootAngularVelocity.length2() < btScalar(1e-12));
	CHECK(tree.getState().m_rootPose.getOrigin().length2() < btScalar(1e-12));
	std::cout << "extended_same_tree_impulse=" << normal << " combined_wrench_preserves_tree_momentum=1\n";
	return true;
}

bool patchLoadFloor()
{
	btPhysXArticulation tree;
	CHECK(floating(tree, 1, 1, kZero, btVector3(3, -4, 0), btVector3(0, 4, 0)));
	btPhysXArticulationTgsInput treeInput;
	const Link links[] = {Link(tree, 0, treeInput), Link()};
	btPhysXContactPairInput input = ContactTestFixture::rigidContact();
	bindLink(input.m_endpoints[0], links[0]);
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	btPhysXContactPoint& point = input.m_points[0];
	point.m_material.m_flags = 0;
	point.m_material.m_staticFriction = btScalar(.6);
	point.m_material.m_dynamicFriction = btScalar(.4);
	point.m_hasMaxImpulse = true;
	point.m_maxImpulse = btScalar(.05);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState states[2];
	btPhysXPatchContactResult result;
	CHECK(step(frame, kDt, 1, 1, links, states, result, true).isOk());
	CHECK(result.m_normalImpulses.size() == 1 && near(result.m_normalImpulses[0].m_impulse, point.m_maxImpulse));
	CHECK(result.m_frictionImpulses.size() == 1 && result.m_torsionalImpulses.size() == 1 && result.m_patches[0].m_broken);
	const btScalar loadFloor = btScalar(1) / btScalar(1.025);
	const btScalar slide = btScalar(.4) * loadFloor;
	const btScalar twist = slide * btScalar(.2);
	CHECK(near(result.m_frictionImpulses[0].getWorldImpulse().x(), -slide));
	CHECK(near(result.m_torsionalImpulses[0].m_impulse, -twist));
	CHECK(near(tree.getState().m_rootLinearVelocity.x(), 3 - slide));
	CHECK(near(tree.getState().m_rootAngularVelocity.y(), 4 - twist));
	std::cout << "extended_normal_cap=0.05 predicted_load_floor=" << loadFloor << " slide=" << slide << " twist=" << twist << '\n';
	return true;
}

bool kinematicAndLifecycle()
{
	btPhysXArticulation tree;
	CHECK(slider(tree, 1, btScalar(.5), 1, -2));
	btPhysXArticulationTgsInput treeInput;
	treeInput.m_positionIterations = treeInput.m_velocityIterations = 1;
	treeInput.m_linkCfmScales.resize(2, btScalar(0));
	const Link links[] = {Link(tree, 1, treeInput), Link()};
	btPhysXContactPairInput input = ContactTestFixture::rigidContact();
	bindLink(input.m_endpoints[0], links[0]);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_points[0].m_normal.setValue(1, 0, 0);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState initial;
	initial.m_linearVelocity.setX(1);
	btPhysXTgsRigidBody kinematic;
	CHECK(kinematic.initialize(input.m_step, input.m_endpoints[1], initial).isOk());
	btPhysXArticulationTgs tgs;
	CHECK(tgs.begin(tree, kDt, treeInput).isOk());
	btPhysXHardContactTgs solver;
	const btPhysXTgsContactBody a(tgs, 1), b(kinematic);
	CHECK(solver.prepareNormal(frame, a, b, kDt, 2, 1).m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(solver.prepareNormal(frame, a, b, kDt, 1, 1).isOk());
	CHECK(solver.solveIteration(0, &kinematic).m_code == BT_CONSTRAINT_STALE_FRAME);
	tgs.cancel();
	CHECK(tgs.begin(tree, kDt, treeInput).isOk() && tgs.startIteration().isOk());
	CHECK(solver.solveIteration(0, &kinematic).m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(tgs.getWorkingState().m_jointVelocity[0] == -2);
	tgs.cancel();
	btPhysXTgsRigidBodyState states[2];
	states[1] = initial;
	btPhysXPatchContactResult result;
	CHECK(step(frame, kDt, 1, 1, links, states, result).isOk());
	CHECK(near(result.m_normalImpulses[0].m_impulse, 3) && near(tree.getState().m_jointVelocity[0], 1));
	CHECK(near(tree.getState().m_jointPosition[0], kDt) && states[1].m_pose == initial.m_pose);
	std::cout << "extended_kinematic_impulse=3 step_version_and_timing_checked=1\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"cross_tree", crossTreeResponse}, {"same_tree", sameTreeCommit}, {"patch_load", patchLoadFloor},
		{"kinematic_lifecycle", kinematicAndLifecycle}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0) return test.run() ? 0 : 1;
	return 2;
}
