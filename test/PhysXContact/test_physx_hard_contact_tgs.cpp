#include "contact_test_fixture.h"
#include <cstring>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
using ContactTestFixture::rigidContact;
const btScalar kDt = btScalar(1.) / 60;
bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }

bool endpoints()
{
	btPhysXContactPairInput input = rigidContact();
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState bodies[2];
	bodies[0].m_inverseMass = btScalar(.5);
	bodies[0].m_linearVelocity.setY(-3);
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(impulses.size() == 1 && near(impulses[0].m_impulse, 6) && near(bodies[0].m_linearVelocity.y(), 0));

	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	bodies[0].m_linearVelocity.setY(-3);
	bodies[1].m_inverseMass = btScalar(.25);
	bodies[1].m_linearVelocity.setY(1);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(near(impulses[0].m_impulse, btScalar(16.) / 3));
	CHECK(near(bodies[0].m_linearVelocity.y(), btScalar(-1.) / 3) && near(bodies[1].m_linearVelocity.y(), btScalar(-1.) / 3));

	const btPhysXTgsRigidBodyState fresh;
	bodies[0] = bodies[1] = fresh;
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	bodies[0].m_inverseMass = btScalar(.5);
	bodies[0].m_linearVelocity.setY(-3);
	bodies[1].m_linearVelocity.setY(1);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(near(impulses[0].m_impulse, 8) && near(bodies[0].m_linearVelocity.y(), 1));
	CHECK(bodies[1].m_pose == fresh.m_pose && bodies[1].m_linearVelocity.y() == 1);
	std::cout << "dynamic_static_impulse=6 dynamic_dynamic_impulse=16/3 dynamic_kinematic_impulse=8\n";
	return true;
}

bool prediction()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_points[0].m_separation = btScalar(.01);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState bodies[2];
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	bodies[0].m_linearVelocity.setY(btScalar(-.3));
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(near(impulses[0].m_impulse, 0) && near(bodies[0].m_pose.getOrigin().y(), -btScalar(.3) * kDt));
	bodies[0] = btPhysXTgsRigidBodyState();
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(near(impulses[0].m_impulse, 2) && near(bodies[0].m_pose.getOrigin().y(), btScalar(-.01)));

	input.m_points[0].m_separation = btScalar(-.08);
	input.m_endpoints[0].m_maxDepenetrationVelocity = btScalar(.2);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	bodies[0] = btPhysXTgsRigidBodyState();
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(near(bodies[0].m_pose.getOrigin().y(), btScalar(.2) * kDt));
	CHECK(near(bodies[0].m_linearVelocity.y(), 0) && near(impulses[0].m_impulse, 0));
	std::cout << "non_closing_impulse=0 closing_impulse=2 integrated_depenetration=.2*dt velocity_phase_impulse=0\n";
	return true;
}

bool limits()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_endpoints[0].m_maxContactImpulse = btScalar(.25);
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = 0;
	btPhysXContactPoint point;
	point.m_hasMaxImpulse = true;
	point.m_maxImpulse = 1;
	input.m_points.push_back(point);
	point.m_hasMaxImpulse = false;
	input.m_points.push_back(point);
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXTgsRigidBodyState bodies[2];
	bodies[0].m_linearVelocity.setY(-3);
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	CHECK(btStepPhysXHardContact(frame, kDt, 1, 0, bodies, impulses).isOk());
	CHECK(impulses.size() == 2 && impulses[0].m_sourceIndex == 1 && impulses[1].m_sourceIndex == 2);
	CHECK(near(impulses[0].m_impulse, 1) && near(impulses[1].m_impulse, btScalar(.25)));
	CHECK(near(bodies[0].m_linearVelocity.y(), btScalar(-1.75)));

	const btPhysXTgsRigidBodyState before = bodies[0];
	input.m_points[1].m_material.m_restitution = -15;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	const btConstraintStatus status = btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses);
	CHECK(status.m_code == BT_CONSTRAINT_UNSUPPORTED && status.m_index == 1);
	CHECK(bodies[0].m_linearVelocity == before.m_linearVelocity && bodies[0].m_pose == before.m_pose);
	CHECK(impulses.size() == 2 && near(impulses[0].m_impulse, 1));
	input.m_points.resize(0);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 4, 1, bodies, impulses).isOk());
	CHECK(!impulses.size() && near(bodies[0].m_pose.getOrigin().y(), before.m_pose.getOrigin().y() + kDt * before.m_linearVelocity.y()));
	return true;
}

bool staged()
{
	btPhysXContactPairInput first = rigidContact(), second = rigidContact();
	first.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	first.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	second.m_endpoints[0] = first.m_endpoints[1];
	btPhysXContactFrame frameA, frameB;
	CHECK(btBuildPhysXContactFrame(first, frameA).isOk() && btBuildPhysXContactFrame(second, frameB).isOk());
	btPhysXTgsRigidBody a, b, ground;
	const btPhysXTgsRigidBodyState initial;
	CHECK(a.initialize(first.m_step, first.m_endpoints[0], initial).isOk());
	CHECK(b.initialize(first.m_step, first.m_endpoints[1], initial).isOk());
	CHECK(ground.initialize(second.m_step, second.m_endpoints[1], initial).isOk());
	btPhysXHardContactTgs ab, bg;
	CHECK(ab.prepare(frameA, a, b, kDt, 1, 1).isOk() && bg.prepare(frameB, b, ground, kDt, 1, 1).isOk());
	CHECK(a.setVelocities(btVector3(0, -4, 0), btVector3(0, 0, 0)).isOk());
	CHECK(ab.solveIteration(a, b).isOk() && near(b.getState().m_linearVelocity.y(), -2));
	CHECK(bg.solveIteration(b, ground).isOk() && near(b.getState().m_linearVelocity.y(), 0));
	CHECK(a.advance(kDt).isOk() && b.advance(kDt).isOk() && ground.advance(kDt).isOk());
	CHECK(ab.solveIteration(a, b).isOk() && bg.solveIteration(b, ground).isOk());
	CHECK(near(a.getState().m_linearVelocity.y(), -1) && near(b.getState().m_linearVelocity.y(), 0));
	CHECK(near(ab.getImpulses()[0].m_impulse, 3) && near(bg.getImpulses()[0].m_impulse, 3));
	CHECK(ab.solveIteration(a, b).m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(ab.prepare(frameA, a, b, kDt, 1, 1).isOk());
	CHECK(b.initialize(first.m_step, first.m_endpoints[1], initial).isOk());
	CHECK(ab.solveIteration(a, b).m_code == BT_CONSTRAINT_STALE_FRAME);
	std::cout << "shared_middle_body=1 staged_export_impulses=3,3 stale_reprepare_checked=1\n";
	return true;
}

bool patchLayout()
{
	btPhysXContactPairInput input = rigidContact();
	btPhysXContactPoint side = input.m_points[0], last = input.m_points[0];
	side.m_normal.setValue(1, 0, 0);
	last.m_normal = btVector3(btScalar(.01), 1, 0).normalized();
	input.m_points.push_back(side);
	input.m_points.push_back(last);
	btPhysXContactFrame frame;
	btPhysXTgsRigidBodyState bodies[2];
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 1, 1, bodies, impulses).isOk());
	CHECK(impulses.size() == 3 && impulses[0].m_sourceIndex == 2 && impulses[1].m_sourceIndex == 0 &&
		impulses[2].m_sourceIndex == 1);
	CHECK(impulses[0].m_patchIndex == 0 && impulses[1].m_patchIndex == 0 && impulses[2].m_patchIndex == 1);

	input.m_points.resize(0);
	for (int i = 0; i <= BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES; ++i)
	{
		btPhysXContactPoint point;
		point.m_material.m_restitution = btScalar(i) / 64;
		input.m_points.push_back(point);
	}
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 1, 1, bodies, impulses).isOk());
	CHECK(impulses.size() == BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES);
	input.m_points.resize(0);
	input.m_points.resize(BT_PHYSX_CONTACT_MAX_POINTS, btPhysXContactPoint());
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXHardContact(frame, kDt, 1, 1, bodies, impulses).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(impulses.size() == BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES);
	std::cout << "correlated_source_order=2,0,1 patch_capacity=32 checked_overfull_normal_block=1\n";
	return true;
}

bool compliantModes()
{
	btPhysXContactShapeMaterial force, acceleration, hard;
	force.m_values.m_restitution = -1024;
	force.m_values.m_damping = 8;
	hard.m_values.m_restitution = btScalar(.6);
	hard.m_values.m_damping = 16;
	acceleration.m_values.m_restitution = -640;
	acceleration.m_values.m_damping = 24;
	acceleration.m_values.m_flags = BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	btPhysXContactMaterial materials[2];
	CHECK(btCombinePhysXContactMaterials(hard, force, materials[0]).isOk());
	CHECK(btCombinePhysXContactMaterials(force, acceleration, materials[1]).isOk());
	CHECK(materials[0].getSpringMode() == BT_CONSTRAINT_FORCE_SPRING && materials[0].m_restitution == -1024 && materials[0].m_damping == 16);
	CHECK(materials[1].getSpringMode() == BT_CONSTRAINT_ACCELERATION_SPRING && materials[1].m_restitution == -640 && materials[1].m_damping == 24);

	btPhysXContactPairInput input = rigidContact();
	input.m_endpoints[0].m_maxDepenetrationVelocity = 0;
	input.m_endpoints[0].m_inverseMassScale = btScalar(.75);
	input.m_points[0].m_separation = btScalar(-.04);
	btScalar outSpeed[2][2];
	btPhysXContactFrame frame;
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	for (int mode = 0; mode < 2; ++mode)
	{
		input.m_points[0].m_material = materials[mode];
		CHECK(btBuildPhysXContactFrame(input, frame).isOk());
		for (int body = 0; body < 2; ++body)
		{
			btPhysXTgsRigidBodyState bodies[2];
			bodies[0].m_inverseMass = body == 0 ? btScalar(1) : btScalar(.25);
			bodies[0].m_linearVelocity.setY(-1);
			const btScalar response = bodies[0].m_inverseMass * input.m_endpoints[0].m_inverseMassScale;
			const btScalar stiffness = -materials[mode].m_restitution;
			const btScalar velocityFactor = materials[mode].m_damping + kDt * stiffness;
			const btScalar contactMass = mode == 0 ? btScalar(1) : btScalar(1) / response;
			const btScalar impulse = kDt * contactMass * (stiffness * btScalar(.04) + velocityFactor) /
				(btScalar(1) + kDt * velocityFactor * contactMass * response);
			outSpeed[mode][body] = -1 + response * impulse;
			CHECK(btStepPhysXNormalContact(frame, kDt, 1, 0, bodies, impulses).isOk());
			CHECK(impulses.size() == 1 && near(impulses[0].m_impulse, impulse));
			CHECK(near(bodies[0].m_linearVelocity.y(), outSpeed[mode][body]));
			CHECK(near(bodies[0].m_pose.getOrigin().y(), kDt * outSpeed[mode][body]));
		}
	}
	CHECK(outSpeed[0][0] > outSpeed[0][1] + btScalar(.2));
	CHECK(near(outSpeed[1][0], outSpeed[1][1]));
	std::cout << "force_light=" << outSpeed[0][0] << " force_heavy=" << outSpeed[0][1]
		<< " acceleration_light=" << outSpeed[1][0] << " acceleration_heavy=" << outSpeed[1][1]
		<< " pair_material_combination_and_zero_depenetration_cap_checked=1\n";
	return true;
}

bool compliantDamping()
{
	const btScalar dt = btScalar(1) / 64;
	const btScalar gap = btScalar(1) / 64;
	const btScalar stiffness = 1024, damping = 16;
	btPhysXContactPairInput input = rigidContact();
	input.m_endpoints[0].m_contactOffset = btScalar(.05);
	input.m_endpoints[0].m_restOffset = gap;
	btPhysXContactPoint& point = input.m_points[0];
	point.m_separation = gap + gap;
	point.m_material.m_restitution = -stiffness;
	point.m_material.m_damping = damping;
	point.m_targetVelocity.setY(btScalar(.75));
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	const btScalar speeds[] = {btScalar(-.5), -1, btScalar(-1.5)};
	for (int i = 0; i < 3; ++i)
	{
		btPhysXTgsRigidBodyState bodies[2];
		bodies[0].m_linearVelocity.setY(speeds[i]);
		const btScalar enabledDamping = i == 2 ? damping : btScalar(0);
		const btScalar a = dt * (enabledDamping + dt * stiffness);
		const btScalar expected = (-dt * stiffness * gap + a * (btScalar(.75) - speeds[i])) / (1 + a);
		CHECK(expected > 0 && btStepPhysXNormalContact(frame, dt, 1, 0, bodies, impulses).isOk());
		CHECK(impulses.size() == 1 && near(impulses[0].m_impulse, expected));
		CHECK(near(bodies[0].m_linearVelocity.y(), speeds[i] + expected));
		std::cout << "separated_speed=" << speeds[i] << " damping=" << enabledDamping << " impulse=" << impulses[0].m_impulse << '\n';
	}
	return true;
}

bool compliantSubsteps()
{
	btPhysXContactPairInput input = rigidContact();
	btPhysXContactPoint& point = input.m_points[0];
	point.m_material.m_restitution = -1024;
	point.m_material.m_damping = 16;
	point.m_separation = btScalar(-.04);
	point.m_hasMaxImpulse = true;
	point.m_maxImpulse = 10;
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	const int positions = 4, velocities = 3;
	const btScalar h = kDt / btScalar(positions);
	const btScalar stiffness = -point.m_material.m_restitution;
	const btScalar a = h * (point.m_material.m_damping + h * stiffness);
	btPhysXTgsRigidBodyState bodies[2];
	bodies[0].m_linearVelocity.setY(-2);
	btPhysXTgsRigidBody work[2];
	for (int i = 0; i < 2; ++i)
		CHECK(work[i].initialize(input.m_step, input.m_endpoints[i], bodies[i]).isOk());
	btPhysXHardContactTgs solver;
	CHECK(solver.prepareNormal(frame, work[0], work[1], kDt, positions, velocities).isOk());
	btScalar displacement = 0, speed = -2, impulse = 0;
	for (int i = 0; i < positions + velocities; ++i)
	{
		const btScalar separation = point.m_separation + displacement;
		const btScalar error = i < positions ? separation : btMax(btScalar(0), separation);
		const btScalar change = (-h * stiffness * error - a * speed) / (1 + a);
		const btScalar next = btClamped(impulse + change, btScalar(0), point.m_maxImpulse);
		speed += next - impulse;
		impulse = next;
		CHECK(solver.solveIteration(work[0], work[1]).isOk());
		if (i < positions)
		{
			displacement += speed * h;
			CHECK(work[0].advance(h).isOk() && work[1].advance(h).isOk());
		}
		CHECK(near(work[0].getState().m_linearVelocity.y(), speed));
		CHECK(near(work[0].getState().m_pose.getOrigin().y(), displacement));
		CHECK(near(solver.getImpulses()[0].m_impulse, impulse));
	}
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	CHECK(btStepPhysXNormalContact(frame, kDt, positions, velocities, bodies, impulses).isOk());
	CHECK(near(bodies[0].m_pose.getOrigin().y(), displacement) && near(bodies[0].m_linearVelocity.y(), speed));
	CHECK(near(impulses[0].m_impulse, impulse));
	point.m_maxImpulse = btScalar(.3);
	bodies[0] = btPhysXTgsRigidBodyState();
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	CHECK(btStepPhysXNormalContact(frame, kDt, positions, velocities, bodies, impulses).isOk());
	CHECK(near(impulses[0].m_impulse, point.m_maxImpulse) && near(bodies[0].m_linearVelocity.y(), btScalar(-1.7)));

	const btPhysXTgsRigidBodyState before = bodies[0];
	point.m_material.m_restitution = -std::numeric_limits<btScalar>::max() / btScalar(4);
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	const btConstraintStatus overflow = btStepPhysXNormalContact(frame, 8, 1, 0, bodies, impulses);
	CHECK(overflow.m_code == BT_CONSTRAINT_INVALID_PARAMETER && overflow.m_index == 0);
	CHECK(bodies[0].m_pose == before.m_pose && bodies[0].m_linearVelocity == before.m_linearVelocity && near(impulses[0].m_impulse, point.m_maxImpulse));
	std::cout << "position_substeps=" << positions << " velocity_iterations=" << velocities << " uncapped_impulse=" << impulse
		<< " impulse_cap=" << point.m_maxImpulse
		<< " displacement=" << displacement << " overflow_writeback_atomic=1\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"endpoints", endpoints}, {"prediction", prediction}, {"limits", limits}, {"staged", staged}, {"patch_layout", patchLayout},
		{"compliant_modes", compliantModes}, {"compliant_damping", compliantDamping}, {"compliant_substeps", compliantSubsteps}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0) return test.run() ? 0 : 1;
	return 2;
}
