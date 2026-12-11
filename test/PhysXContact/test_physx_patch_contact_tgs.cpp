#include "contact_test_fixture.h"
#include <cstring>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kDt = btScalar(1) / 64;
bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }
bool near(const btVector3& a, const btVector3& b) { return (a - b).length() < btScalar(2e-5); }

btPhysXContactPairInput patchInput()
{
	btPhysXContactPairInput input = ContactTestFixture::rigidContact();
	input.m_points[0].m_material.m_flags = 0;
	input.m_points[0].m_material.m_staticFriction = btScalar(.6);
	input.m_points[0].m_material.m_dynamicFriction = btScalar(.4);
	return input;
}

bool step(const btPhysXContactPairInput& input, btPhysXTgsRigidBodyState (&bodies)[2], btPhysXPatchContactResult& out,
	btPhysXContactPatchCache* cache = 0)
{
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	const btConstraintStatus status = btStepPhysXPatchContact(frame, kDt, 4, 4, bodies, out, cache);
	if (!status.isOk()) std::cerr << status.m_message << " index=" << status.m_index << '\n';
	CHECK(status.isOk());
	return true;
}

bool coulomb()
{
	btPhysXContactPairInput input = patchInput();
	btPhysXTgsRigidBodyState body[2];
	btPhysXPatchContactResult out;
	body[0].m_linearVelocity.setValue(btScalar(.12), -2, btScalar(.16));
	CHECK(step(input, body, out));
	CHECK(out.m_patches.size() == 1 && out.m_patches[0].m_anchorCount == 1 && !out.m_patches[0].m_broken);
	btScalar speed = btScalar(.2);
	btScalar displacement = 0;
	for (int i = 0; i < 8; ++i)
	{
		speed -= btScalar(.8) * (speed + btScalar(.8) * displacement);
		if (i < 4) displacement += speed;
	}
	const btVector3 direction(btScalar(.6), 0, btScalar(.8));
	CHECK(near(body[0].m_linearVelocity, direction * speed));
	CHECK(near(body[0].m_pose.getOrigin(), direction * (displacement * kDt / 4)));
	CHECK(out.m_frictionImpulses.size() == 1 && near(out.m_frictionImpulses[0].getWorldImpulse(), direction * (speed - btScalar(.2))));

	body[0] = btPhysXTgsRigidBodyState();
	body[0].m_linearVelocity.setValue(3, -2, 4);
	CHECK(step(input, body, out));
	CHECK(out.m_patches[0].m_broken && near(out.m_normalImpulses[0].m_impulse, 2));
	CHECK(near(out.m_frictionImpulses[0].getWorldImpulse(), direction * btScalar(-.8)));
	CHECK(near(body[0].m_linearVelocity, direction * btScalar(4.2)));

	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	body[0] = btPhysXTgsRigidBodyState();
	body[0].m_linearVelocity.setValue(3, -2, 4);
	CHECK(step(input, body, out) && !out.m_frictionImpulses.size());
	CHECK(near(body[0].m_linearVelocity, btVector3(3, 0, 4)));
	std::cout << "stick_matches_recurrence=1 slip_limit=0.8 disabled_tangent_rows=0\n";
	return true;
}

bool anchorLayout()
{
	btPhysXContactPairInput input = patchInput();
	btPhysXContactPoint point = input.m_points[0];
	const btScalar limit = btScalar(1) / 64;
	input.m_parameters.m_frictionOffsetThreshold = limit;
	input.m_points[0].m_separation = limit;
	btPhysXTgsRigidBodyState body[2];
	btPhysXPatchContactResult out;
	body[0].m_inverseInertia.setZero();
	body[0].m_linearVelocity.setValue(5, -2, 0);
	CHECK(step(input, body, out) && out.m_normalImpulses[0].m_impulse > 0 && !out.m_frictionImpulses.size());

	input.m_points[0] = point;
	input.m_points[0].m_position.setX(btScalar(-.02));
	point.m_position.setX(btScalar(.02));
	input.m_points.push_back(point);
	point.m_position.setX(btScalar(.2));
	input.m_points.push_back(point);
	body[0].m_pose.setIdentity();
	body[0].m_linearVelocity.setValue(5, -2, 0);
	CHECK(step(input, body, out) && out.m_frictionImpulses.size() == 2);
	CHECK(out.m_frictionImpulses[0].m_sourceIndex == 0 && out.m_frictionImpulses[1].m_sourceIndex == 2);
	CHECK(near(out.m_frictionImpulses[0].getWorldImpulse().x(), btScalar(-.4)) &&
		near(out.m_frictionImpulses[1].getWorldImpulse().x(), btScalar(-.4)));

	btPhysXContactPatchCache cache;
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btAlignedObjectArray<btPhysXContactPatchState> seeds = out.m_patches;
	seeds[0].m_localAnchors[0][1].setX(btScalar(-.01));
	seeds[0].m_localAnchors[1][1].setX(btScalar(-.01));
	seeds[0].m_broken = false;
	CHECK(cache.commit(frame, seeds).isOk());
	++input.m_step;
	body[0].m_pose.setIdentity();
	body[0].m_linearVelocity.setValue(0, -2, 0);
	CHECK(step(input, body, out, &cache) && near(out.m_patches[0].m_localAnchors[0][1].x(), btScalar(.2)));
	std::cout << "separated_threshold_strict=1 farthest_anchor_source_index=2 anchor_cap=0.4 clustered_patch_rebuilt=1\n";
	return true;
}

bool cacheLifecycle()
{
	btPhysXContactPairInput input = patchInput();
	btPhysXTgsRigidBodyState body[2];
	btPhysXContactPatchCache cache;
	btPhysXPatchContactResult out;
	body[0].m_linearVelocity.setY(-2);
	CHECK(step(input, body, out, &cache));
	++input.m_step;
	body[0].m_pose.getOrigin().setX(btScalar(.006));
	body[0].m_linearVelocity.setValue(0, -2, 0);
	const btPhysXTgsRigidBodyState before = body[0];
	CHECK(step(input, body, out, &cache));
	CHECK(body[0].m_linearVelocity.x() < btScalar(-.001));
	CHECK(near(out.m_patches[0].m_localAnchors[0][0].x(), 0));
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	const btVector3 impulse = out.m_frictionImpulses[0].getWorldImpulse();
	const btTransform pose = body[0].m_pose;
	CHECK(btStepPhysXPatchContact(frame, kDt, 4, 4, body, out, &cache).m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(body[0].m_pose == pose && near(out.m_frictionImpulses[0].getWorldImpulse(), impulse));

	++input.m_step;
	input.m_endpoints[0].m_shape.m_revision++;
	body[0] = before;
	body[0].m_pose.getOrigin().setX(btScalar(.01));
	CHECK(step(input, body, out, &cache));
	CHECK(near(body[0].m_linearVelocity.x(), 0) && near(out.m_patches[0].m_localAnchors[0][0].x(), btScalar(-.01)));
	++input.m_step;
	input.m_hasTargetVelocity = true;
	body[0] = before;
	CHECK(step(input, body, out, &cache) && near(body[0].m_linearVelocity.x(), 0));
	++input.m_step;
	input.m_hasTargetVelocity = false;
	body[0] = before;
	body[0].m_linearVelocity.setX(5);
	CHECK(step(input, body, out, &cache) && out.m_patches[0].m_broken);
	++input.m_step;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk() && !cache.previousPatches(frame));
	std::cout << "history_drift_correction=" << impulse.x() << " stale_writeback_atomic=1 revision_target_slip_cold=1\n";
	return true;
}

bool targetVelocity()
{
	btPhysXContactPairInput input = patchInput();
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_points[0].m_material.m_staticFriction = 2;
	input.m_points[0].m_targetVelocity.setX(1);
	btPhysXContactPatchCache cache;
	btPhysXTgsRigidBodyState body[2];
	body[0].m_linearVelocity.setY(-2);
	body[1].m_linearVelocity.setX(btScalar(.5));
	btPhysXPatchContactResult out;
	CHECK(step(input, body, out, &cache));
	const btScalar expected = btScalar(1.5) * (1 - btPow(btScalar(.2), 8));
	CHECK(near(body[0].m_linearVelocity.x(), expected) && near(body[1].m_linearVelocity.x(), btScalar(.5)));
	CHECK(near(out.m_frictionImpulses[0].getWorldImpulse().x(), expected));
	++input.m_step;
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk() && !cache.previousPatches(frame));
	input.m_points[0].m_targetVelocity.setZero();
	CHECK(btBuildPhysXContactFrame(input, frame).isOk() && cache.previousPatches(frame));
	std::cout << "kinematic_tangent_velocity=0.5 authored_target=1 target_skips_import_fresh_anchors_retained=1\n";
	return true;
}

bool torsionalRadius()
{
	btPhysXContactPairInput input = patchInput();
	btPhysXTgsRigidBodyState body[2];
	btPhysXTgsRigidBodyState incoming;
	incoming.m_linearVelocity.setY(-2);
	incoming.m_angularVelocity.setY(4);
	body[0] = incoming;
	btPhysXPatchContactResult out;
	CHECK(step(input, body, out) && !out.m_torsionalImpulses.size() && near(body[0].m_angularVelocity.y(), 4));

	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.1);
	input.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	body[0] = incoming;
	CHECK(step(input, body, out) && out.m_torsionalImpulses.size() == 1);
	const btPhysXContactTorsionalImpulse minimum = out.m_torsionalImpulses[0];
	CHECK(near(minimum.m_effectiveRadius, btScalar(.2)) && minimum.m_patchIndex == 0);
	CHECK(near(minimum.getWorldAngularImpulse(), btVector3(0, btScalar(-.16), 0)));
	CHECK(near(body[0].m_linearVelocity, btVector3(0, 0, 0)) && near(body[0].m_angularVelocity.y(), btScalar(3.84)));
	CHECK(near(out.m_normalImpulses[0].m_impulse, 2) && near(out.m_frictionImpulses[0].getWorldImpulse().length(), 0));

	input.m_endpoints[0].m_torsionalPatchRadius = btScalar(.5);
	input.m_endpoints[1].m_torsionalPatchRadius = btScalar(.25);
	input.m_endpoints[1].m_minTorsionalPatchRadius = 0;
	input.m_endpoints[0].m_contactOffset = btScalar(.08);
	input.m_endpoints[0].m_restOffset = btScalar(1) / 32;
	const btPhysXContactPoint point = input.m_points[0];
	input.m_points.push_back(point);
	input.m_points[1].m_separation = -btScalar(1) / 32;
	body[0] = incoming;
	CHECK(step(input, body, out) && out.m_torsionalImpulses.size() == 1 && out.m_normalImpulses.size() == 2);
	const btScalar radius = btSqrt(btScalar(1) / 32);
	CHECK(near(out.m_torsionalImpulses[0].m_effectiveRadius, radius));

	input.m_points[1].m_position.setX(btScalar(.12));
	body[0] = incoming;
	CHECK(step(input, body, out) && out.m_frictionImpulses.size() == 2 && !out.m_torsionalImpulses.size());
	input.m_points.resize(1);
	input.m_endpoints[0].m_restOffset = input.m_endpoints[0].m_minTorsionalPatchRadius = 0;
	input.m_points[0].m_separation = btScalar(.05);
	body[0] = incoming;
	CHECK(step(input, body, out) && !out.m_frictionImpulses.size() && !out.m_torsionalImpulses.size());
	input.m_points[0].m_separation = btScalar(.01);
	body[0] = incoming;
	CHECK(step(input, body, out) && out.m_torsionalImpulses.size() == 1);
	CHECK(!out.m_torsionalImpulses[0].m_effectiveRadius && !out.m_torsionalImpulses[0].m_impulse && out.m_patches[0].m_broken);

	input.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	body[0] = incoming;
	CHECK(step(input, body, out) && !out.m_frictionImpulses.size() && !out.m_torsionalImpulses.size());
	std::cout << "minimum_radius=" << minimum.m_effectiveRadius << " deepest_rest_adjusted_radius=" << radius
		<< " zero_radius_row_checked=1 zero_two_anchor_and_material_gating_checked=1\n";
	return true;
}

bool torsionalResponse()
{
	btPhysXContactPairInput input = patchInput();
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.5);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.8);
	btPhysXTgsRigidBodyState body[2];
	body[0].m_inverseInertia.setY(2);
	body[1].m_inverseInertia.setY(btScalar(1.5));
	body[0].m_linearVelocity.setY(-4);
	body[0].m_angularVelocity.setY(btScalar(.08));
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	btPhysXPatchContactResult out;
	CHECK(btStepPhysXPatchContact(frame, kDt, 1, 0, body, out).isOk());
	const btScalar impulse = -btScalar(.8) * btScalar(.08) / btScalar(2.2);
	CHECK(out.m_torsionalImpulses.size() == 1 && near(out.m_torsionalImpulses[0].m_impulse, impulse));
	CHECK(!out.m_patches[0].m_broken && near(out.m_normalImpulses[0].m_impulse, 2));
	CHECK(near(body[0].m_angularVelocity, btVector3(0, btScalar(.08) + impulse, 0)));
	CHECK(near(body[1].m_angularVelocity, btVector3(0, -btScalar(1.2) * impulse, 0)));
	CHECK(near(body[0].m_linearVelocity, btVector3(0, -2, 0)) && near(body[1].m_linearVelocity, btVector3(0, -2, 0)));

	input.m_endpoints[0].m_inverseInertiaScale = input.m_endpoints[1].m_inverseInertiaScale = 0;
	const btVector3 blockedSpin(0, -4, 0);
	body[0].m_pose.setIdentity();
	body[1].m_pose.setIdentity();
	body[0].m_linearVelocity.setY(-4);
	body[1].m_linearVelocity.setZero();
	body[0].m_angularVelocity = blockedSpin;
	body[1].m_angularVelocity.setZero();
	CHECK(step(input, body, out) && out.m_torsionalImpulses.size() == 1);
	CHECK(!out.m_torsionalImpulses[0].m_impulse && !out.m_patches[0].m_broken && near(body[0].m_angularVelocity, blockedSpin));
	std::cout << "sticking_angular_impulse=" << impulse << " anisotropic_pair_scales=1 zero_response=1\n";
	return true;
}

bool torsionalCache()
{
	btPhysXContactPairInput input = patchInput();
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	btPhysXContactPatchCache cache;
	btPhysXTgsRigidBodyState body[2];
	btPhysXTgsRigidBodyState incoming;
	incoming.m_linearVelocity.setY(-2);
	body[0] = incoming;
	btPhysXPatchContactResult out;
	CHECK(step(input, body, out, &cache) && out.m_torsionalImpulses.size() == 1 && !out.m_patches[0].m_broken);
	++input.m_step;
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk() && cache.previousPatches(frame));
	body[0] = incoming;
	body[0].m_angularVelocity.setY(-4);
	CHECK(step(input, body, out, &cache) && out.m_torsionalImpulses.size() == 1 && out.m_patches[0].m_broken);
	const btScalar impulse = out.m_torsionalImpulses[0].m_impulse;
	CHECK(near(impulse, btScalar(.16)) && near(out.m_frictionImpulses[0].getWorldImpulse().length(), 0));
	const btTransform pose = body[0].m_pose;
	CHECK(btStepPhysXPatchContact(frame, kDt, 4, 4, body, out, &cache).m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(body[0].m_pose == pose && near(out.m_torsionalImpulses[0].m_impulse, impulse));
	++input.m_step;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk() && !cache.previousPatches(frame));
	input.m_disableStrongFriction = true;
	input.m_points[0].m_targetVelocity.setX(btScalar(.1));
	body[0] = incoming;
	body[0].m_angularVelocity.setY(-4);
	CHECK(step(input, body, out, &cache) && near(out.m_torsionalImpulses[0].m_impulse, impulse));
	CHECK(near(body[0].m_linearVelocity.x(), btScalar(.1)) && out.m_patches[0].m_broken);
	std::cout << "sliding_angular_impulse=" << impulse << " twist_breaks_anchor_cache=1 stale_writeback_atomic=1 target_independent=1\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"coulomb", coulomb}, {"anchor_layout", anchorLayout}, {"cache_lifecycle", cacheLifecycle}, {"target_velocity", targetVelocity},
		{"torsional_radius", torsionalRadius}, {"torsional_response", torsionalResponse}, {"torsional_cache", torsionalCache}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0) return test.run() ? 0 : 1;
	return 2;
}
