#include "native_contact_fixture.h"
#include "contact_test_fixture.h"
#include "extended_contact_fixture.h"
#include "foundation/PxFoundation.h"
#include "foundation/PxPhysicsVersion.h"
#include "extensions/PxDefaultAllocator.h"
#include "extensions/PxDefaultErrorCallback.h"
#include <cstring>
#include <iomanip>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kDt = btScalar(1.) / 60;
const int kPositionIterations = 4;
const int kVelocityIterations = 4;
const btScalar kContactScale = btScalar(.8);  // min(0.8, 2*sqrt(1/4)) in the native scalar path.

bool near(btScalar actual, btScalar expected, btScalar tolerance = btScalar(2e-5))
{
	if (btFabs(actual - expected) <= tolerance) return true;
	std::cerr << "actual=" << actual << " expected=" << expected << " tolerance=" << tolerance << '\n';
	return false;
}

using ContactTestFixture::rigidContact;

void enableFriction(btPhysXContactPoint& point)
{
	point.m_material.m_flags = 0;
	point.m_material.m_staticFriction = btScalar(.6);
	point.m_material.m_dynamicFriction = btScalar(.4);
}

bool run(NativeContactFixture& fixture, const btPhysXContactPairInput& input, const NativeContactBody (&bodies)[2],
	NativeContactResult& result, const char* label)
{
	btPhysXContactFrame frame;
	btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
	if (status.isOk()) status = fixture.solve(frame, bodies, kDt, kPositionIterations, kVelocityIterations, result);
	if (!status.isOk()) std::cerr << status.m_message << " index=" << status.m_index << '\n';
	CHECK(status.isOk());
	const NativeContactBody& a = result.m_bodies[0];
	const NativeContactBody& b = result.m_bodies[1];
	const btVector3& position = a.m_pose.getOrigin();
	const btQuaternion rotation = a.m_pose.getRotation();
	std::cout << std::setprecision(9) << "native_case=" << label << " step=" << input.m_step << " bytes=" << result.m_constraintBytes
		<< " patches=" << result.m_frictionPatchCount << " seeded=" << result.m_seededFrictionCache
		<< " posA=" << position.x() << ',' << position.y() << ',' << position.z()
		<< " quatA=" << rotation.x() << ',' << rotation.y() << ',' << rotation.z() << ',' << rotation.w()
		<< " vA=" << a.m_linearVelocity.x() << ',' << a.m_linearVelocity.y() << ',' << a.m_linearVelocity.z()
		<< " vB=" << b.m_linearVelocity.x() << ',' << b.m_linearVelocity.y() << ',' << b.m_linearVelocity.z()
		<< " wA=" << a.m_angularVelocity.x() << ',' << a.m_angularVelocity.y() << ',' << a.m_angularVelocity.z() << " normal_impulses=";
	for (int i = 0; i < result.m_normalImpulses.size(); ++i)
		std::cout << (i ? "," : "") << result.m_normalImpulses[i];
	std::cout << '\n';
	return true;
}

bool endpoints()
{
	btPhysXContactPairInput input = rigidContact();
	NativeContactBody bodies[2];
	bodies[0].m_inverseMass = btScalar(.5);
	bodies[0].m_linearVelocity.setY(-3);
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "dynamic_static"));
	CHECK(near(out.m_normalImpulses[0], 6) && near(out.m_bodies[0].m_linearVelocity.y(), 0));
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	bodies[1].m_inverseMass = btScalar(.25);
	bodies[1].m_linearVelocity.setY(1);
	CHECK(run(fixture, input, bodies, out, "dynamic_dynamic"));
	CHECK(near(out.m_normalImpulses[0], btScalar(16.) / 3));
	CHECK(near(out.m_bodies[0].m_linearVelocity.y(), btScalar(-1.) / 3) &&
		near(out.m_bodies[1].m_linearVelocity.y(), btScalar(-1.) / 3));
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	CHECK(run(fixture, input, bodies, out, "dynamic_kinematic"));
	CHECK(near(out.m_normalImpulses[0], 8) && near(out.m_bodies[0].m_linearVelocity.y(), 1));
	return true;
}

bool hardLimits()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_endpoints[0].m_maxContactImpulse = 1;
	input.m_endpoints[1].m_maxContactImpulse = btScalar(.75);
	NativeContactBody bodies[2];
	bodies[0].m_inverseMass = btScalar(.5);
	bodies[0].m_linearVelocity.setY(-3);
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "body_impulse_limit"));
	CHECK(near(out.m_normalImpulses[0], btScalar(.75)) && near(out.m_bodies[0].m_linearVelocity.y(), btScalar(-2.625)));
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = 2;
	CHECK(run(fixture, input, bodies, out, "point_override"));
	CHECK(near(out.m_normalImpulses[0], 2) && near(out.m_bodies[0].m_linearVelocity.y(), -2));
	input.m_points[0].m_hasMaxImpulse = false;
	input.m_endpoints[0].m_maxContactImpulse = input.m_endpoints[1].m_maxContactImpulse = FLT_MAX;
	input.m_endpoints[0].m_inverseMassScale = btScalar(.25);
	input.m_points[0].m_targetVelocity.setY(1);
	CHECK(run(fixture, input, bodies, out, "normal_target_mass_scale"));
	CHECK(near(out.m_normalImpulses[0], 32) && near(out.m_bodies[0].m_linearVelocity.y(), 1));
	input.m_points[0].m_targetVelocity.setZero();
	input.m_points[0].m_separation = btScalar(-.08);
	input.m_endpoints[0].m_inverseMassScale = 1;
	input.m_endpoints[0].m_maxDepenetrationVelocity = btScalar(.2);
	bodies[0].m_linearVelocity.setZero();
	CHECK(run(fixture, input, bodies, out, "depenetration_speed_limit"));
	CHECK(near(out.m_bodies[0].m_pose.getOrigin().y(), kDt * btScalar(.2)) && near(out.m_bodies[0].m_linearVelocity.y(), 0));
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = 0;
	bodies[0].m_linearVelocity.setY(-3);
	CHECK(run(fixture, input, bodies, out, "zero_impulse_removes_point"));
	CHECK(!out.m_normalImpulses.size() && !out.m_constraintBytes && near(out.m_bodies[0].m_linearVelocity.y(), -3));
	input = rigidContact();
	input.m_points[0].m_position.setX(1);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.25);
	bodies[0].m_inverseInertia.setZ(2);
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(run(fixture, input, bodies, out, "normal_inertia_scale"));
	CHECK(near(out.m_normalImpulses[0], 2) && near(out.m_bodies[0].m_linearVelocity.y(), -1));
	CHECK(near(out.m_bodies[0].m_angularVelocity.z(), 1));
	return true;
}

bool restitutionPrediction()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_endpoints[0].m_contactOffset = btScalar(.05);
	input.m_endpoints[0].m_restOffset = btScalar(.02);
	input.m_endpoints[1].m_restOffset = btScalar(.01);
	input.m_points[0].m_separation = btScalar(.03);
	input.m_points[0].m_material.m_restitution = btScalar(.5);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(-4);
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "bounce_above_threshold_at_rest_distance"));
	// At zero gap the bounce target is 2. Its full-step position term lets
	// the first position iteration advance at -4. Each remaining position
	// iteration contracts the positive residual gap by (1 - scale).
	btScalar gapInSubstepUnits = 2;
	for (int i = 1; i < kPositionIterations; ++i) gapInSubstepUnits *= 1 - kContactScale;
	const btScalar expectedVelocity = 2 - kContactScale * gapInSubstepUnits;
	CHECK(near(out.m_bodies[0].m_pose.getOrigin().y(), gapInSubstepUnits * kDt / kPositionIterations));
	CHECK(near(out.m_normalImpulses[0], 4 + expectedVelocity) && near(out.m_bodies[0].m_linearVelocity.y(), expectedVelocity));
	bodies[0].m_linearVelocity.setY(-1);
	CHECK(run(fixture, input, bodies, out, "bounce_below_threshold"));
	CHECK(near(out.m_normalImpulses[0], 1) && near(out.m_bodies[0].m_linearVelocity.y(), 0));
	input.m_points[0].m_separation = btScalar(.04);
	input.m_points[0].m_material.m_restitution = 0;
	bodies[0].m_linearVelocity.setY(btScalar(-.3));
	CHECK(run(fixture, input, bodies, out, "separated_non_closing"));
	CHECK(near(out.m_normalImpulses[0], 0));
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(run(fixture, input, bodies, out, "separated_predictive_closure"));
	CHECK(out.m_normalImpulses[0] > 0 && out.m_bodies[0].m_pose.getOrigin().y() >= btScalar(-.01003));
	return true;
}

bool patch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setValue(btScalar(.12), -2, btScalar(.16));
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "patch_stick"));
	CHECK(out.m_frictionPatchCount == 1 && near(out.m_normalImpulses[0], 2));
	// For a sticking COM anchor, the native tangent multiplier is scale
	// and the strong-friction bias is scale times displacement / h.
	btScalar speed = btScalar(.2);
	btScalar displacementInSubstepUnits = 0;
	for (int i = 0; i < kPositionIterations + kVelocityIterations; ++i)
	{
		speed -= kContactScale * (speed + kContactScale * displacementInSubstepUnits);
		if (i < kPositionIterations) displacementInSubstepUnits += speed;
	}
	CHECK(near(out.m_bodies[0].m_linearVelocity.x(), btScalar(.6) * speed));
	CHECK(near(out.m_bodies[0].m_linearVelocity.z(), btScalar(.8) * speed));
	CHECK(near(out.m_bodies[0].m_pose.getOrigin().x(), btScalar(.6) * displacementInSubstepUnits * kDt / kPositionIterations));
	bodies[0].m_linearVelocity.setValue(3, -2, 4);
	CHECK(run(fixture, input, bodies, out, "patch_slip"));
	CHECK(near(out.m_bodies[0].m_linearVelocity.x(), btScalar(2.52), btScalar(1e-4)));
	CHECK(near(out.m_bodies[0].m_linearVelocity.z(), btScalar(3.36), btScalar(1e-4)));
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	CHECK(run(fixture, input, bodies, out, "patch_disabled"));
	CHECK(near(out.m_bodies[0].m_linearVelocity.x(), 3) && near(out.m_bodies[0].m_linearVelocity.z(), 4));
	return true;
}

bool spin()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(-2);
	bodies[0].m_angularVelocity.setY(4);
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "spin_radius_zero"));
	CHECK(near(out.m_bodies[0].m_angularVelocity.y(), 4));
	input.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	CHECK(run(fixture, input, bodies, out, "spin_min_radius"));
	CHECK(near(out.m_normalImpulses[0], 2) && near(out.m_bodies[0].m_angularVelocity.y(), btScalar(3.84), btScalar(1e-4)));
	btPhysXContactPoint second = input.m_points[0];
	input.m_points[0].m_position.setX(btScalar(-.2));
	second.m_position.setX(btScalar(.2));
	input.m_points.push_back(second);
	CHECK(run(fixture, input, bodies, out, "spin_two_anchors_radius_present"));
	const btScalar withRadius = out.m_bodies[0].m_angularVelocity.y();
	const int bytes = out.m_constraintBytes;
	input.m_endpoints[1].m_minTorsionalPatchRadius = 0;
	CHECK(run(fixture, input, bodies, out, "spin_two_anchors_radius_zero"));
	CHECK(out.m_constraintBytes == bytes && near(out.m_bodies[0].m_angularVelocity.y(), withRadius));
	return true;
}

bool compliance()
{
	btPhysXContactPairInput input = rigidContact();
	btPhysXContactPoint& point = input.m_points[0];
	point.m_material.m_restitution = -1000;
	point.m_material.m_damping = 20;
	point.m_separation = btScalar(-.025);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(btScalar(-.4));
	NativeContactFixture fixture;
	NativeContactResult out;
	CHECK(run(fixture, input, bodies, out, "force_spring_light"));
	const btScalar forceLight = out.m_bodies[0].m_linearVelocity.y();
	bodies[0].m_inverseMass = btScalar(.25);
	CHECK(run(fixture, input, bodies, out, "force_spring_heavy"));
	const btScalar forceHeavy = out.m_bodies[0].m_linearVelocity.y();
	CHECK(forceLight > forceHeavy + btScalar(.1));
	point.m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	CHECK(run(fixture, input, bodies, out, "acceleration_spring_heavy"));
	const btScalar accelerationHeavy = out.m_bodies[0].m_linearVelocity.y();
	bodies[0].m_inverseMass = 1;
	CHECK(run(fixture, input, bodies, out, "acceleration_spring_light"));
	CHECK(near(out.m_bodies[0].m_linearVelocity.y(), accelerationHeavy));
	CHECK(accelerationHeavy > forceHeavy + btScalar(.1));
	return true;
}

bool patchHistory()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(-2);
	NativeContactFixture persistent, cold;
	NativeContactResult out, rebuilt;
	CHECK(run(persistent, input, bodies, out, "history_first"));
	CHECK(out.m_frictionPatchCount == 1 && !out.m_seededFrictionCache);
	++input.m_step;
	bodies[0].m_pose.getOrigin().setX(btScalar(.006));
	CHECK(run(persistent, input, bodies, out, "history_correlated"));
	CHECK(run(cold, input, bodies, rebuilt, "history_rebuilt"));
	CHECK(out.m_seededFrictionCache && !rebuilt.m_seededFrictionCache);
	CHECK(out.m_bodies[0].m_linearVelocity.x() < btScalar(-1e-3));
	CHECK(near(rebuilt.m_bodies[0].m_linearVelocity.x(), 0));
	++input.m_step;
	input.m_hasTargetVelocity = true;
	CHECK(run(persistent, input, bodies, out, "history_disabled_by_target_stream"));
	CHECK(!out.m_seededFrictionCache);
	return true;
}

struct HardContactErrors
{
	btScalar m_position, m_basis, m_linear, m_angular, m_impulse;
	HardContactErrors() : m_position(0), m_basis(0), m_linear(0), m_angular(0), m_impulse(0) {}

	void measure(const NativeContactBody& actual, const NativeContactBody& expected)
	{
		m_position = btMax(m_position, (actual.m_pose.getOrigin() - expected.m_pose.getOrigin()).length());
		for (int axis = 0; axis < 3; ++axis)
			m_basis = btMax(m_basis, (actual.m_pose.getBasis().getColumn(axis) - expected.m_pose.getBasis().getColumn(axis)).length());
		m_linear = btMax(m_linear, (actual.m_linearVelocity - expected.m_linearVelocity).length());
		m_angular = btMax(m_angular, (actual.m_angularVelocity - expected.m_angularVelocity).length());
	}

	bool report(const char* label, int positions, int velocities, int steps, const char* parity = "hard_parity") const
	{
		const btScalar tolerance = btScalar(5e-5);
		std::cout << std::setprecision(9) << parity << '=' << label << " positions=" << positions << " velocities=" << velocities
			<< " steps=" << steps << " max_position=" << m_position << " max_basis=" << m_basis << " max_linear=" << m_linear
			<< " max_angular=" << m_angular << " max_impulse=" << m_impulse << " tolerance=" << tolerance << '\n';
		return m_position <= tolerance && m_basis <= tolerance && m_linear <= tolerance &&
			m_angular <= tolerance && m_impulse <= tolerance;
	}
};

using NormalContactStep = decltype(&btStepPhysXNormalContact);

bool compareHardStep(NativeContactFixture& oracle, const btPhysXContactPairInput& input, NativeContactBody (&ported)[2],
	NativeContactBody (&source)[2], int positions, int velocities, HardContactErrors& errors,
	NormalContactStep step = btStepPhysXHardContact)
{
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	NativeContactResult reference;
	const btConstraintStatus native = oracle.solve(frame, source, kDt, positions, velocities, reference);
	if (!native.isOk()) std::cerr << native.m_message << '\n';
	CHECK(native.isOk());
	btAlignedObjectArray<btPhysXContactNormalImpulse> impulses;
	const btConstraintStatus standalone = step(frame, kDt, positions, velocities, ported, impulses);
	if (!standalone.isOk()) std::cerr << standalone.m_message << " index=" << standalone.m_index << '\n';
	CHECK(standalone.isOk() && impulses.size() == reference.m_normalImpulses.size());
	for (int i = 0; i < impulses.size(); ++i)
	{
		CHECK(btConstraintScalarFinite(impulses[i].m_impulse) && btConstraintScalarFinite(reference.m_normalImpulses[i]));
		errors.m_impulse = btMax(errors.m_impulse, btFabs(impulses[i].m_impulse - reference.m_normalImpulses[i]));
	}
	for (int i = 0; i < 2; ++i)
	{
		CHECK(btConstraintTransformValid(ported[i].m_pose) && btConstraintTransformValid(reference.m_bodies[i].m_pose));
		CHECK(btConstraintVectorFinite(reference.m_bodies[i].m_linearVelocity) && btConstraintVectorFinite(reference.m_bodies[i].m_angularVelocity));
		errors.measure(ported[i], reference.m_bodies[i]);
		source[i] = reference.m_bodies[i];
	}
	return true;
}

bool compareHard(const char* label, const btPhysXContactPairInput& input, const NativeContactBody (&initial)[2],
	int positions = 4, int velocities = 4, NormalContactStep step = btStepPhysXHardContact)
{
	NativeContactBody ported[2] = {initial[0], initial[1]};
	NativeContactBody source[2] = {initial[0], initial[1]};
	NativeContactFixture oracle;
	HardContactErrors errors;
	const char* parity = step == btStepPhysXHardContact ? "hard_parity" : "compliant_parity";
	return compareHardStep(oracle, input, ported, source, positions, velocities, errors, step) &&
		errors.report(label, positions, velocities, 1, parity);
}

bool hardNormalMatch()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_disableStrongFriction = true;
	NativeContactBody bodies[2];
	bodies[0].m_inverseMass = btScalar(.5);
	bodies[0].m_linearVelocity.setY(-3);
	CHECK(compareHard("static_contact", input, bodies));
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	bodies[1].m_inverseMass = btScalar(.25);
	bodies[1].m_linearVelocity.setY(1);
	CHECK(compareHard("dynamic_masses", input, bodies, 1, 1));
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	bodies[1].m_angularVelocity.setZ(-2);
	input.m_points[0].m_position.setX(btScalar(.15));
	input.m_points[0].m_targetVelocity.setY(btScalar(.3));
	CHECK(compareHard("kinematic_offset_target", input, bodies, 8, 2));

	input = rigidContact();
	input.m_endpoints[0].m_restOffset = btScalar(.015625);
	input.m_endpoints[1].m_restOffset = btScalar(.0078125);
	input.m_points[0].m_separation = btScalar(.0234375);
	input.m_points[0].m_material.m_restitution = btScalar(.5);
	bodies[0] = bodies[1] = NativeContactBody();
	bodies[0].m_linearVelocity.setY(-4);
	CHECK(compareHard("restitution_first_substep", input, bodies, 1, 1));
	CHECK(compareHard("restitution_positions_and_velocities", input, bodies));
	CHECK(compareHard("restitution_scale_below_point8", input, bodies, 12, 2));
	bodies[0].m_linearVelocity.setY(-1);
	CHECK(compareHard("restitution_below_threshold", input, bodies));
	input.m_points[0].m_separation += btScalar(.01);
	input.m_points[0].m_material.m_restitution = 0;
	bodies[0].m_linearVelocity.setY(btScalar(-.3));
	CHECK(compareHard("separated_open", input, bodies));
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(compareHard("separated_closes", input, bodies));
	input.m_points[0].m_separation = btScalar(-.035);
	input.m_endpoints[0].m_maxDepenetrationVelocity = btScalar(.4);
	input.m_endpoints[1].m_maxDepenetrationVelocity = btScalar(.15);
	bodies[0].m_linearVelocity.setZero();
	CHECK(compareHard("depenetration_min_endpoint_limit", input, bodies));

	input = rigidContact();
	input.m_endpoints[0].m_maxContactImpulse = btScalar(.25);
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = 0;
	btPhysXContactPoint point = input.m_points[0];
	point.m_maxImpulse = btScalar(1.5);
	input.m_points.push_back(point);
	point.m_hasMaxImpulse = false;
	input.m_points.push_back(point);
	bodies[0].m_linearVelocity.setY(-3);
	CHECK(compareHard("retained_point_order_and_impulse_caps", input, bodies));

	input = rigidContact();
	input.m_endpoints[0].m_inverseMassScale = btScalar(.8);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.6);
	input.m_endpoints[1].m_inverseMassScale = btScalar(.55);
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.7);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	bodies[0].m_pose.setRotation(btQuaternion(btVector3(3, 1, 2).normalized(), btScalar(.53)));
	bodies[1].m_pose.setRotation(btQuaternion(btVector3(1, 1, 2).normalized(), btScalar(-.45)));
	bodies[0].m_inverseInertia.setValue(btScalar(.3), btScalar(.7), btScalar(1.7));
	bodies[1].m_inverseInertia.setValue(btScalar(.9), btScalar(1.9), btScalar(.1));
	bodies[1].m_inverseMass = btScalar(.4);
	bodies[0].m_angularVelocity.setValue(btScalar(.7), -1, btScalar(1.2));
	bodies[1].m_linearVelocity.setValue(1, btScalar(-.4), 0);
	bodies[1].m_angularVelocity.setValue(btScalar(-.8), btScalar(.6), btScalar(-.5));
	input.m_points[0].m_position.setValue(btScalar(-.2), btScalar(.03), btScalar(.25));
	input.m_points[0].m_separation = btScalar(-.006);
	point = input.m_points[0];
	point.m_position.setX(btScalar(.23));
	input.m_points.push_back(point);
	point.m_normal.setValue(1, 0, 0);
	point.m_position.setZ(btScalar(-.12));
	point.m_separation = btScalar(-.016);
	input.m_points.push_back(point);
	point.m_normal = btVector3(btScalar(.01), 1, 0).normalized();
	point.m_position.setX(btScalar(.12));
	point.m_separation = btScalar(-.013);
	input.m_points.push_back(point);
	CHECK(compareHard("anisotropic_reordered_patches", input, bodies, 4, 2));

	input = rigidContact();
	input.m_endpoints[0].m_offsetSlop = btScalar(.001);
	input.m_parameters.m_bounceThresholdVelocity = btScalar(.05);
	input.m_points[0].m_position.setX(btScalar(.03));
	input.m_points[0].m_material.m_restitution = btScalar(.6);
	bodies[0] = bodies[1] = NativeContactBody();
	bodies[0].m_angularVelocity.setZ(-4);
	CHECK(compareHard("angular_approach_offset_slop", input, bodies));
	input.m_endpoints[0].m_offsetSlop = 0;
	CHECK(compareHard("angular_approach_full_lever", input, bodies));
	bodies[0].m_inverseInertia.setZero();
	bodies[0].m_inverseMass = 0;
	bodies[0].m_linearVelocity.setY(-2);
	CHECK(compareHard("zero_response", input, bodies));

	// Run both solvers forward with the same stream. The plane contact
	// input is captured from the reference pose before either step.
	input = rigidContact();
	input.m_disableStrongFriction = true;
	NativeContactBody ported[2], source[2];
	ported[0].m_pose.getOrigin().setY(btScalar(.024));
	ported[0].m_linearVelocity.setValue(btScalar(.2), btScalar(-.35), 0);
	source[0] = ported[0];
	NativeContactFixture oracle;
	HardContactErrors errors;
	const int steps = 24;
	for (int i = 0; i < steps; ++i)
	{
		input.m_step = uint64_t(i + 1);
		const btVector3& origin = source[0].m_pose.getOrigin();
		input.m_points[0].m_position.setValue(origin.x(), 0, origin.z());
		input.m_points[0].m_separation = origin.y();
		source[0].m_linearVelocity[1] -= btScalar(9.8) * kDt;
		ported[0].m_linearVelocity[1] -= btScalar(9.8) * kDt;
		CHECK(compareHardStep(oracle, input, ported, source, 4, 1, errors));
	}
	CHECK(near(source[0].m_pose.getOrigin().y(), 0) && near(source[0].m_linearVelocity.y(), 0));
	return errors.report("plane_stream_rollout", 4, 1, steps);
}

struct PatchErrors
{
	HardContactErrors m_state;
	btScalar m_friction, m_netFriction;
	PatchErrors() : m_friction(0), m_netFriction(0) {}

	bool report(const char* label, int steps, btScalar anchorTolerance = btScalar(5e-5)) const
	{
		const btScalar tolerance = btScalar(5e-5);
		std::cout << std::setprecision(9) << "patch_parity=" << label << " steps=" << steps
			<< " max_position=" << m_state.m_position << " max_basis=" << m_state.m_basis
			<< " max_linear=" << m_state.m_linear << " max_angular=" << m_state.m_angular
			<< " max_normal_impulse=" << m_state.m_impulse << " max_tangent_impulse=" << m_friction
			<< " max_net_tangent_impulse=" << m_netFriction << " tolerance=" << tolerance
			<< " anchor_tolerance=" << anchorTolerance << '\n';
		return m_state.m_position <= tolerance && m_state.m_basis <= tolerance && m_state.m_linear <= tolerance &&
			m_state.m_angular <= tolerance && m_state.m_impulse <= tolerance && m_netFriction <= tolerance &&
			m_friction <= anchorTolerance;
	}
};

bool comparePatchStep(NativeContactFixture& oracle, btPhysXContactPatchCache& cache, const btPhysXContactPairInput& input,
	NativeContactBody (&ported)[2], NativeContactBody (&source)[2], int positions, int velocities, PatchErrors& errors)
{
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	NativeContactResult reference;
	const btConstraintStatus native = oracle.solve(frame, source, kDt, positions, velocities, reference);
	if (!native.isOk()) std::cerr << native.m_message << '\n';
	CHECK(native.isOk());
	btPhysXPatchContactResult result;
	const btConstraintStatus status = btStepPhysXPatchContact(frame, kDt, positions, velocities, ported, result, &cache);
	if (!status.isOk()) std::cerr << status.m_message << '\n';
	CHECK(status.isOk() && result.m_normalImpulses.size() == reference.m_normalImpulses.size());
	CHECK(result.m_patches.size() == reference.m_frictionPatchCount);
	for (int i = 0; i < result.m_normalImpulses.size(); ++i)
		errors.m_state.m_impulse = btMax(errors.m_state.m_impulse, btFabs(result.m_normalImpulses[i].m_impulse - reference.m_normalImpulses[i]));
	if (reference.m_frictionPatchCount == 1)
	{
		if (result.m_frictionImpulses.size() != reference.m_frictionImpulses.size())
			std::cerr << "step=" << input.m_step << " migrated_anchors=" << result.m_frictionImpulses.size()
				<< " native_anchors=" << reference.m_frictionImpulses.size() << '\n';
		CHECK(result.m_frictionImpulses.size() == reference.m_frictionImpulses.size());
		btVector3 net(0, 0, 0);
		for (int i = 0; i < result.m_frictionImpulses.size(); ++i)
		{
			CHECK(btConstraintVectorFinite(reference.m_frictionImpulses[i]));
			const btVector3 difference = result.m_frictionImpulses[i].getWorldImpulse() - reference.m_frictionImpulses[i];
			errors.m_friction = btMax(errors.m_friction, difference.length());
			net += difference;
		}
		errors.m_netFriction = btMax(errors.m_netFriction, net.length());
	}
	for (int i = 0; i < 2; ++i)
	{
		CHECK(btConstraintTransformValid(ported[i].m_pose) && btConstraintTransformValid(reference.m_bodies[i].m_pose));
		CHECK(btConstraintVectorFinite(reference.m_bodies[i].m_linearVelocity) && btConstraintVectorFinite(reference.m_bodies[i].m_angularVelocity));
		errors.m_state.measure(ported[i], reference.m_bodies[i]);
		source[i] = reference.m_bodies[i];
	}
	return true;
}

bool comparePatch(const char* label, const btPhysXContactPairInput& input, const NativeContactBody (&initial)[2],
	int positions = 4, int velocities = 4)
{
	NativeContactBody ported[2] = {initial[0], initial[1]};
	NativeContactBody source[2] = {initial[0], initial[1]};
	NativeContactFixture oracle;
	btPhysXContactPatchCache cache;
	PatchErrors errors;
	return comparePatchStep(oracle, cache, input, ported, source, positions, velocities, errors) && errors.report(label, 1);
}

bool patchMatch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setValue(btScalar(.12), -2, btScalar(.16));
	CHECK(comparePatch("sticking_bias", input, bodies));
	bodies[0].m_linearVelocity.setValue(3, -2, 4);
	CHECK(comparePatch("dynamic_disk", input, bodies));
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	CHECK(comparePatch("disabled_friction", input, bodies));
	enableFriction(input.m_points[0]);
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION;
	bodies[0].m_linearVelocity.setValue(btScalar(.12), -2, btScalar(.16));
	CHECK(comparePatch("material_disable_strong", input, bodies));
	input.m_disableStrongFriction = true;
	CHECK(comparePatch("stream_disable_strong", input, bodies));

	input = rigidContact();
	enableFriction(input.m_points[0]);
	input.m_parameters.m_frictionOffsetThreshold = btScalar(.015625);
	input.m_points[0].m_separation = btScalar(.015625);
	CHECK(comparePatch("anchor_offset_boundary", input, bodies, 1, 1));
	input.m_points[0].m_separation = 0;
	input.m_points[0].m_position.setValue(btScalar(-.23), btScalar(-.21), btScalar(.11));
	btPhysXContactPoint point = input.m_points[0];
	point.m_position.setValue(btScalar(.24), btScalar(-.21), btScalar(-.055));
	input.m_points.push_back(point);
	bodies[0].m_pose.setRotation(btQuaternion(btVector3(2, 1, 3).normalized(), btScalar(.26)));
	bodies[0].m_inverseInertia.setValue(btScalar(.35), btScalar(1.4), btScalar(.8));
	bodies[0].m_angularVelocity.setValue(btScalar(.45), btScalar(.8), btScalar(-.13));
	bodies[0].m_linearVelocity.setValue(btScalar(.55), -2, btScalar(.42));
	input.m_endpoints[0].m_inverseMassScale = btScalar(.6);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.75);
	input.m_endpoints[0].m_offsetSlop = btScalar(.006);
	CHECK(comparePatch("two_anchors_anisotropic", input, bodies, 9, 2));
	input.m_points[0].m_targetVelocity.setValue(btScalar(.4), 0, btScalar(-.5));
	input.m_points[1].m_targetVelocity.setValue(btScalar(-.3), 0, btScalar(.2));
	CHECK(comparePatch("two_point_targets", input, bodies));

	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	bodies[1].m_pose.setRotation(btQuaternion(btVector3(1, 4, 3).normalized(), btScalar(-.39)));
	bodies[1].m_inverseInertia.setValue(btScalar(1.1), btScalar(.45), btScalar(.3));
	bodies[1].m_inverseMass = btScalar(.55);
	bodies[1].m_linearVelocity.setValue(btScalar(-.3), btScalar(.6), btScalar(.25));
	bodies[1].m_angularVelocity.setValue(btScalar(.2), btScalar(-.41), btScalar(.5));
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.32);
	input.m_endpoints[1].m_inverseMassScale = btScalar(.76);
	CHECK(comparePatch("dynamic_dynamic_targets", input, bodies));
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	CHECK(comparePatch("kinematic_tangent_targets", input, bodies, 4, 1));

	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	point.m_normal.setValue(1, 0, 0);
	point.m_position.setZ(btScalar(.3));
	point.m_material.m_staticFriction = btScalar(1.1);
	point.m_material.m_dynamicFriction = btScalar(.41);
	point.m_separation = btScalar(-.009);
	input.m_points.push_back(point);
	point = input.m_points[0];
	point.m_position.setX(btScalar(.12));
	point.m_normal = btVector3(btScalar(.012), 1, 0).normalized();
	input.m_points.push_back(point);
	CHECK(comparePatch("interleaved_material_patches", input, bodies, 3, 2));
	return true;
}

bool patchHistoryMatch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactFixture oracle;
	btPhysXContactPatchCache cache;
	NativeContactBody initial[2], ported[2], source[2];
	PatchErrors errors;
	for (int i = 0; i < 9; ++i)
	{
		input.m_step = uint64_t(i + 1);
		input.m_hasTargetVelocity = i == 2;
		input.m_points[0].m_material.m_flags = i == 4 ? BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION : 0;
		initial[0].m_pose.getOrigin().setValue(btScalar(.006) * i, i == 6 ? btScalar(.05) : btScalar(0), 0);
		initial[0].m_pose.setRotation(btQuaternion(btVector3(1, 0, 0), i == 8 ? btScalar(.3) : btScalar(0)));
		initial[0].m_linearVelocity.setValue(i == 3 ? btScalar(5) : btScalar(0), -2, 0);
		ported[0] = source[0] = initial[0];
		ported[1] = source[1] = initial[1];
		CHECK(comparePatchStep(oracle, cache, input, ported, source, 4, 4, errors));
		std::cout << "patch_history_step=" << input.m_step << " migrated_vx=" << ported[0].m_linearVelocity.x()
			<< " native_vx=" << source[0].m_linearVelocity.x() << '\n';
		if (i == 1) CHECK(ported[0].m_linearVelocity.x() < btScalar(-.001));
		if (i == 2 || i == 5 || i == 6 || i == 7 || i == 8)
		{
			btPhysXContactFrame frame;
			CHECK(btBuildPhysXContactFrame(input, frame).isOk());
			NativeContactFixture cold;
			NativeContactResult coldResult;
			CHECK(cold.solve(frame, initial, kDt, 4, 4, coldResult).isOk());
			CHECK(near((ported[0].m_linearVelocity - coldResult.m_bodies[0].m_linearVelocity).length(), 0));
			CHECK(near((ported[0].m_angularVelocity - coldResult.m_bodies[0].m_angularVelocity).length(), 0));
		}
	}
	return errors.report("seeded_anchors_and_invalidation", 9);
}

bool patchRollout()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	btPhysXContactPoint second = input.m_points[0];
	input.m_points.push_back(second);
	NativeContactBody ported[2], source[2];
	ported[0].m_pose.getOrigin().setY(btScalar(.3));
	ported[0].m_linearVelocity.setValue(btScalar(1.2), 0, btScalar(.3));
	ported[0].m_inverseInertia.setValue(btScalar(.5), 1, btScalar(2));
	source[0] = ported[0];
	NativeContactFixture oracle, alignedOracle;
	btPhysXContactPatchCache cache, alignedCache;
	PatchErrors errors, alignedErrors;
	const int steps = 48;
	for (int i = 0; i < steps; ++i)
	{
		input.m_step = uint64_t(i + 1);
		const btVector3& position = source[0].m_pose.getOrigin();
		input.m_points[0].m_position.setValue(position.x() - btScalar(.18), 0, position.z());
		input.m_points[1].m_position.setValue(position.x() + btScalar(.18), 0, position.z());
		input.m_points[0].m_separation = input.m_points[1].m_separation = position.y() - btScalar(.3);
		const btVector3 force(i > 24 ? btScalar(.5) : btScalar(0), btScalar(-9.8), 0);
		source[0].m_linearVelocity += force * kDt;
		ported[0].m_linearVelocity += force * kDt;
		NativeContactBody alignedSource[2] = {source[0], source[1]};
		NativeContactBody alignedPort[2] = {source[0], source[1]};
		CHECK(comparePatchStep(alignedOracle, alignedCache, input, alignedPort, alignedSource, 4, 1, alignedErrors));
		CHECK(comparePatchStep(oracle, cache, input, ported, source, 4, 1, errors));
	}
	// Both rollouts evolve their anchor caches across the sequence. The
	// per-anchor distribution along the common tangent is compared with
	// a separate tolerance. The net impulse uses the ordinary tolerance.
	const btScalar anchorTolerance = btScalar(2e-4);
	const bool aligned = alignedErrors.report("plane_stream_aligned_body_states", steps, anchorTolerance);
	return errors.report("plane_stream_independent_body_states", steps, anchorTolerance) && aligned;
}

bool torsionalMatch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(-2);
	bodies[0].m_angularVelocity.setY(4);
	CHECK(comparePatch("torsion_default_zero", input, bodies));
	input.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	CHECK(comparePatch("torsion_minimum_saturation", input, bodies));
	bodies[0].m_angularVelocity.setY(btScalar(.08));
	CHECK(comparePatch("torsion_static_stick", input, bodies, 16, 2));
	bodies[0].m_angularVelocity.setY(-4);
	input.m_endpoints[0].m_inverseInertiaScale = 0;
	CHECK(comparePatch("torsion_zero_response", input, bodies));
	input.m_endpoints[0].m_inverseInertiaScale = 1;
	bodies[0].m_linearVelocity.setZero();
	CHECK(comparePatch("torsion_unloaded", input, bodies));
	bodies[0].m_linearVelocity.setY(-2);
	input.m_endpoints[1].m_minTorsionalPatchRadius = 0;
	input.m_endpoints[0].m_torsionalPatchRadius = btScalar(.5);
	input.m_points[0].m_separation = btScalar(.01);
	CHECK(comparePatch("torsion_speculative_zero_effective_radius", input, bodies));
	input.m_endpoints[0].m_restOffset = btScalar(.01);
	input.m_points[0].m_separation = -btScalar(.012);
	const btPhysXContactPoint point = input.m_points[0];
	input.m_points.push_back(point);
	input.m_points[1].m_separation = -btScalar(.025);
	CHECK(comparePatch("torsion_deepest_rest_adjusted", input, bodies));
	input.m_points[1].m_position.setX(btScalar(.15));
	CHECK(comparePatch("torsion_two_anchors", input, bodies));
	input.m_points.resize(1);
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	CHECK(comparePatch("torsion_disabled_material", input, bodies));

	input = rigidContact();
	enableFriction(input.m_points[0]);
	input.m_points[0].m_normal = btVector3(btScalar(.1), 1, btScalar(-.15)).normalized();
	input.m_points[0].m_position.setValue(btScalar(.1), btScalar(-.2), btScalar(.05));
	input.m_points[0].m_targetVelocity.setX(btScalar(.35));
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION;
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.35);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.71);
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.48);
	input.m_disableStrongFriction = true;
	bodies[0].m_linearVelocity.setValue(btScalar(.3), -2, btScalar(.4));
	bodies[0].m_angularVelocity.setValue(btScalar(.4), -3, btScalar(.7));
	bodies[0].m_inverseInertia.setValue(btScalar(.4), btScalar(1.8), btScalar(.6));
	bodies[0].m_pose.setRotation(btQuaternion(btVector3(1, 2, 3).normalized(), btScalar(.3)));
	bodies[1].m_angularVelocity.setValue(btScalar(.5), btScalar(.3), btScalar(.2));
	bodies[1].m_inverseInertia.setValue(btScalar(1.5), btScalar(.6), btScalar(.7));
	bodies[1].m_pose.setRotation(btQuaternion(btVector3(3, 1, 2).normalized(), btScalar(-.47)));
	CHECK(comparePatch("torsion_anisotropic_pair_with_tangent_target", input, bodies, 11, 3));

	input.m_points[0] = btPhysXContactPoint();
	enableFriction(input.m_points[0]);
	input.m_points[0].m_material.m_staticFriction = 2;
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.5);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	bodies[0] = bodies[1] = NativeContactBody();
	bodies[0].m_linearVelocity.setY(-4);
	bodies[1].m_angularVelocity.setY(btScalar(1.25));
	CHECK(comparePatch("torsion_kinematic_slot_1", input, bodies));
	input.m_points[0].m_normal.setY(-1);
	const btPhysXContactEndpoint endpoint = input.m_endpoints[0];
	input.m_endpoints[0] = input.m_endpoints[1];
	input.m_endpoints[1] = endpoint;
	const NativeContactBody reversed[] = {bodies[1], bodies[0]};
	CHECK(comparePatch("torsion_kinematic_slot_0", input, reversed));
	return true;
}

bool torsionalHistoryMatch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	NativeContactFixture oracle;
	btPhysXContactPatchCache cache;
	PatchErrors errors;
	const btScalar offsets[] = {0, btScalar(.004), 0, btScalar(.008), btScalar(.012)};
	for (int i = 0; i < 5; ++i)
	{
		input.m_step = uint64_t(i + 1);
		NativeContactBody ported[2];
		ported[0].m_pose.getOrigin().setX(offsets[i]);
		ported[0].m_linearVelocity.setY(-2);
		ported[0].m_angularVelocity.setY(i == 2 ? 4 : 0);
		NativeContactBody source[] = {ported[0], ported[1]};
		CHECK(comparePatchStep(oracle, cache, input, ported, source, 4, 4, errors));
		if (i == 1 || i == 4) CHECK(ported[0].m_linearVelocity.x() < btScalar(-.001));
		if (i == 2) CHECK(near(ported[0].m_linearVelocity.x(), 0) && near(ported[0].m_angularVelocity.y(), btScalar(3.84)));
		if (i == 3) CHECK(near(ported[0].m_linearVelocity.x(), 0));
		std::cout << "torsional_history_step=" << input.m_step << " migrated_vx=" << ported[0].m_linearVelocity.x()
			<< " native_vx=" << source[0].m_linearVelocity.x() << " native_spin=" << source[0].m_angularVelocity.y() << '\n';
	}
	return errors.report("torsion_breaks_reused_anchors", 5);
}

bool compareCompliant(const char* label, const btPhysXContactPairInput& input, const NativeContactBody (&initial)[2],
	int positions = 4, int velocities = 4)
{
	return compareHard(label, input, initial, positions, velocities, btStepPhysXNormalContact);
}

bool compliantMatch()
{
	btPhysXContactPairInput input = rigidContact();
	input.m_points[0].m_material.m_restitution = -1000;
	input.m_points[0].m_material.m_damping = 20;
	input.m_points[0].m_separation = btScalar(-.025);
	input.m_endpoints[0].m_maxDepenetrationVelocity = btScalar(.01);
	NativeContactBody bodies[2];
	bodies[0].m_linearVelocity.setY(btScalar(-.4));
	CHECK(compareCompliant("force_light", input, bodies));
	bodies[0].m_inverseMass = btScalar(.25);
	CHECK(compareCompliant("force_heavy", input, bodies));
	input.m_points[0].m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	CHECK(compareCompliant("acceleration_heavy", input, bodies));
	bodies[0].m_inverseMass = 1;
	CHECK(compareCompliant("acceleration_light", input, bodies));

	input.m_endpoints[0].m_restOffset = btScalar(.008);
	input.m_points[0].m_separation = btScalar(.024);
	input.m_points[0].m_targetVelocity.setY(btScalar(.75));
	bodies[0].m_linearVelocity.setY(btScalar(-.6));
	CHECK(compareCompliant("separated_ignores_target_for_damping_prediction", input, bodies, 1, 2));
	bodies[0].m_linearVelocity.setY(btScalar(-1.2));
	CHECK(compareCompliant("predicted_closure_enables_damping", input, bodies, 6, 2));
	input.m_points[0].m_separation = btScalar(.008);
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = btScalar(.075);
	CHECK(compareCompliant("rest_distance_and_impulse_cap", input, bodies, 4, 1));

	input.m_points[0].m_hasMaxImpulse = false;
	input.m_points[0].m_separation = btScalar(-.01);
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	input.m_endpoints[0].m_inverseMassScale = 0;
	CHECK(compareCompliant("force_zero_response", input, bodies));
	input.m_endpoints[0].m_inverseMassScale = btScalar(.65);
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	bodies[1].m_linearVelocity.setY(btScalar(.8));
	bodies[1].m_angularVelocity.setZ(btScalar(.35));
	input.m_points[0].m_position.setX(btScalar(.18));
	CHECK(compareCompliant("kinematic_slot_1_with_moment_arm", input, bodies, 3, 1));
	const btPhysXContactEndpoint dynamic = input.m_endpoints[0];
	const btPhysXContactEndpoint kinematic = input.m_endpoints[1];
	input.m_endpoints[0] = kinematic;
	input.m_endpoints[1] = dynamic;
	input.m_points[0].m_normal = -input.m_points[0].m_normal;
	input.m_points[0].m_targetVelocity = -input.m_points[0].m_targetVelocity;
	const NativeContactBody reversed[] = {bodies[1], bodies[0]};
	CHECK(compareCompliant("kinematic_slot_0_with_moment_arm", input, reversed, 3, 1));

	input.m_endpoints[0] = dynamic;
	input.m_endpoints[1] = kinematic;
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_endpoints[1].m_inverseMassScale = btScalar(.48);
	input.m_endpoints[0].m_inverseInertiaScale = btScalar(.37);
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.88);
	input.m_points[0].m_normal = btVector3(0, 1, 0);
	input.m_points[0].m_targetVelocity.setZero();
	bodies[0].m_pose.setRotation(btQuaternion(btVector3(2, 1, 3).normalized(), btScalar(.36)));
	bodies[1].m_pose.setRotation(btQuaternion(btVector3(1, 3, 2).normalized(), btScalar(-.41)));
	bodies[0].m_inverseInertia.setValue(btScalar(.7), btScalar(1.2), btScalar(.35));
	bodies[1].m_inverseInertia.setValue(btScalar(.8), btScalar(.4), btScalar(1.8));
	bodies[1].m_inverseMass = btScalar(.45);
	CHECK(compareCompliant("anisotropic_rigid_pair", input, bodies, 7, 2));
	btPhysXContactPoint other = input.m_points[0];
	other.m_normal.setValue(1, 0, 0);
	other.m_material.m_restitution = btScalar(.6);
	input.m_points.push_back(other);
	other = input.m_points[0];
	other.m_position.setZ(btScalar(-.12));
	other.m_material.m_damping = 45;
	other.m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	input.m_points.push_back(other);
	other = input.m_points[0];
	other.m_normal.setValue(0, 0, 1);
	other.m_material.m_restitution = -780;
	input.m_points.push_back(other);
	bodies[0].m_linearVelocity.setX(-3);
	bodies[0].m_linearVelocity.setZ(btScalar(-.4));
	CHECK(compareCompliant("hard_and_compliant_patches_with_shared_material_key", input, bodies, 5, 3));
	return true;
}

bool compliantPatchMatch()
{
	btPhysXContactPairInput input = rigidContact();
	enableFriction(input.m_points[0]);
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	input.m_points[0].m_material.m_restitution = -2200;
	input.m_points[0].m_material.m_damping = 42;
	input.m_points[0].m_position.setY(btScalar(-.5));
	input.m_points[0].m_separation = btScalar(-.02);
	NativeContactBody initial[2];
	initial[0].m_linearVelocity.setValue(2, -2, 0);
	initial[0].m_angularVelocity.setY(4);
	CHECK(comparePatch("compliant_force_with_patch_twist", input, initial));
	input.m_points[0].m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	CHECK(comparePatch("compliant_acceleration_with_patch_twist", input, initial));

	const int positions = 4, velocities = 1, steps = 48;
	for (int mode = 0; mode < 2; ++mode)
	{
		btPhysXContactPoint point = input.m_points[0];
		point.m_material.m_flags = mode == 0 ? 0 : BT_PHYSX_CONTACT_ACCELERATION_SPRING;
		input.m_disableStrongFriction = true;
		NativeContactBody ported[2], source[2];
		ported[0].m_pose.getOrigin().setY(btScalar(.56));
		ported[0].m_inverseMass = btScalar(.74);
		ported[0].m_linearVelocity.setValue(btScalar(.75), btScalar(-.4), 0);
		ported[0].m_angularVelocity.setY(btScalar(2.5));
		source[0] = ported[0];
		NativeContactFixture oracle;
		btPhysXContactPatchCache cache;
		PatchErrors errors;
		btScalar deepest = 0;
		for (int i = 0; i < steps; ++i)
		{
			input.m_step = uint64_t(i + 1);
			const btVector3& position = source[0].m_pose.getOrigin();
			point.m_position.setValue(position.x(), 0, position.z());
			point.m_separation = position.y() - btScalar(.5);
			deepest = btMin(deepest, point.m_separation);
			input.m_points.resize(0);
			if (point.m_separation <= btScalar(.04)) input.m_points.push_back(point);
			const btScalar gravityImpulse = btScalar(9.8) * kDt;
			ported[0].m_linearVelocity[1] -= gravityImpulse;
			source[0].m_linearVelocity[1] -= gravityImpulse;
			CHECK(comparePatchStep(oracle, cache, input, ported, source, positions, velocities, errors));
		}
		CHECK(deepest < btScalar(-.001) && deepest > btScalar(-.08));
		CHECK(btFabs(ported[0].m_linearVelocity.y()) < btScalar(.2));
		const char* label = mode == 0 ? "compliant_force_rollout" : "compliant_acceleration_rollout";
		std::cout << "compliant_rollout_mode=" << mode << " deepest=" << deepest
			<< " final_vy=" << ported[0].m_linearVelocity.y() << '\n';
		CHECK(errors.report(label, steps));
		input.m_points.resize(1);
		input.m_points[0] = point;
	}
	return true;
}

bool compareExtended(const char* label, const btPhysXContactPairInput& input, const ExtendedContactFixture::Link (&links)[2],
	const NativeContactBody (&initial)[2], bool patch = false, int positions = 4, int velocities = 2)
{
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(input, frame).isOk());
	NativeContactResult reference;
	NativeContactFixture oracle;
	const btConstraintStatus native = oracle.solve(frame, initial, kDt, positions, velocities, reference, links);
	if (!native.isOk()) std::cerr << native.m_message << " index=" << native.m_index << '\n';
	CHECK(native.isOk());
	NativeContactBody states[] = {initial[0], initial[1]};
	btPhysXPatchContactResult result;
	const btConstraintStatus migrated = ExtendedContactFixture::step(frame, kDt, positions, velocities, links, states, result, patch);
	if (!migrated.isOk()) std::cerr << migrated.m_message << " index=" << migrated.m_index << '\n';
	CHECK(migrated.isOk() && result.m_normalImpulses.size() == reference.m_normalImpulses.size());
	PatchErrors errors;
	for (int i = 0; i < result.m_normalImpulses.size(); ++i)
	{
		CHECK(btConstraintScalarFinite(reference.m_normalImpulses[i]));
		errors.m_state.m_impulse = btMax(errors.m_state.m_impulse, btFabs(result.m_normalImpulses[i].m_impulse - reference.m_normalImpulses[i]));
	}
	if (patch)
	{
		CHECK(result.m_patches.size() == reference.m_frictionPatchCount);
		if (reference.m_frictionPatchCount == 1)
		{
			CHECK(result.m_frictionImpulses.size() == reference.m_frictionImpulses.size());
			btVector3 net(0, 0, 0);
			for (int i = 0; i < result.m_frictionImpulses.size(); ++i)
			{
				const btVector3 difference = result.m_frictionImpulses[i].getWorldImpulse() - reference.m_frictionImpulses[i];
				errors.m_friction = btMax(errors.m_friction, difference.length());
				net += difference;
			}
			errors.m_netFriction = net.length();
		}
	}
	for (int i = 0; i < 2; ++i)
	{
		if (links[i].m_tree)
		{
			CHECK(reference.m_treeLinks[i].size() == links[i].m_tree->getLinkCount());
			for (int j = 0; j < links[i].m_tree->getLinkCount(); ++j)
			{
				const btPhysXArticulationLinkState& link = *links[i].m_tree->getLinkState(j);
				const NativeContactBody& expected = reference.m_treeLinks[i][j];
				CHECK(btConstraintTransformValid(expected.m_pose) && btConstraintVectorFinite(expected.m_angularVelocity) &&
					btConstraintVectorFinite(expected.m_linearVelocity));
				NativeContactBody actual;
				actual.m_pose = link.m_comWorld;
				actual.m_linearVelocity = link.m_linearVelocity;
				actual.m_angularVelocity = link.m_angularVelocity;
				errors.m_state.measure(actual, expected);
			}
		}
		else
			errors.m_state.measure(states[i], reference.m_bodies[i]);
	}
	return errors.report(label, 1);
}

bool extendedEndpointMatch()
{
	using namespace ExtendedContactFixture;
	const btVector3 zero(0, 0, 0);
	btPhysXArticulation first, second;
	btPhysXArticulationTgsInput firstInput, secondInput;
	Link links[] = {Link(first, 1, firstInput), Link()};
	btPhysXContactPairInput input = rigidContact();
	NativeContactBody bodies[2];
	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	bindLink(input.m_endpoints[0], links[0]);
	input.m_points[0].m_normal.setValue(1, 0, 0);
	input.m_points[0].m_position.setX(btScalar(.25));
	input.m_points[0].m_separation = btScalar(-.015);
	input.m_points[0].m_material.m_restitution = btScalar(.35);
	CHECK(compareExtended("extended_static_bounce", input, links, bodies));

	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	input.m_points[0].m_material.m_restitution = -1024;
	input.m_points[0].m_material.m_damping = 20;
	input.m_endpoints[1].m_maxDepenetrationVelocity = btScalar(.08);
	CHECK(compareExtended("extended_force_cap", input, links, bodies));
	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	input.m_points[0].m_material.m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	input.m_endpoints[1].m_maxDepenetrationVelocity = FLT_MAX;
	CHECK(compareExtended("extended_acceleration", input, links, bodies));

	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	input.m_points[0].m_material.m_restitution = 0;
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(12, BT_CONSTRAINT_RIGID_BODY);
	input.m_points[0].m_position.setY(btScalar(.08));
	input.m_endpoints[0].m_offsetSlop = btScalar(.12);
	bodies[1].m_linearVelocity.setX(btScalar(.8));
	bodies[1].m_angularVelocity.setZ(btScalar(2));
	CHECK(compareExtended("extended_kinematic_with_slop", input, links, bodies));

	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	input.m_endpoints[0].m_offsetSlop = 0;
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[0].m_inverseMassScale = btScalar(.63);
	input.m_endpoints[1].m_inverseInertiaScale = btScalar(.4);
	bodies[1].m_inverseMass = btScalar(.25);
	bodies[1].m_inverseInertia.setValue(btScalar(.65), btScalar(.85), btScalar(.5));
	CHECK(compareExtended("extended_rigid_with_local_scales", input, links, bodies));

	CHECK(slider(first, 1, btScalar(.5), 2, -3));
	CHECK(floating(second, 2, 1, zero, btVector3(1, 0, 0), zero, 4));
	links[1] = Link(second, 0, secondInput);
	bindLink(input.m_endpoints[1], links[1]);
	input.m_endpoints[0].m_inverseMassScale = input.m_endpoints[1].m_inverseInertiaScale = 1;
	input.m_points[0].m_position.setY(0);
	input.m_points[0].m_separation = 0;
	firstInput.m_linkCfmScales.resize(2, btScalar(.06));
	CHECK(compareExtended("extended_cross_tree", input, links, bodies, false, 1, 2));

	CHECK(slider(first, 1, btScalar(.5), 2, -2, false));
	links[1] = Link(first, 0, firstInput);
	bindLink(input.m_endpoints[1], links[1]);
	input.m_points[0].m_separation = btScalar(-.01);
	CHECK(compareExtended("extended_same_tree_moving_joint", input, links, bodies));
	return true;
}

bool extendedPatchMatch()
{
	using namespace ExtendedContactFixture;
	const btVector3 zero(0, 0, 0), approach(3, -4, 0), spin(0, 4, 0);
	btPhysXArticulation tree;
	btPhysXArticulationTgsInput treeInput;
	const Link links[] = {Link(tree, 0, treeInput), Link()};
	NativeContactBody bodies[2];
	btPhysXContactPairInput input = rigidContact();
	CHECK(floating(tree, 1, 1, zero, approach, spin));
	bindLink(input.m_endpoints[0], links[0]);
	enableFriction(input.m_points[0]);
	input.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	input.m_points[0].m_hasMaxImpulse = true;
	input.m_points[0].m_maxImpulse = btScalar(.05);
	CHECK(compareExtended("extended_patch_prediction_floor", input, links, bodies, true, 1, 1));

	CHECK(floating(tree, 1, 1, zero, approach, spin));
	input.m_points[0].m_hasMaxImpulse = false;
	input.m_points[0].m_material.m_restitution = -850;
	input.m_points[0].m_material.m_damping = 18;
	input.m_endpoints[0].m_torsionalPatchRadius = btScalar(.4);
	input.m_endpoints[0].m_minTorsionalPatchRadius = 0;
	input.m_endpoints[0].m_restOffset = btScalar(.015);
	input.m_points[0].m_separation = btScalar(-.009);
	CHECK(compareExtended("extended_force_patch_raw_twist_depth", input, links, bodies, true));

	CHECK(floating(tree, 1, 1, zero, approach, spin));
	input.m_points[0].m_material.m_flags = BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	input.m_points[0].m_targetVelocity.setX(btScalar(.35));
	btPhysXContactPoint second = input.m_points[0];
	second.m_position.setX(btScalar(.1));
	second.m_targetVelocity.setZ(btScalar(.55));
	input.m_points.push_back(second);
	CHECK(compareExtended("extended_acceleration_patch_representative_target", input, links, bodies, true, 9, 2));
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"endpoints", endpoints}, {"hard_limits", hardLimits}, {"restitution_prediction", restitutionPrediction},
		{"patch", patch}, {"spin", spin}, {"compliance", compliance}, {"patch_history", patchHistory},
		{"hard_normal_match", hardNormalMatch}, {"patch_match", patchMatch},
		{"patch_history_match", patchHistoryMatch}, {"patch_rollout", patchRollout},
		{"torsional_match", torsionalMatch}, {"torsional_history_match", torsionalHistoryMatch},
		{"compliant_match", compliantMatch}, {"compliant_patch_match", compliantPatchMatch},
		{"extended_endpoint_match", extendedEndpointMatch}, {"extended_patch_match", extendedPatchMatch}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0)
			{
				physx::PxDefaultAllocator allocator;
				physx::PxDefaultErrorCallback errors;
				physx::PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errors);
				if (!foundation) return 1;
				const bool passed = test.run();
				foundation->release();
				return passed ? 0 : 1;
			}
	return 2;
}
