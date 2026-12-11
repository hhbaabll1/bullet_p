#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include <cstring>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
using namespace ArticulationHybridFixture;
using ArticulationStateFixture::slider;
const btScalar kTolerance = btScalar(2e-5);
const btScalar kLinkMass = 4;
const btScalar kBodyMass = 2;

bool near(btScalar actual, btScalar expected)
{
	if (btFabs(actual - expected) < kTolerance) return true;
	std::cerr << "actual=" << actual << " expected=" << expected << '\n';
	return false;
}

bool near(const btVector3& actual, const btVector3& expected)
{
	return near((actual - expected).length(), 0);
}

btPhysXArticulationTgsInput inputFor(const btPhysXArticulation& tree, int velocityIterations)
{
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 1;
	input.m_velocityIterations = velocityIterations;
	input.m_linkCfmScales.resize(tree.getLinkCount(), btScalar(0));
	return input;
}

bool stepWithBullet(btPhysXArticulation& tree, const btPhysXArticulationTgsInput& input, int sweeps,
	const btVector3& localPivot, const btVector3& initialBodyVelocity, btVector3& bodyVelocity)
{
	btSphereShape shape(btScalar(.2));
	btRigidBody body(kBodyMass, 0, &shape, btVector3(1, 1, 1));
	setRigidPose(body, tree.getLinkState(1)->m_comWorld * localPivot);
	body.setLinearVelocity(initialBodyVelocity);
	Scene scene;
	scene.m_world.setGravity(input.m_gravity);
	scene.m_world.getSolverInfo().m_numIterations = sweeps;
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	CHECK(view);
	btMultiBodyPoint2Point joint(view, 0, &body, localPivot, kZero);
	scene.m_world.addMultiBodyConstraint(&joint);
	const bool stepped = scene.step();
	scene.m_world.removeMultiBodyConstraint(&joint);
	scene.m_world.removeRigidBody(&body);
	CHECK(stepped && scene.m_world.removeArticulation(tree).isOk());
	bodyVelocity = body.getLinearVelocity();
	return true;
}

bool nativeDefaultsArchive()
{
	btPhysXArticulation tree, restored;
	CHECK(tree.initialize(71, true, slider(kLinkMass)).isOk());
	CHECK(tree.usesNativeJointDefaults() && !tree.getJointParameters(0));
	const btPhysXArticulationJointParameters* p = tree.getJointParameters(1);
	CHECK(p && p->m_frictionCoefficient == btScalar(.05));
	for (int axis = 0; axis < 6; ++axis) CHECK(p->m_axes[axis].m_maxVelocity == 100);
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointVelocity[0] = 140;
	CHECK(tree.setState(initial).isOk());
	btAlignedObjectArray<unsigned char> bytes, again;
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART5", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk() && restored.usesNativeJointDefaults());
	CHECK(restored.readBinary(&bytes[0], bytes.size() - 1).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	CHECK(restored.writeBinary(again).isOk() && again.size() == bytes.size());
	CHECK(std::memcmp(&bytes[0], &again[0], bytes.size()) == 0);
	const btPhysXArticulationTgsInput input = inputFor(tree, 0);
	btPhysXArticulationTgs tgs;
	CHECK(tgs.step(restored, kDt, input).isOk() && near(restored.getState().m_jointVelocity[0], 100));

	// Opting in or out invalidates a staged step and preserves world bindings.
	const uint64_t definition = tree.getDefinitionVersion();
	CHECK(tgs.begin(tree, kDt, input).isOk() && tgs.startIteration().isOk());
	tree.setUseNativeJointDefaults(false);
	CHECK(tree.getDefinitionVersion() == definition && tgs.endIteration().m_code == BT_CONSTRAINT_STALE_FRAME);
	tgs.cancel();
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART1", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk() && !restored.usesNativeJointDefaults());
	CHECK(!restored.getJointParameters(1));
	CHECK(tgs.step(restored, kDt, input).isOk() && near(restored.getState().m_jointVelocity[0], 140));
	std::cout << "native_archive=5 restored_cap=100 old_archive=1 restored_uncapped=140 stale_prepared_step=1\n";
	return true;
}

bool angularLimits()
{
	const struct { btConstraintArticulationJointType m_type; int m_component; } cases[] = {
		{BT_CONSTRAINT_ART_REVOLUTE, 2}, {BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED, 0},
		{BT_CONSTRAINT_ART_SPHERICAL, 0}, {BT_CONSTRAINT_ART_SPHERICAL, 1}, {BT_CONSTRAINT_ART_SPHERICAL, 2}
	};
	for (const auto& sample : cases)
	{
		const int component = sample.m_component;
		const btConstraintAxis axis = btConstraintAxis(BT_CONSTRAINT_TWIST + component);
		btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(kLinkMass);
		btPhysXArticulationLinkDesc& link = links[1];
		link.m_jointType = sample.m_type;
		link.m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LOCKED;
		link.m_inertia.setValue(2, 3, 4);
		if (sample.m_type == BT_CONSTRAINT_ART_SPHERICAL)
			for (int i = BT_CONSTRAINT_TWIST; i <= BT_CONSTRAINT_SWING2; ++i) link.m_motion[i] = BT_CONSTRAINT_FREE;
		link.m_motion[axis] = BT_CONSTRAINT_LIMITED;
		btPhysXArticulation tree;
		CHECK(tree.initialize(72, true, links).isOk());
		const btScalar center = sample.m_type == BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED ? btScalar(8) : btScalar(0);
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient = 0;
		p.m_axes[axis].m_lower = center - btScalar(.25);
		p.m_axes[axis].m_upper = center + btScalar(.25);
		CHECK(tree.setJointParameters(1, p).isOk());
		const int dof = tree.getDofIndex(1, axis);
		btPhysXArticulationTgs tgs;
		btPhysXArticulationTgsInput input = inputFor(tree, 1);
		input.m_positionIterations = 4;
		for (int sign = -1; sign <= 1; sign += 2)
		{
			const btScalar atStop = center + sign * btScalar(.25);
			btPhysXArticulationState initial = tree.getState();
			initial.m_jointPosition[dof] = atStop;
			initial.m_jointVelocity[dof] = btScalar(sign * 3);
			CHECK(tree.setState(initial).isOk() && tgs.step(tree, kDt, input).isOk());
			CHECK(near(tree.getState().m_jointVelocity[dof], 0) && near(tree.getState().m_jointPosition[dof], atStop));
			initial.m_jointVelocity[dof] = 0;
			CHECK(tree.setState(initial).isOk());
			btVector3 localPivot(0, 0, 0);
			localPivot[(component + 1) % 3] = 1;
			const btMatrix3x3& childBasis = tree.getLinkState(1)->m_comWorld.getBasis();
			const btVector3 tangent = childBasis.getColumn(component).cross(childBasis * localPivot);
			btVector3 bodyVelocity;
			CHECK(stepWithBullet(tree, input, 48, localPivot, tangent * btScalar(sign * 3), bodyVelocity));
			CHECK(near(bodyVelocity, kZero) && near(tree.getState().m_jointVelocity[dof], 0));
			CHECK(near(tree.getState().m_jointPosition[dof], atStop));
		}
	}
	std::cout << "two_sided_angular_limits=10 wrapped+unwrapped+spherical_xyz standalone_and_bullet=ok\n";
	return true;
}

bool scalarDrives(btConstraintArticulationJointType type)
{
	const bool angular = type != BT_CONSTRAINT_ART_PRISMATIC;
	const btConstraintAxis driveAxis = angular ? BT_CONSTRAINT_SWING2 : BT_CONSTRAINT_X;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(kLinkMass);
	links[1].m_jointType = type;
	links[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LOCKED;
	links[1].m_motion[driveAxis] = BT_CONSTRAINT_FREE;
	links[1].m_inertia.setValue(kLinkMass, kLinkMass, kLinkMass);
	// Unit radius at the initial pose converts the angular effort and speed
	// into the corresponding tangential impulse and velocity of the Bullet body.
	const btVector3 pivot = angular ? btVector3(0, -1, 0) : kZero;
	const btScalar inverseMass = 1 / kLinkMass;
	const btScalar combinedMass = kLinkMass + kBodyMass;
	for (int sample = 0; sample < 6; ++sample)
	{
		btPhysXArticulation tree;
		CHECK(tree.initialize(73, true, links).isOk());
		btPhysXArticulationTgsInput input = inputFor(tree, 1);
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient = 0;
		btPhysXArticulationJointAxisParameters& axis = p.m_axes[driveAxis];
		const bool forceDrive = sample == 0 || sample == 2;
		axis.m_driveType = forceDrive ? BT_PHYSX_ART_DRIVE_FORCE : BT_PHYSX_ART_DRIVE_ACCELERATION;
		axis.m_stiffness = 40;
		axis.m_damping = 3;
		axis.m_targetPosition = btScalar(.5);
		axis.m_targetVelocity = btScalar(.25);
		axis.m_maxForce = 1000;
		const btScalar implicitTerm = kDt * (kDt * axis.m_stiffness + axis.m_damping);
		const btScalar effort = axis.m_stiffness * axis.m_targetPosition + axis.m_damping * axis.m_targetVelocity;
		btScalar impulse = forceDrive ? kDt * effort / (1 + implicitTerm * inverseMass) :
			kLinkMass * kDt * effort / (1 + implicitTerm);
		if (sample == 2 || sample == 3)
		{
			input.m_driveLimitsAreForces = sample == 2;
			axis.m_maxForce = input.m_driveLimitsAreForces ? btScalar(12) : btScalar(.3);
			impulse = input.m_driveLimitsAreForces ? axis.m_maxForce * kDt : axis.m_maxForce;
		}
		if (sample >= 4)
		{
			btPhysXArticulationDriveEnvelope& envelope = axis.m_envelope;
			envelope.m_maxEffort = sample == 4 ? btScalar(100) : btScalar(5);
			envelope.m_maxActuatorVelocity = sample == 4 ? btScalar(.04) : btScalar(4);
			envelope.m_speedEffortGradient = btScalar(.001);
			envelope.m_velocityDependentResistance = sample == 4 ? btScalar(0) : btScalar(40);
			impulse = sample == 4 ? envelope.m_maxActuatorVelocity / (inverseMass + envelope.m_speedEffortGradient / kDt) :
				kDt * envelope.m_maxEffort / (1 + inverseMass * kDt * envelope.m_velocityDependentResistance);
		}
		if (sample % 2)
		{
			axis.m_targetPosition *= -1;
			axis.m_targetVelocity *= -1;
			impulse *= -1;
		}
		CHECK(tree.setJointParameters(1, p).isOk());
		btPhysXArticulation isolated = tree;
		btPhysXArticulationTgs tgs;
		CHECK(tgs.step(isolated, kDt, input).isOk());
		CHECK(near(isolated.getState().m_jointPosition[0], impulse * inverseMass * kDt));
		CHECK(near(isolated.getState().m_jointVelocity[0], impulse * inverseMass));
		btVector3 bodyVelocity;
		CHECK(stepWithBullet(tree, input, 32, pivot, kZero, bodyVelocity));
		CHECK(near(tree.getState().m_jointVelocity[0], impulse / combinedMass));
		CHECK(near(bodyVelocity, btVector3(impulse / combinedMass, 0, 0)));
		std::cout << "drive_joint_type=" << type << " drive_case=" << sample
			<< " expected_impulse=" << impulse << " bullet_vx=" << bodyVelocity.x() << '\n';
	}
	return true;
}

bool scalarDrives()
{
	return scalarDrives(BT_CONSTRAINT_ART_PRISMATIC) && scalarDrives(BT_CONSTRAINT_ART_REVOLUTE) &&
		scalarDrives(BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED);
}

bool sphericalDrive()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(kLinkMass);
	btPhysXArticulationLinkDesc& link = links[1];
	link.m_jointType = BT_CONSTRAINT_ART_SPHERICAL;
	link.m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LOCKED;
	link.m_inertia.setValue(2, 3, 4);
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient = 0;
	const btVector3 target(btScalar(.35), btScalar(-.25), btScalar(.4));
	const btScalar rotationErrorScale = 2 * btSin(target.length() / 2) / target.length();
	btVector3 isolatedSpeed(0, 0, 0);
	for (int i = 0; i < 3; ++i)
	{
		const int axis = BT_CONSTRAINT_TWIST + i;
		link.m_motion[axis] = BT_CONSTRAINT_FREE;
		btPhysXArticulationJointAxisParameters& drive = p.m_axes[axis];
		drive.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
		drive.m_targetPosition = target[i];
		drive.m_stiffness = 30 + 10 * i;
		drive.m_damping = 1 + i;
		drive.m_maxForce = 1000;
		isolatedSpeed[i] = kDt * drive.m_stiffness * target[i] * rotationErrorScale /
			(link.m_inertia[i] + kDt * (kDt * drive.m_stiffness + drive.m_damping));
	}
	btPhysXArticulation tree;
	CHECK(tree.initialize(74, true, links).isOk() && tree.setJointParameters(1, p).isOk());
	const btPhysXArticulationTgsInput input = inputFor(tree, 1);
	btPhysXArticulation isolated = tree;
	btPhysXArticulationTgs tgs;
	CHECK(tgs.step(isolated, kDt, input).isOk());
	for (int i = 0; i < 3; ++i) CHECK(near(isolated.getState().m_jointVelocity[i], isolatedSpeed[i]));
	const btVector3 arm(1, 1, 1);
	btMatrix3x3 loadedInertia;
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			loadedInertia[i][j] = (i == j ? link.m_inertia[i] + kBodyMass * arm.length2() : btScalar(0)) -
				kBodyMass * arm[i] * arm[j];
	const btVector3 expected = loadedInertia.inverse() * (link.m_inertia * isolatedSpeed);
	btVector3 bodyVelocity;
	CHECK(stepWithBullet(tree, input, 48, arm, kZero, bodyVelocity));
	for (int i = 0; i < 3; ++i)
	{
		CHECK(near(tree.getState().m_jointVelocity[i], expected[i]));
		CHECK(near(tree.getState().m_jointPosition[i], isolated.getState().m_jointPosition[i]));
	}
	CHECK(near(bodyVelocity, expected.cross(arm)));
	std::cout << "spherical_drive_xyz=" << expected.x() << ',' << expected.y() << ',' << expected.z()
		<< " verified_loaded_angular_inertia=1\n";
	return true;
}

bool friction()
{
	for (int sample = 0; sample < 3; ++sample)
	{
		btPhysXArticulation tree;
		CHECK(tree.initialize(75, true, slider(kLinkMass)).isOk());
		btPhysXArticulationTgsInput input = inputFor(tree, 1);
		btPhysXArticulationState initial = tree.getState();
		const btScalar speed = sample == 2 ? btScalar(.003) : btScalar(1);
		initial.m_jointVelocity[0] = speed;
		CHECK(tree.setState(initial).isOk());
		btScalar firstImpulse, isolatedSpeed, expectedBodySpeed, expectedLinkSpeed;
		if (sample == 0)
		{
			input.m_linkForces.resize(2);
			input.m_linkForces[1].setLinear(btVector3(0, -40, 0));
			firstImpulse = -btScalar(.05) * 40 * kDt;
			isolatedSpeed = speed + 2 * firstImpulse / kLinkMass;
			expectedBodySpeed = speed + firstImpulse / (kLinkMass + kBodyMass);
			expectedLinkSpeed = expectedBodySpeed + firstImpulse / kLinkMass;
		}
		else
		{
			btPhysXArticulationJointParameters p;
			btPhysXArticulationJointAxisParameters& axis = p.m_axes[BT_CONSTRAINT_X];
			axis.m_staticFrictionEffort = 22;
			axis.m_dynamicFrictionEffort = 15;
			axis.m_viscousFrictionCoefficient = 5;
			CHECK(tree.setJointParameters(1, p).isOk());
			const btScalar dynamicEffort = axis.m_dynamicFrictionEffort;
			const btScalar viscosity = axis.m_viscousFrictionCoefficient;
			firstImpulse = sample == 2 ? -kLinkMass * speed : -(dynamicEffort + viscosity * speed) * kDt;
			const btScalar firstSpeed = speed + firstImpulse / kLinkMass;
			const btScalar sharedSpeed = speed + firstImpulse / (kLinkMass + kBodyMass);
			isolatedSpeed = sample == 2 ? btScalar(0) : speed - (dynamicEffort + viscosity * firstSpeed) * kDt / kLinkMass;
			expectedBodySpeed = sample == 2 ? btScalar(0) : sharedSpeed;
			expectedLinkSpeed = sample == 2 ? btScalar(0) :
				sharedSpeed - ((dynamicEffort + viscosity * sharedSpeed) * kDt + firstImpulse) / kLinkMass;
		}
		btPhysXArticulation isolated = tree;
		btPhysXArticulationTgs tgs;
		CHECK(tgs.step(isolated, kDt, input).isOk());
		CHECK(near(isolated.getState().m_jointVelocity[0], isolatedSpeed));
		btVector3 bodyVelocity;
		CHECK(stepWithBullet(tree, input, sample == 2 ? 32 : 2, kZero, btVector3(speed, 0, 0), bodyVelocity));
		CHECK(near(bodyVelocity, btVector3(expectedBodySpeed, 0, 0)));
		CHECK(near(tree.getState().m_jointVelocity[0], expectedLinkSpeed));
		CHECK(near(tree.getState().m_jointPosition[0], (speed + firstImpulse / kLinkMass) * kDt));
		std::cout << "friction_case=" << sample << " isolated_vx=" << isolatedSpeed << " mixed_vx=" << bodyVelocity.x() << '\n';
	}
	return true;
}

bool velocityCap()
{
	for (int sign = -1; sign <= 1; sign += 2)
	{
		btPhysXArticulation tree;
		CHECK(tree.initialize(76, true, slider(kLinkMass)).isOk());
		btPhysXArticulationState initial = tree.getState();
		initial.m_jointVelocity[0] = btScalar(sign * 99);
		CHECK(tree.setState(initial).isOk());
		const btPhysXArticulationTgsInput input = inputFor(tree, 1);
		btPhysXArticulation legacy = tree;
		legacy.setUseNativeJointDefaults(false);
		const btVector3 incoming(btScalar(sign * 120), 0, 0);
		const btScalar uncapped = (kLinkMass * initial.m_jointVelocity[0] + kBodyMass * incoming.x()) / (kLinkMass + kBodyMass);
		btVector3 cappedVelocity, legacyVelocity;
		CHECK(stepWithBullet(legacy, input, 48, kZero, incoming, legacyVelocity));
		CHECK(near(legacyVelocity.x(), uncapped) && near(legacy.getState().m_jointVelocity[0], uncapped));
		CHECK(stepWithBullet(tree, input, 48, kZero, incoming, cappedVelocity));
		CHECK(near(cappedVelocity.x(), btScalar(sign * 100)) && near(tree.getState().m_jointVelocity[0], btScalar(sign * 100)));
		std::cout << "bullet_induced_vx=" << uncapped << " native_cap_vx=" << cappedVelocity.x() << '\n';
	}
	return true;
}

bool softMimic()
{
	const btScalar massA = 2, massB = 3;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(massA);
	links.resize(3);
	links[2] = links[1];
	links[2].m_mass = massB;
	btPhysXArticulation tree;
	CHECK(tree.initialize(77, true, links).isOk());
	btPhysXArticulationCouplings couplings;
	btPhysXArticulationMimicJoint mimic;
	mimic.m_a = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_X);
	mimic.m_b = btPhysXArticulationAxisRef(2, BT_CONSTRAINT_X);
	mimic.m_ratio = -1;
	mimic.m_offset = btScalar(.01);
	mimic.m_naturalFrequency = 4;
	mimic.m_dampingRatio = btScalar(.8);
	couplings.m_mimicJoints.push_back(mimic);
	CHECK(tree.setCouplings(couplings).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointPosition[0] = btScalar(.12);
	initial.m_jointPosition[1] = btScalar(.03);
	CHECK(tree.setState(initial).isOk());
	const btScalar response = 1 / massA + 1 / massB;
	const btScalar stiffness = mimic.m_naturalFrequency * mimic.m_naturalFrequency / response;
	const btScalar damping = 2 * mimic.m_naturalFrequency * mimic.m_dampingRatio / response;
	const btScalar positionError = initial.m_jointPosition[0] - initial.m_jointPosition[1] + mimic.m_offset;
	const btScalar implicitTerm = kDt * (kDt * stiffness + damping);
	const btPhysXArticulationTgsInput input = inputFor(tree, 1);
	for (int mixed = 0; mixed < 2; ++mixed)
	{
		CHECK(tree.setState(initial).isOk());
		const btScalar incoming = mixed ? btScalar(.9) : btScalar(0);
		const btScalar speedA = kBodyMass * incoming / (kBodyMass + massA);
		const btScalar impulse = -(kDt * stiffness * positionError + implicitTerm * speedA) / (1 + response * implicitTerm);
		const btScalar sharedSpeed = kBodyMass * incoming / (massA + massB + kBodyMass);
		btVector3 bodyVelocity;
		if (mixed)
		{
			CHECK(stepWithBullet(tree, input, 48, kZero, btVector3(incoming, 0, 0), bodyVelocity));
			CHECK(near(bodyVelocity, btVector3(sharedSpeed, 0, 0)));
		}
		else
		{
			btPhysXArticulationTgs tgs;
			CHECK(tgs.step(tree, kDt, input).isOk());
		}
		const btPhysXArticulationState& state = tree.getState();
		CHECK(near(state.m_jointPosition[0], initial.m_jointPosition[0] + kDt * (speedA + impulse / massA)));
		CHECK(near(state.m_jointPosition[1], initial.m_jointPosition[1] - kDt * impulse / massB));
		CHECK(near(state.m_jointVelocity[0], sharedSpeed) && near(state.m_jointVelocity[1], sharedSpeed));
		std::cout << "soft_mimic_mixed=" << mixed << " impulse=" << impulse << " shared_vx=" << sharedSpeed << '\n';
	}
	return true;
}

bool tendonBounds()
{
	const btScalar range[][2] = {{btScalar(.3), btScalar(.5)}, {btScalar(.1), btScalar(.15)}, {btScalar(.1), btScalar(.3)}};
	const btScalar initialPosition = btScalar(.2);
	const btScalar stiffness = 120;
	const btScalar bias = -kDt * stiffness / (1 + kDt * kDt * stiffness / kLinkMass);
	for (int spatial = 0; spatial < 2; ++spatial)
		for (const auto& bounds : range)
		{
			btPhysXArticulation tree;
			CHECK(tree.initialize(78, true, slider(kLinkMass)).isOk());
			btPhysXArticulationState initial = tree.getState();
			initial.m_jointPosition[0] = initialPosition;
			CHECK(tree.setState(initial).isOk());
			btPhysXArticulationCouplings couplings;
			btPhysXArticulationTendonLength length;
			length.m_lower = bounds[0];
			length.m_upper = bounds[1];
			if (spatial)
			{
				couplings.m_spatialTendons.emplace_back();
				btPhysXArticulationSpatialTendon& tendon = couplings.m_spatialTendons.back();
				tendon.m_spring.m_limitStiffness = stiffness;
				tendon.m_attachments.resize(2);
				tendon.m_attachments[1].m_parent = 0;
				tendon.m_attachments[1].m_link = 1;
				tendon.m_attachments[1].m_length = length;
			}
			else
			{
				couplings.m_fixedTendons.emplace_back();
				btPhysXArticulationFixedTendon& tendon = couplings.m_fixedTendons.back();
				tendon.m_spring.m_limitStiffness = stiffness;
				tendon.m_length = length;
				tendon.m_joints.resize(2);
				tendon.m_joints[1].m_parent = 0;
				tendon.m_joints[1].m_joint = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_X);
			}
			CHECK(tree.setCouplings(couplings).isOk());
			const btPhysXArticulationTgsInput input = inputFor(tree, 0);
			const btScalar impulse = bias * (initialPosition - btClamped(initialPosition, bounds[0], bounds[1]));
			const btScalar position = initialPosition + kDt * impulse / kLinkMass;
			const btScalar lateImpulse = bias * (position - btClamped(position, bounds[0], bounds[1]));
			btPhysXArticulation isolated = tree;
			btPhysXArticulationTgs tgs;
			CHECK(tgs.step(isolated, kDt, input).isOk());
			CHECK(near(isolated.getState().m_jointPosition[0], position));
			CHECK(near(isolated.getState().m_jointVelocity[0], impulse / kLinkMass));
			btVector3 bodyVelocity;
			CHECK(stepWithBullet(tree, input, 2, kZero, kZero, bodyVelocity));
			const btScalar sharedSpeed = impulse / (kLinkMass + kBodyMass);
			CHECK(near(bodyVelocity, btVector3(sharedSpeed, 0, 0)));
			CHECK(near(tree.getState().m_jointVelocity[0], sharedSpeed + lateImpulse / kLinkMass));
			std::cout << "tendon=" << (spatial ? "spatial" : "fixed") << " lower=" << bounds[0]
				<< " upper=" << bounds[1] << " bullet_vx=" << bodyVelocity.x() << '\n';
		}
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*test)(); } cases[] = {
		{"native_defaults_archive", nativeDefaultsArchive}, {"angular_limits", angularLimits},
		{"scalar_drives", scalarDrives}, {"spherical_drive", sphericalDrive}, {"friction", friction},
		{"velocity_cap", velocityCap}, {"soft_mimic", softMimic}, {"tendon_bounds", tendonBounds}
	};
	if (argc == 2)
		for (const auto& sample : cases)
			if (std::strcmp(argv[1], sample.name) == 0) return sample.test() ? 0 : 1;
	return 2;
}
