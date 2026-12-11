#include "articulation_state_fixture.h"
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointMotor.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodySphericalJointMotor.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include <cstring>
#include <iostream>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kTol = btScalar(3e-5);
const btVector3 kZero(0, 0, 0);
bool near(btScalar a, btScalar b) { return btFabs(a - b) < kTol; }
bool near(const btVector3& a, const btVector3& b) { return (a - b).length() < kTol; }
bool near(const btMatrix3x3& a, const btMatrix3x3& b)
{
	return near(a[0], b[0]) && near(a[1], b[1]) && near(a[2], b[2]);
}

btAlignedObjectArray<btPhysXArticulationLinkDesc> angularLink(btConstraintArticulationJointType type, int angularAxes)
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	links[1].m_jointType = type;
	links[1].m_mass = 2;
	links[1].m_inertia.setValue(2, 3, 4);
	for (int i = 0; i < 3; ++i)
		if ((1 << i) & angularAxes) links[1].m_motion[i + BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
	return links;
}

struct Scene
{
	btDefaultCollisionConfiguration m_config;
	btCollisionDispatcher m_dispatcher;
	btDbvtBroadphase m_broadphase;
	btPhysXArticulationConstraintSolver m_solver;
	btPhysXArticulationDynamicsWorld m_world;
	Scene() : m_dispatcher(&m_config), m_world(&m_dispatcher, &m_broadphase, m_solver, &m_config)
	{
		m_world.setGravity(kZero);
		m_world.getSolverInfo().m_erp = 0;
		m_world.getSolverInfo().m_erp2 = 0;
		m_world.getSolverInfo().m_numIterations = 1;
	}
	bool step(btScalar dt)
	{
		return m_world.stepSimulation(dt, 1, dt) == 1 && m_world.getArticulationStatus().isOk();
	}
};

bool revoluteWrap()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = angularLink(BT_CONSTRAINT_ART_REVOLUTE, 4);
	links.resize(3);
	links[2] = links[1];
	links[2].m_jointType = BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED;
	for (int sign = -1; sign <= 1; sign += 2)
	{
		btPhysXArticulation tree;
		CHECK(tree.initialize(1, true, links).isOk());
		btPhysXArticulationState state = tree.getState();
		for (int d = 0; d < 2; ++d)
		{
			state.m_jointPosition[d] = sign * (SIMD_2_PI - btScalar(.01));
			state.m_jointVelocity[d] = sign * btScalar(2);
		}
		CHECK(tree.setState(state).isOk());
		btPhysXArticulationTgs tgs;
		btPhysXArticulationTgsInput input;
		for (int i = 0; i < 18; ++i) CHECK(tgs.step(tree, btScalar(.25), input).isOk());
		CHECK(near(tree.getState().m_jointPosition[1], state.m_jointPosition[1] + sign * btScalar(9)));
		CHECK(near(tree.getState().m_jointPosition[1] - tree.getState().m_jointPosition[0], sign * 2 * SIMD_2_PI));
		CHECK(near(tree.getLinkState(1)->m_comWorld.getBasis(), tree.getLinkState(2)->m_comWorld.getBasis()));
	}
	std::cout << "wrapped_unwrapped_angle_difference=4*pi, both_signs=1\n";
	return true;
}

bool sphericalPosition()
{
	for (int mask = 1; mask < 8; ++mask)
	{
		btAlignedObjectArray<btPhysXArticulationLinkDesc> links = angularLink(BT_CONSTRAINT_ART_SPHERICAL, mask);
		links[1].m_inertia.setValue(2, 2, 2);
		btPhysXArticulation tree;
		CHECK(tree.initialize(1, true, links).isOk());
		btPhysXArticulationState state = tree.getState();
		for (int d = 0; d < tree.getDofCount(); ++d)
		{
			state.m_jointPosition[d] = btScalar(0.31 + 0.19 * d);
			state.m_jointVelocity[d] = btScalar(0.8 - 1.03 * d);
		}
		CHECK(tree.setState(state).isOk());
		const btVector3 angular = tree.getLinkState(1)->m_angularVelocity;
		const btQuaternion start = tree.getLinkState(1)->m_comWorld.getRotation();
		const btScalar dt = btScalar(.18);
		const btMatrix3x3 expected(btQuaternion(angular, dt * angular.length()) * start);
		btPhysXArticulationTgs tgs;
		CHECK(tgs.step(tree, dt, btPhysXArticulationTgsInput()).isOk());
		CHECK(near(tree.getLinkState(1)->m_comWorld.getBasis(), expected));
		if (tree.getDofCount() == 2)
			CHECK(tree.getState().m_sphericalPositionResidual[1].length() > btScalar(0.01));
	}
	std::cout << "spherical_active_masks=7 partial_pose_retained=1\n";
	return true;
}

bool jointInertia()
{
	for (int mask = 1; mask < 8; ++mask)
	{
		btAlignedObjectArray<btPhysXArticulationLinkDesc> links = angularLink(BT_CONSTRAINT_ART_SPHERICAL, mask);
		const btVector3 offset(1, -.5, .25);
		links[1].m_childPose.getOrigin() = -offset;
		btPhysXArticulation tree;
		CHECK(tree.initialize(1, true, links).isOk());
		btAlignedObjectArray<btScalar> armature, efforts;
		btAlignedObjectArray<btSpatialForceVector> impulses;
		impulses.resize(2);
		const btVector3 force(.8, .31, -2.1);
		const btVector3 torque(-.2, .7, .5);
		impulses[1].setVector(torque, force);
		const btVector3 moment = torque + offset.cross(force);
		btMatrix3x3 effective = btMatrix3x3::getIdentity();
		btVector3 rhs(0, 0, 0);
		for (int d = 0; d < tree.getDofCount(); ++d)
		{
			const int axis = tree.getDof(d)->m_axis - BT_CONSTRAINT_TWIST;
			efforts.push_back(btScalar(.2 - .3 * d));
			armature.push_back(btScalar(.3 + .6 * d));
			rhs[d] = moment[axis] + efforts[d];
			for (int e = 0; e < tree.getDofCount(); ++e)
			{
				const int other = tree.getDof(e)->m_axis - BT_CONSTRAINT_TWIST;
				effective[d][e] = -links[1].m_mass * offset[axis] * offset[other];
				if (d == e)
					effective[d][e] += links[1].m_mass * offset.length2() + links[1].m_inertia[axis] + armature[d];
			}
		}
		const btVector3 expected = effective.inverse() * rhs;
		btPhysXArticulationResponse response;
		btPhysXArticulationVelocityDelta delta;
		CHECK(response.prepare(tree, armature).isOk());
		CHECK(response.computeImpulseResponse(impulses, efforts, delta).isOk());
		btVector3 angular(0, 0, 0);
		for (int d = 0; d < tree.getDofCount(); ++d)
		{
			const int axis = tree.getDof(d)->m_axis - BT_CONSTRAINT_TWIST;
			angular[axis] = expected[d];
			CHECK(near(delta.m_joints[d], expected[d]));
		}
		CHECK(near(delta.m_links[1].getAngular(), angular) && near(delta.m_links[1].getLinear(), angular.cross(offset)));
	}
	std::cout << "analytical_joint_inertia_masks=7\n";
	return true;
}

bool archiveAndFrames()
{
	using namespace ArticulationStateFixture;
	btPhysXArticulation tree, restored;
	tree.setUseNativeJointDefaults(false);
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> links = rotationalBranch();
	const btPhysXArticulationState state = rotationalState(true, 2);
	CHECK(tree.initialize(41, false, links, &state).isOk());
	CHECK(tree.getDofCount() == 9 && tree.getDofIndex(5, BT_CONSTRAINT_SWING1) == -1);
	btAlignedObjectArray<unsigned char> bytes;
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART1", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk());
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	input.m_gravity.setValue(.2, -1, .1);
	CHECK(tgs.step(tree, btScalar(1. / 60), input).isOk());
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART2", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(!restored.usesNativeJointDefaults());
	CHECK(restored.readBinary(&bytes[0], bytes.size() - 1).m_code == BT_CONSTRAINT_INVALID_FORMAT);
	btPhysXArticulationState invalidState = tree.getState();
	invalidState.m_sphericalPositionResidual[5][0] = btScalar(.3);
	CHECK(tree.setState(invalidState).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	invalidState = tree.getState();
	invalidState.m_jointPosition[tree.getDofIndex(5, BT_CONSTRAINT_TWIST)] = 4;
	CHECK(tree.setState(invalidState).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	for (int i = 0; i < 12; ++i)
	{
		CHECK(tgs.step(tree, btScalar(1. / 120), input).isOk());
		CHECK(tgs.step(restored, btScalar(1. / 120), input).isOk());
	}
	btConstraintCoordinateState coordinates;
	CHECK(tree.read(btConstraintObjectRef(tree.getId(), BT_CONSTRAINT_MULTIBODY_LINK, 4), coordinates).isOk());
	CHECK(coordinates.m_position.size() == 2 && coordinates.m_velocity.size() == 2);
	Scene scene;
	CHECK(scene.m_world.addArticulation(tree, input, false).isOk());
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	CHECK(view->getNumDofs() == tree.getDofCount());
	view->addJointTorqueMultiDof(4, 1, btScalar(.7));
	btPhysXArticulationTgsInput reference = input;
	reference.m_jointForces.resize(tree.getDofCount(), btScalar(0));
	reference.m_jointForces[tree.getDofIndex(5, BT_CONSTRAINT_SWING2)] = btScalar(.7);
	const btScalar dt = btScalar(1. / 60);
	CHECK(scene.step(dt) && tgs.step(restored, dt, reference).isOk());
	for (int d = 0; d < tree.getDofCount(); ++d)
		CHECK(near(tree.getState().m_jointVelocity[d], restored.getState().m_jointVelocity[d]));
	const btVector3 local(.16, .18, .51);
	btAlignedObjectArray<btScalar> jacobian, scratchScalars;
	btAlignedObjectArray<btVector3> scratchVectors;
	btAlignedObjectArray<btMatrix3x3> scratchMatrices;
	jacobian.resize(tree.getDofCount() + 6);
	const btVector3 normal(.3, -.4, .8);
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkState& link = *tree.getLinkState(i);
		const btVector3 worldAnchor = link.m_comWorld * local;
		CHECK(near(worldAnchor, view->localPosToWorld(i - 1, local)));
		CHECK(near(link.m_comWorld.getBasis(), restored.getLinkState(i)->m_comWorld.getBasis()));
		CHECK(near(link.m_angularVelocity, restored.getLinkState(i)->m_angularVelocity));
		view->fillConstraintJacobianMultiDof(i - 1, worldAnchor, normal, normal,
			&jacobian[0], scratchScalars, scratchVectors, scratchMatrices);
		btScalar measured = 0;
		for (int d = 0; d < jacobian.size(); ++d) measured += jacobian[d] * view->getVelocityVector()[d];
		const btVector3 pointVelocity = link.m_linearVelocity + link.m_angularVelocity.cross(worldAnchor - link.m_comWorld.getOrigin());
		CHECK(near(measured, normal.dot(pointVelocity + link.m_angularVelocity)));
	}
	tree.setUseNativeJointDefaults(true);
	const btAlignedObjectArray<btVector3>& residual = tree.getState().m_sphericalPositionResidual;
	CHECK(residual.size() == tree.getLinkCount() && residual[5].length2() > 0);
	CHECK(tree.writeBinary(bytes).isOk() && std::memcmp(&bytes[0], "BTPXART5", 8) == 0);
	CHECK(restored.readBinary(&bytes[0], bytes.size()).isOk() && restored.usesNativeJointDefaults());
	for (int i = 0; i < residual.size(); ++i)
		CHECK(near(restored.getState().m_sphericalPositionResidual[i], residual[i]));
	CHECK(tgs.step(tree, dt, input).isOk() && tgs.step(restored, dt, input).isOk());
	btAlignedObjectArray<unsigned char> again;
	CHECK(tree.writeBinary(bytes).isOk() && restored.writeBinary(again).isOk() && bytes.size() == again.size());
	CHECK(std::memcmp(&bytes[0], &again[0], bytes.size()) == 0);
	std::cout << "archive_v1_v2_v5=ok links=8 packed_dofs=9 partial_spherical_continuation=ok\n";
	return true;
}

bool hybridRows()
{
	btSphereShape shape(btScalar(.2));
	btRigidBody body(1, 0, &shape, btVector3(1, 1, 1));
	body.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, 1, 0)));
	btPhysXArticulation tree;
	tree.setUseNativeJointDefaults(false);  // Frictionless impulse projection.
	CHECK(tree.initialize(1, true, angularLink(BT_CONSTRAINT_ART_SPHERICAL, 5)).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = btScalar(1.5);
	state.m_jointVelocity[1] = 2;
	CHECK(tree.setState(state).isOk());
	Scene scene;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	btMultiBodySphericalJointMotor nativeMotor(view, 0, 1);
	scene.m_world.addMultiBodyConstraint(&nativeMotor);
	CHECK(scene.m_world.getArticulationStatus().m_code == BT_CONSTRAINT_UNSUPPORTED);
	btMultiBodyJointMotor scalarMotor(view, 0, 0, 1);
	scene.m_world.addMultiBodyConstraint(&scalarMotor);
	CHECK(scene.m_world.getArticulationStatus().m_code == BT_CONSTRAINT_UNSUPPORTED);
	CHECK(scene.m_world.getNumMultiBodyConstraints() == 0);
	btPhysXArticulation limited;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = angularLink(BT_CONSTRAINT_ART_SPHERICAL, 5);
	links[1].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_LIMITED;
	CHECK(limited.initialize(50, true, links).isOk());
	CHECK(scene.m_world.addArticulation(limited).isOk());
	CHECK(scene.m_world.removeArticulation(limited).isOk());
	btPhysXArticulationTgs tgs;
	CHECK(tgs.step(limited, btScalar(1. / 60), btPhysXArticulationTgsInput()).isOk());
	btMultiBodyPoint2Point joint(view, 0, &body, btVector3(0, 1, 0), kZero);
	scene.m_world.addMultiBodyConstraint(&joint);
	const bool stepped = scene.step(btScalar(1. / 60));
	scene.m_world.removeMultiBodyConstraint(&joint);
	CHECK(stepped);
	CHECK(near(body.getLinearVelocity(), btVector3(-1.6, 0, 1)));
	CHECK(near(tree.getState().m_jointVelocity[0], 1) && near(tree.getState().m_jointVelocity[1], btScalar(1.6)));
	std::cout << "spherical_hybrid_angular_velocities=1,1.6 rigid_velocity=-1.6,0,1\n";
	return true;
}

bool hybridContact()
{
	const btConstraintArticulationJointType types[] = {BT_CONSTRAINT_ART_REVOLUTE, BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED,
		BT_CONSTRAINT_ART_SPHERICAL};
	for (int i = 0; i < 3; ++i)
	{
		btSphereShape shape(btScalar(.5));
		btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
		body.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(), btVector3(-.999, .5, 0)));
		body.setFriction(0);
		btPhysXArticulation tree;
		tree.setUseNativeJointDefaults(false);  // Frictionless inbound joint.
		btAlignedObjectArray<btPhysXArticulationLinkDesc> links = angularLink(types[i], i == 2 ? 7 : 4);
		links[1].m_childPose.getOrigin().setY(btScalar(-.5));
		links[1].m_inertia.setZ(3);
		CHECK(tree.initialize(1, true, links).isOk());
		btPhysXArticulationState state = tree.getState();
		const int axis = tree.getDofIndex(1, BT_CONSTRAINT_SWING2);
		state.m_jointVelocity[axis] = 2;
		CHECK(tree.setState(state).isOk());
		Scene scene;
		CHECK(scene.m_world.addArticulation(tree).isOk());
		CHECK(scene.m_world.setLinkCollisionShape(tree, 1, &shape).isOk());
		scene.m_world.addRigidBody(&body);
		CHECK(scene.step(btScalar(1. / 60)));
		CHECK(scene.m_dispatcher.getNumManifolds() == 1);
		const btPersistentManifold& manifold = *scene.m_dispatcher.getManifoldByIndexInternal(0);
		CHECK(manifold.getNumContacts() == 1 && near(manifold.getContactPoint(0).m_appliedImpulse, btScalar(1.75)));
		CHECK(near(body.getLinearVelocity().x(), btScalar(-.875)));
		CHECK(near(tree.getState().m_jointVelocity[axis], btScalar(1.75)));
	}
	std::cout << "all_three_types_contact_impulse=1.75\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*test)(); } cases[] = {
		{"revolute_wrap", revoluteWrap}, {"spherical_position", sphericalPosition}, {"joint_inertia", jointInertia},
		{"state_archive", archiveAndFrames}, {"hybrid_rows", hybridRows}, {"hybrid_contact", hybridContact}
	};
	if (argc == 2)
		for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
			if (std::strcmp(argv[1], cases[i].name) == 0) return cases[i].test() ? 0 : 1;
	return 2;
}
