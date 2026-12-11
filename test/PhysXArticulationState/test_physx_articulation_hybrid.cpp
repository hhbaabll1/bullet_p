#include "articulation_hybrid_fixture.h"
#include "articulation_state_fixture.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "LinearMath/btDefaultMotionState.h"
#include "LinearMath/btSerializer.h"
#include <cstring>
#include <iostream>
#include <memory>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
using namespace ArticulationHybridFixture;
using ArticulationStateFixture::slider;
const btScalar kTolerance = btScalar(2e-5);
bool near(btScalar a, btScalar b) { return btFabs(a - b) < kTolerance; }
bool near(const btVector3& a, const btVector3& b) { return (a - b).length() < kTolerance; }

bool rigidJointWarmStart()
{
	btSphereShape shape(btScalar(0.2));
	btRigidBody body(5, 0, &shape, btVector3(1, 1, 1));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(3);
	links.resize(3);
	links[2].m_parentIndex = 1;
	links[2].m_mass = 5;
	CHECK(tree.initialize(1, true, links).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = 3;
	CHECK(tree.setState(state).isOk());

	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	btPhysXArticulationTgsInput input;
	input.m_armature.push_back(2);
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	CHECK(view && view->getNumDofs() == 1 && scene.m_world.getNumMultibodies() == 0);
	// A constraint can use a link without a collision shape.
	joint.reset(new btMultiBodyPoint2Point(view, 1, &body, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	scene.m_world.getSolverInfo().m_solverMode |= SOLVER_USE_ARTICULATED_WARMSTARTING;
	scene.m_world.getSolverInfo().m_articulatedWarmstartingFactor = btScalar(0.8);
	CHECK(scene.step());
	const btScalar initialImpulse = btFabs(joint->getAppliedImpulse(0));
	CHECK(near(initialImpulse, 10));
	CHECK(near(tree.getState().m_jointVelocity[0], 2));
	CHECK(near(tree.getState().m_jointPosition[0], 2 * kDt));
	CHECK(near(body.getLinearVelocity().x(), 2));
	CHECK(near(tree.getLinkState(2)->m_linearVelocity.x(), 2));
	CHECK(near(view->getJointVel(0), 2));

	// Reverse the pair with a load on the Bullet end and reuse the cached row.
	body.applyCentralForce(btVector3(-60 / kDt, 0, 0));
	CHECK(scene.step());
	CHECK(near(tree.getState().m_jointVelocity[0], -2));
	CHECK(near(tree.getState().m_jointPosition[0], 0));
	CHECK(near(body.getLinearVelocity().x(), -2));
	CHECK(near(btFabs(joint->getAppliedImpulse(0)), 40));
	std::cout << "armature_effective_mass=10 first_impulse=" << initialImpulse
			  << " reversed_velocity=" << body.getLinearVelocity().x() << '\n';
	return true;
}

bool substepLoads()
{
	btSphereShape shape(btScalar(0.2));
	btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
	btPhysXArticulation tree;
	CHECK(tree.initialize(1, true, slider(4)).isOk());
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 4;
	input.m_velocityIterations = 1;
	input.m_externalForcesEveryPositionIteration = true;
	input.m_jointForces.push_back(12);
	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 7;
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	view->addJointTorque(0, 6);
	joint.reset(new btMultiBodyPoint2Point(view, 0, &body, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	CHECK(scene.step());
	const btScalar position = 3 * kDt * kDt * btScalar(10. / 16);
	CHECK(near(tree.getState().m_jointPosition[0], position));
	CHECK(near(tree.getState().m_jointVelocity[0], 3 * kDt));
	CHECK(near(body.getLinearVelocity().x(), 3 * kDt));
	CHECK(view->getJointTorque(0) == 0);
	CHECK(scene.step());
	CHECK(near(tree.getState().m_jointVelocity[0], 5 * kDt));
	CHECK(near(body.getLinearVelocity().x(), 5 * kDt));
	std::cout << "position_substeps=4 bullet_sweeps=7 first_q=" << position
			  << " second_velocity=" << body.getLinearVelocity().x() << '\n';
	return true;
}

bool lockedRigidAxis()
{
	btSphereShape shape(btScalar(0.5));
	btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
	body.setLinearFactor(btVector3(0, 1, 1));
	btPhysXArticulation tree;
	CHECK(tree.initialize(1, true, slider(4)).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = 3;
	CHECK(tree.setState(state).isOk());
	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	scene.m_world.addRigidBody(&body);
	joint.reset(new btMultiBodyPoint2Point(scene.m_world.getArticulationView(tree), 0, &body, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	CHECK(scene.step());
	CHECK(near(tree.getState().m_jointVelocity[0], 0) && near(body.getLinearVelocity().x(), 0));
	CHECK(near(btFabs(joint->getAppliedImpulse(0)), 12));
	scene.m_world.removeMultiBodyConstraint(joint.get());

	CHECK(tree.setState(state).isOk());
	setRigidPose(body, btVector3(btScalar(0.999), 0, 0));
	CHECK(scene.m_world.setLinkCollisionShape(tree, 1, &shape).isOk());
	CHECK(scene.step());
	CHECK(near(tree.getState().m_jointVelocity[0], 0) && near(body.getLinearVelocity().x(), 0));
	CHECK(scene.m_dispatcher.getNumManifolds() == 1);
	CHECK(near(scene.m_dispatcher.getManifoldByIndexInternal(0)->getContactPoint(0).m_appliedImpulse, 12));
	std::cout << "locked_rigid_axis_joint_impulse=12 locked_rigid_axis_contact_impulse=12\n";
	return true;
}

bool differentTreeSchedules()
{
	btPhysXArticulation fast, slow;
	CHECK(fast.initialize(1, true, slider(2)).isOk());
	CHECK(slow.initialize(2, true, slider(2)).isOk());
	btPhysXArticulationTgsInput fastInput, slowInput;
	fastInput.m_positionIterations = 1;
	fastInput.m_velocityIterations = 0;
	slowInput.m_positionIterations = 4;
	slowInput.m_externalForcesEveryPositionIteration = true;
	slowInput.m_jointForces.push_back(12);

	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 5;
	CHECK(scene.m_world.addArticulation(fast, fastInput).isOk() && scene.m_world.addArticulation(slow, slowInput).isOk());
	joint.reset(new btMultiBodyPoint2Point(scene.m_world.getArticulationView(fast), 0,
		scene.m_world.getArticulationView(slow), 0, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	CHECK(scene.step());
	CHECK(near(fast.getState().m_jointPosition[0], btScalar(0.75) * kDt * kDt));
	CHECK(near(slow.getState().m_jointPosition[0], btScalar(1.875) * kDt * kDt));
	CHECK(near(fast.getState().m_jointVelocity[0], 3 * kDt));
	CHECK(near(slow.getState().m_jointVelocity[0], 3 * kDt));
	std::cout << "fast_q=" << fast.getState().m_jointPosition[0] << " slow_q=" << slow.getState().m_jointPosition[0]
			  << " shared_velocity=" << fast.getState().m_jointVelocity[0] << '\n';
	return true;
}

bool staticAndKinematicEndpoints()
{
	btSphereShape shape(btScalar(0.2));
	btRigidBody anchor(0, 0, &shape);
	btDefaultMotionState motionState;
	btRigidBody platform(0, &motionState, &shape);
	platform.setCollisionFlags(platform.getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
	platform.setActivationState(DISABLE_DEACTIVATION);
	btPhysXArticulation tree;
	CHECK(tree.initialize(1, true, slider(4)).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = 3;
	CHECK(tree.setState(state).isOk());

	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	scene.m_world.addRigidBody(&anchor, btBroadphaseProxy::StaticFilter, 0);
	scene.m_world.addRigidBody(&platform, btBroadphaseProxy::KinematicFilter, 0);
	CHECK(scene.m_world.addArticulation(tree).isOk());
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	joint.reset(new btMultiBodyPoint2Point(view, 0, &anchor, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	CHECK(scene.step());
	CHECK(near(btFabs(joint->getAppliedImpulse(0)), 12));
	CHECK(near(tree.getState().m_jointVelocity[0], 0));
	scene.m_world.removeMultiBodyConstraint(joint.get());

	joint.reset(new btMultiBodyPoint2Point(view, 0, &platform, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	motionState.m_graphicsWorldTrans.getOrigin().setX(btScalar(1.5) * kDt);
	CHECK(scene.step());
	CHECK(near(platform.getLinearVelocity().x(), btScalar(1.5)));
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar(1.5)));
	CHECK(near(btFabs(joint->getAppliedImpulse(0)), 6));
	std::cout << "static_anchor_impulse=12 kinematic_target_velocity=" << tree.getState().m_jointVelocity[0] << '\n';
	return true;
}

bool sameTreeRow()
{
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(2);
	links.resize(3);
	links[2] = links[1];
	links[2].m_parentIndex = 1;
	links[2].m_mass = 3;
	CHECK(tree.initialize(1, true, links).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = 1;
	state.m_jointVelocity[1] = 2;
	CHECK(tree.setState(state).isOk());

	std::unique_ptr<btMultiBodyPoint2Point> joint;
	Scene scene;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	joint.reset(new btMultiBodyPoint2Point(view, 0, view, 1, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(joint.get());
	CHECK(scene.step());
	// For M = [5 3; 3 3], J = [0 1], the joint impulse is -2.4.
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar(2.2)));
	CHECK(near(tree.getState().m_jointVelocity[1], 0));
	CHECK(near(btFabs(joint->getAppliedImpulse(0)), btScalar(2.4)));
	CHECK(near(2 * tree.getLinkState(1)->m_linearVelocity.x() + 3 * tree.getLinkState(2)->m_linearVelocity.x(), 11));
	std::cout << "same_tree_impulse=" << btFabs(joint->getAppliedImpulse(0)) << " tree_momentum=11\n";
	return true;
}

bool normalAndFrictionContact()
{
	btSphereShape shape(btScalar(0.5));
	btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
	setRigidPose(body, btVector3(btScalar(0.999), 0, 0));
	body.setFriction(btScalar(0.8));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[0].m_mass = 3;
	links[1].m_parentIndex = 0;
	links[1].m_mass = 2;
	CHECK(tree.initialize(1, false, links).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_rootLinearVelocity.setValue(3, 2, 0);
	CHECK(tree.setState(state).isOk());
	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 10;
	scene.m_world.getSolverInfo().m_solverMode |= SOLVER_USE_ARTICULATED_WARMSTARTING;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	CHECK(scene.m_world.setLinkCollisionShape(tree, 1, &shape).isOk());
	btMultiBodyLinkCollider* collider = scene.m_world.getLinkCollider(tree, 1);
	collider->setFriction(btScalar(0.8));
	scene.m_world.addRigidBody(&body);
	CHECK(scene.step());
	CHECK(scene.m_dispatcher.getNumManifolds() == 1);
	const btPersistentManifold* manifold = scene.m_dispatcher.getManifoldByIndexInternal(0);
	CHECK(manifold->getNumContacts() == 1);
	const btManifoldPoint& point = manifold->getContactPoint(0);
	const btScalar expectedNormalImpulse = btScalar(30. / 7);
	CHECK(near(point.m_appliedImpulse, expectedNormalImpulse));
	const btScalar lateralImpulse = btFabs(point.m_appliedImpulseLateral1) + btFabs(point.m_appliedImpulseLateral2);
	CHECK(lateralImpulse > btScalar(0.1));
	CHECK(near(body.getLinearVelocity().x(), btScalar(15. / 7)));
	CHECK(body.getLinearVelocity().y() > btScalar(0.1));
	CHECK(tree.getState().m_rootLinearVelocity.y() < btScalar(1.99));
	CHECK(near(5 * tree.getState().m_rootLinearVelocity + 2 * body.getLinearVelocity(), btVector3(15, 10, 0)));
	CHECK(tree.getState().m_rootAngularVelocity.length() > btScalar(0.1) && body.getAngularVelocity().length() > btScalar(0.1));
	CHECK(near(collider->getWorldTransform().getOrigin(), tree.getLinkState(1)->m_comWorld.getOrigin()));
	std::cout << "normal_impulse=" << point.m_appliedImpulse << " friction_impulse=" << lateralImpulse
			  << " total_linear_momentum=" << (5 * tree.getState().m_rootLinearVelocity + 2 * body.getLinearVelocity()).length() << '\n';
	CHECK(scene.m_world.setLinkCollisionShape(tree, 1, 0).isOk());
	CHECK(scene.m_dispatcher.getNumManifolds() == 0);
	return true;
}

bool sameTreeContact()
{
	btSphereShape shape(btScalar(0.5));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(2);
	links.resize(3);
	links[2] = links[1];
	links[2].m_parentIndex = 1;
	links[2].m_mass = 3;
	links[2].m_parentPose.getOrigin().setX(btScalar(0.999));
	CHECK(tree.initialize(1, true, links).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_jointVelocity[0] = 1;
	state.m_jointVelocity[1] = -2;
	CHECK(tree.setState(state).isOk());
	Scene scene;
	scene.m_world.getSolverInfo().m_reportSolverAnalytics = 1;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	scene.m_world.getArticulationView(tree)->setHasSelfCollision(true);
	CHECK(scene.m_world.setLinkCollisionShape(tree, 1, &shape).isOk());
	CHECK(scene.m_world.setLinkCollisionShape(tree, 2, &shape).isOk());
	CHECK(scene.step());
	CHECK(scene.m_dispatcher.getNumManifolds() == 1);
	const btManifoldPoint& point = scene.m_dispatcher.getManifoldByIndexInternal(0)->getContactPoint(0);
	CHECK(near(point.m_appliedImpulse, btScalar(2.4)));
	CHECK(near(point.m_appliedImpulseLateral1, 0) && near(point.m_appliedImpulseLateral2, 0));
	CHECK(near(tree.getState().m_jointVelocity[0], btScalar(-0.2)) && near(tree.getState().m_jointVelocity[1], 0));
	btAlignedObjectArray<btSolverAnalyticsData> analytics;
	scene.m_world.getAnalyticsData(analytics);
	CHECK(analytics.size() == 1 && btConstraintScalarFinite(analytics[0].m_remainingLeastSquaresResidual));
	std::cout << "same_tree_contact_impulse=" << point.m_appliedImpulse << " degenerate_tangents=2\n";
	return true;
}

bool nativeCoexistence()
{
	btSphereShape shape(btScalar(0.2));
	btRigidBody body(1, 0, &shape, btVector3(1, 1, 1));
	setRigidPose(body, btVector3(0, 10, 0));
	body.setLinearVelocity(btVector3(3, 0, 0));
	btPoint2PointConstraint ordinary(body, kZero);
	btEmptyShape empty;
	btMultiBody native(0, 2, btVector3(1, 1, 1), false, false);
	native.finalizeMultiDof();
	native.setLinearDamping(0);
	native.setAngularDamping(0);
	btMultiBodyLinkCollider nativeCollider(&native, -1);
	nativeCollider.setWorldTransform(btTransform::getIdentity());
	nativeCollider.setCollisionShape(&empty);
	native.setBaseCollider(&nativeCollider);
	btPhysXArticulation first, second;
	CHECK(first.initialize(1, true, slider(3)).isOk());
	btAlignedObjectArray<btPhysXArticulationLinkDesc> root;
	root.resize(1);
	root[0].m_mass = 4;
	CHECK(second.initialize(2, false, root).isOk());
	btPhysXArticulationState state = first.getState();
	state.m_jointVelocity[0] = 3;
	CHECK(first.setState(state).isOk());

	std::unique_ptr<btMultiBodyPoint2Point> pair, nativeJoint;
	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 32;
	scene.m_world.addMultiBody(&native);
	scene.m_world.addCollisionObject(&nativeCollider, btBroadphaseProxy::DefaultFilter, 0);
	scene.m_world.addRigidBody(&body);
	scene.m_world.addConstraint(&ordinary);
	CHECK(scene.m_world.addArticulation(first).isOk() && scene.m_world.addArticulation(second).isOk());
	btMultiBody* firstView = scene.m_world.getArticulationView(first);
	btMultiBody* secondView = scene.m_world.getArticulationView(second);
	scene.m_world.addMultiBody(firstView);
	CHECK(scene.m_world.getNumMultibodies() == 1);
	pair.reset(new btMultiBodyPoint2Point(firstView, 0, secondView, -1, kZero, kZero));
	nativeJoint.reset(new btMultiBodyPoint2Point(secondView, -1, &native, -1, kZero, kZero));
	scene.m_world.addMultiBodyConstraint(pair.get());
	scene.m_world.addMultiBodyConstraint(nativeJoint.get());
	CHECK(scene.step());
	CHECK(near(native.getBaseVel().x(), 1) && near(native.getBasePos().x(), kDt));
	CHECK(near(first.getState().m_jointVelocity[0], 1));
	CHECK(near(second.getState().m_rootLinearVelocity.x(), 1));
	CHECK(near(body.getLinearVelocity().x(), 0));
	CHECK(scene.m_world.removeArticulation(second).isOk());
	CHECK(scene.m_world.getNumMultiBodyConstraints() == 0 && scene.m_world.getNumConstraints() == 1);
	CHECK(scene.m_world.removeArticulation(first).isOk() && scene.m_world.getNumCollisionObjects() == 2);
	CHECK(scene.step());
	std::cout << "native_multibody_velocity=" << native.getBaseVel().x() << " detached_multibody_constraints=2\n";
	return true;
}

bool internalRows()
{
	btSphereShape shape(btScalar(0.1));
	btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
	body.setLinearVelocity(btVector3(3, 0, 0));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(4);
	links[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LIMITED;
	CHECK(tree.initialize(3, true, links).isOk());
	btPhysXArticulationJointParameters p;
	p.m_frictionCoefficient = 0;
	btPhysXArticulationJointAxisParameters& x = p.m_axes[BT_CONSTRAINT_X];
	x.m_lower = btScalar(-0.5);
	x.m_upper = 0;
	CHECK(tree.setJointParameters(1, p).isOk());
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 2;
	input.m_velocityIterations = 1;
	input.m_linkCfmScales.resize(2, btScalar(0));
	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 12;
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	btMultiBodyPoint2Point joint(view, 0, &body, kZero, kZero);
	scene.m_world.addMultiBodyConstraint(&joint);
	CHECK(scene.step());
	const btScalar stopped = body.getLinearVelocity().x();
	CHECK(stopped > 0 && stopped < btScalar(1e-5));
	CHECK(near(tree.getState().m_jointPosition[0], 0) && near(tree.getState().m_jointVelocity[0], 0));
	CHECK(near(view->getJointVel(0), 0));

	// Edit the target and friction between steps while the same Bullet row stays bound.
	x.m_upper = btScalar(0.5);
	x.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
	x.m_stiffness = 60;
	x.m_targetPosition = btScalar(0.1);
	x.m_maxForce = 100;
	x.m_staticFrictionEffort = btScalar(0.08);
	x.m_dynamicFrictionEffort = btScalar(0.04);
	x.m_viscousFrictionCoefficient = btScalar(0.1);
	CHECK(tree.setJointParameters(1, p).isOk());
	btPhysXArticulation isolated(tree);
	btPhysXArticulationTgs tgs;
	CHECK(tgs.step(isolated, kDt, input).isOk());
	CHECK(scene.step());
	const btScalar driven = tree.getState().m_jointVelocity[0];
	CHECK(driven > 0 && driven < isolated.getState().m_jointVelocity[0]);
	CHECK(near(body.getLinearVelocity().x(), driven) && near(view->getJointVel(0), driven));
	CHECK(tree.getState().m_jointPosition[0] > 0);
	CHECK(scene.m_world.removeArticulation(tree).isOk());
	std::cout << "late_bullet_sweeps=9 stopped_bullet_velocity=" << stopped << " coupled_driven_velocity=" << driven << '\n';
	return true;
}

bool coupledRows()
{
	btSphereShape shape(btScalar(0.1));
	btRigidBody body(5, 0, &shape, btVector3(1, 1, 1));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider(2);
	links.resize(3);
	links[2] = links[1];
	links[2].m_mass = 3;
	CHECK(tree.initialize(4, true, links).isOk());
	btPhysXArticulationState initial = tree.getState();
	initial.m_jointPosition[0] = initial.m_jointPosition[1] = btScalar(0.2);
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationCouplings couplings;
	btPhysXArticulationMimicJoint& mimic = couplings.m_mimicJoints.expand();
	mimic.m_a = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_X);
	mimic.m_b = btPhysXArticulationAxisRef(2, BT_CONSTRAINT_X);
	mimic.m_ratio = -1;
	CHECK(tree.setCouplings(couplings).isOk());

	Scene scene;
	scene.m_world.getSolverInfo().m_numIterations = 32;
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 4;
	input.m_velocityIterations = 3;
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	scene.m_world.addRigidBody(&body);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	btMultiBodyPoint2Point joint(view, 0, &body, kZero, kZero);
	scene.m_world.addMultiBodyConstraint(&joint);
	btScalar bodySpeed[3];
	for (int mode = 0; mode < 3; ++mode)
	{
		if (mode == 1)
		{
			couplings.m_fixedTendons.emplace_back();
			btPhysXArticulationFixedTendon& tendon = couplings.m_fixedTendons.back();
			tendon.m_spring.m_stiffness = 8;
			tendon.m_spring.m_damping = btScalar(0.1);
			tendon.m_length.m_restLength = btScalar(0.2);
			tendon.m_joints.resize(3);
			for (int i = 1; i < 3; ++i)
			{
				tendon.m_joints[i].m_joint = btPhysXArticulationAxisRef(i, BT_CONSTRAINT_X);
				tendon.m_joints[i].m_parent = 0;
			}
		}
		if (mode == 2)
		{
			couplings.m_spatialTendons.emplace_back();
			btPhysXArticulationSpatialTendon& tendon = couplings.m_spatialTendons.back();
			tendon.m_spring.m_stiffness = 9;
			tendon.m_spring.m_damping = btScalar(0.15);
			tendon.m_attachments.resize(2);
			tendon.m_attachments[1].m_parent = 0;
			tendon.m_attachments[1].m_link = 2;
			tendon.m_attachments[1].m_length.m_restLength = btScalar(0.08);
		}
		CHECK(tree.setState(initial).isOk() && tree.setCouplings(couplings).isOk());
		setRigidPose(body, btVector3(initial.m_jointPosition[0], 0, 0));
		body.setLinearVelocity(btVector3(2, 0, 0));
		CHECK(scene.step());
		bodySpeed[mode] = body.getLinearVelocity().x();
		const btPhysXArticulationState& state = tree.getState();
		CHECK(near(state.m_jointVelocity[0], state.m_jointVelocity[1]));
		CHECK(near(state.m_jointPosition[0], state.m_jointPosition[1]));
		CHECK(near(view->getJointVel(1), state.m_jointVelocity[1]));
	}
	CHECK(near(bodySpeed[0], 1));
	CHECK(bodySpeed[2] > 0 && bodySpeed[2] < bodySpeed[1] && bodySpeed[1] < bodySpeed[0]);
	CHECK(scene.m_world.removeArticulation(tree).isOk());
	std::cout << "mixed_body_speed_mimic=" << bodySpeed[0] << " plus_fixed_tendon=" << bodySpeed[1]
		<< " plus_spatial_tendon=" << bodySpeed[2] << " bullet_sweeps=32 tgs_scheduled_sweeps=7\n";
	return true;
}

bool stateAndLifecycle()
{
	btPhysXArticulation tree, reference, limited;
	using namespace ArticulationStateFixture;
	const btPhysXArticulationState initial = state(3, true, 2);
	CHECK(tree.initialize(1, false, freeBranch(), &initial).isOk());
	CHECK(limited.initialize(2, true, branch()).isOk());
	btAlignedObjectArray<unsigned char> bytes;
	CHECK(tree.writeBinary(bytes).isOk() && reference.readBinary(&bytes[0], bytes.size()).isOk());
	btPhysXArticulationTgsInput input;
	input.m_gravity.setValue(0, -2, 1);
	input.m_jointForces.resize(tree.getDofCount(), btScalar(2));
	input.m_armature.resize(tree.getDofCount(), btScalar(0.7));

	Scene scene;
	// Use the world's current gravity on each fixed substep.
	scene.m_world.setGravity(input.m_gravity);
	CHECK(scene.m_world.addArticulation(tree, input).isOk());
	CHECK(scene.m_world.addArticulation(reference).m_code == BT_CONSTRAINT_DUPLICATE_ID);
	CHECK(scene.m_world.addArticulation(limited).isOk());
	CHECK(scene.m_world.removeArticulation(limited).isOk());
	btPhysXArticulationTgsInput invalidInput = input;
	invalidInput.m_armature[0] = -1;
	CHECK(scene.m_world.setArticulationInput(tree, invalidInput).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(scene.m_world.setLinkCollisionShape(tree, -1, 0).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	btMultiBody* view = scene.m_world.getArticulationView(tree);
	const btVector3 local(btScalar(0.18), btScalar(-0.72), btScalar(0.41));
	for (int i = 0; i < tree.getLinkCount(); ++i)
		CHECK(near(view->localPosToWorld(i - 1, local), tree.getLinkState(i)->m_comWorld * local));

	CHECK(scene.step(3));
	btPhysXArticulationTgs tgs;
	for (int i = 0; i < 3; ++i)
		CHECK(tgs.step(reference, kDt, input).isOk());
	btAlignedObjectArray<unsigned char> actual, expected;
	CHECK(tree.writeBinary(actual).isOk() && reference.writeBinary(expected).isOk());
	CHECK(actual.size() == expected.size() && std::memcmp(&actual[0], &expected[0], actual.size()) == 0);
	for (int i = 0; i < tree.getLinkCount(); ++i)
		CHECK(near(view->localPosToWorld(i - 1, local), tree.getLinkState(i)->m_comWorld * local));

	btDefaultSerializer bulletArchive;
	scene.m_world.serialize(&bulletArchive);
	CHECK(scene.m_world.getArticulationStatus().m_code == BT_CONSTRAINT_UNSUPPORTED && bulletArchive.getCurrentBufferSize() == 0);

	// Definition replacement is rejected until the caller rebinds endpoints.
	CHECK(tree.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(scene.m_world.stepSimulation(kDt, 1, kDt) == 0);
	CHECK(scene.m_world.getArticulationStatus().m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(scene.m_world.removeArticulation(tree).isOk());
	CHECK(scene.m_world.getNumCollisionObjects() == 0);
	CHECK(scene.m_world.addArticulation(tree, input, false).isOk());
	scene.m_world.setGravity(btVector3(0, -100, 0));
	CHECK(scene.step());
	CHECK(reference.readBinary(&bytes[0], bytes.size()).isOk() && tgs.step(reference, kDt, input).isOk());
	CHECK(near(tree.getState().m_rootLinearVelocity, reference.getState().m_rootLinearVelocity));
	std::cout << "archive_bytes=" << actual.size() << " standalone_matches_3_world_substeps=1\n";
	return true;
}

bool contactFilteringAndStateUpdate()
{
	btSphereShape shape(btScalar(0.5));
	btRigidBody body(2, 0, &shape, btVector3(1, 1, 1));
	setRigidPose(body, btVector3(btScalar(0.999), 0, 0));
	btPhysXArticulation tree;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(1);
	CHECK(tree.initialize(1, false, links).isOk());
	btPhysXArticulationState state = tree.getState();
	state.m_rootLinearVelocity.setX(2);
	state.m_rootPose.getOrigin().setX(-10);
	CHECK(tree.setState(state).isOk());
	Scene scene;
	CHECK(scene.m_world.addArticulation(tree).isOk());
	scene.m_world.addRigidBody(&body);
	CHECK(scene.m_world.setLinkCollisionShape(tree, 0, &shape).isOk());
	CHECK(scene.step());
	CHECK(scene.m_dispatcher.getNumManifolds() == 0);
	state.m_rootPose.getOrigin().setZero();
	CHECK(tree.setState(state).isOk());
	btMultiBodyLinkCollider* collider = scene.m_world.getLinkCollider(tree, 0);
	const int flags = collider->getCollisionFlags();
	collider->setCollisionFlags(flags | btCollisionObject::CF_NO_CONTACT_RESPONSE);
	CHECK(scene.step());
	CHECK(near(body.getLinearVelocity().x(), 0) && near(tree.getState().m_rootLinearVelocity.x(), 2));
	CHECK(tree.setState(state).isOk());
	collider->setCollisionFlags(flags);
	CHECK(scene.m_world.setLinkCollisionShape(tree, 0, &shape, btBroadphaseProxy::DefaultFilter, 0).isOk());
	CHECK(scene.step());
	CHECK(scene.m_dispatcher.getNumManifolds() == 0 && near(body.getLinearVelocity().x(), 0));
	CHECK(tree.setState(state).isOk());
	CHECK(scene.m_world.setLinkCollisionShape(tree, 0, &shape).isOk());
	CHECK(scene.step());
	CHECK(near(body.getLinearVelocity().x(), btScalar(2. / 3)) && near(tree.getState().m_rootLinearVelocity.x(), btScalar(2. / 3)));
	std::cout << "filtered_contact_impulses=0 unfiltered_velocity=" << body.getLinearVelocity().x() << '\n';
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*test)(); } cases[] = {
		{"rigid_joint_warmstart", rigidJointWarmStart}, {"substep_loads", substepLoads},
		{"locked_rigid_axis", lockedRigidAxis},
		{"static_kinematic_endpoints", staticAndKinematicEndpoints},
		{"different_tree_schedules", differentTreeSchedules}, {"same_tree_row", sameTreeRow},
		{"normal_and_friction_contact", normalAndFrictionContact}, {"same_tree_contact", sameTreeContact},
		{"native_coexistence", nativeCoexistence},
		{"state_and_lifecycle", stateAndLifecycle}, {"contact_filtering", contactFilteringAndStateUpdate},
		{"internal_rows", internalRows}, {"coupled_rows", coupledRows}
	};
	if (argc == 2)
		for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
			if (std::strcmp(argv[1], cases[i].name) == 0) return cases[i].test() ? 0 : 1;
	return 2;
}
