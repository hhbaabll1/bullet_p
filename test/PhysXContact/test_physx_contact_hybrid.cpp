#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "extended_contact_fixture.h"
#include <cstring>
#include <iostream>
#include <memory>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kDt = btScalar(1) / 64;
const btVector3 kZero(0, 0, 0);
const btVector3 kInertia(1, 1, 1);

struct Services
{
	btDefaultCollisionConfiguration m_config;
	btCollisionDispatcher m_dispatcher;
	btDbvtBroadphase m_broadphase;
	Services() : m_dispatcher(&m_config) {}
};

bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }

void reset(btRigidBody& body, const btVector3& position, const btVector3& velocity)
{
	btTransform pose = btTransform::getIdentity();
	pose.setOrigin(position);
	body.setCenterOfMassTransform(pose);
	body.setLinearVelocity(velocity);
	body.setAngularVelocity(kZero);
	body.activate();
}

void configure(btDiscreteDynamicsWorld& world, int iterations)
{
	world.setGravity(kZero);
	btContactSolverInfo& info = world.getSolverInfo();
	info.m_numIterations = iterations;
	info.m_erp = info.m_erp2 = 0;
	info.m_splitImpulse = true;
	info.m_solverMode |= SOLVER_USE_WARMSTARTING;
}

const btPersistentManifold* findManifold(btDispatcher& dispatcher, const btCollisionObject& a, const btCollisionObject& b)
{
	for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
	{
		const btPersistentManifold& m = *dispatcher.getManifoldByIndexInternal(i);
		if (m.getNumContacts() && ((m.getBody0() == &a && m.getBody1() == &b) ||
			(m.getBody0() == &b && m.getBody1() == &a)))
			return &m;
	}
	return 0;
}

const btManifoldPoint* findPoint(btDispatcher& dispatcher, const btCollisionObject& a, const btCollisionObject& b)
{
	const btPersistentManifold* manifold = findManifold(dispatcher, a, b);
	return manifold ? &manifold->getContactPoint(0) : 0;
}

// Automatic deregistration also keeps test failures safe.
struct Body : btRigidBody
{
	btDiscreteDynamicsWorld& m_world;
	Body(btDiscreteDynamicsWorld& world, btCollisionShape& shape, btScalar mass,
		const btVector3& position, const btVector3& velocity = kZero)
		: btRigidBody(mass, 0, &shape, mass > 0 ? kInertia : kZero), m_world(world)
	{
		reset(*this, position, velocity);
		world.addRigidBody(this);
	}
	~Body() { m_world.removeRigidBody(this); }
};

template <class World>
bool sharedContact(World& world, bool defaultTgs)
{
	configure(world, 2);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape shape(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body lower(world, shape, 1, btVector3(0, btScalar(.5), 0), btVector3(1, 0, 0));
	Body upper(world, shape, 1, btVector3(0, btScalar(1.5), 0), btVector3(0, -4, 0));
	Body free(world, shape, 2, btVector3(4, 3, 0), btVector3(2, 0, 0));
	ground.setFriction(1);
	lower.setFriction(1);
	free.applyCentralForce(btVector3(64, 0, 0));
	btPhysXContactRouting& routes = world.getContactRouting();
	if (defaultTgs)
	{
		CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
		CHECK(routes.setPairBackend(ground, lower, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	}
	else
	{
		CHECK(routes.getDefaultBackend() == BT_CONSTRAINT_BACKEND_BULLET);
		CHECK(routes.setPairBackend(upper, lower, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	}
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 1 && routes.getPreparedNormalRowCount() == 1);
	const btManifoldPoint* tgs = findPoint(*world.getDispatcher(), upper, lower);
	const btManifoldPoint* bullet = findPoint(*world.getDispatcher(), lower, ground);
	CHECK(tgs && bullet && near(tgs->m_appliedImpulse, 3) && near(bullet->m_appliedImpulse, 2));
	CHECK(near(lower.getLinearVelocity().x(), btScalar(.2)) &&
		near(btFabs(bullet->m_appliedImpulseLateral1) + btFabs(bullet->m_appliedImpulseLateral2), btScalar(.8)));
	CHECK(near(upper.getLinearVelocity().y(), -1) && near(lower.getLinearVelocity().y(), -1));
	CHECK(near(upper.getCenterOfMassPosition().y(), btScalar(1.5) - 2 * kDt));
	CHECK(near(lower.getCenterOfMassPosition().y(), btScalar(.5) - 2 * kDt));
	CHECK(near(free.getLinearVelocity().x(), btScalar(2.5)) && near(free.getCenterOfMassPosition().x(), 4 + btScalar(2.5) * kDt));
	std::cout << "bullet_impulse=" << bullet->m_appliedImpulse << " tgs_impulse=" << tgs->m_appliedImpulse
		<< " shared_final_velocity=" << lower.getLinearVelocity().y() << " bullet_friction_velocity="
		<< lower.getLinearVelocity().x() << " free_body_x=" << free.getCenterOfMassPosition().x() << '\n';

	reset(lower, btVector3(0, btScalar(.45), 0), kZero);
	reset(upper, btVector3(0, btScalar(1.45), 0), kZero);
	world.getSolverInfo().m_erp2 = btScalar(.2);
	world.getSolverInfo().m_splitImpulsePenetrationThreshold = btScalar(-.04);
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	CHECK(near(lower.getCenterOfMassPosition().y(), btScalar(.46)) && near(lower.getLinearVelocity().y(), 0));
	CHECK(near(upper.getCenterOfMassPosition().y(), btScalar(1.45)) && near(upper.getLinearVelocity().y(), 0));
	std::cout << "split_impulse_pose_y=" << lower.getCenterOfMassPosition().y() << " split_impulse_velocity_y=0\n";
	return true;
}

bool rigidPairs()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	world.setTgsIterations(1, 1);
	return sharedContact(world, false) && world.getBulletPreparedContactRowCount() == 1 &&
		world.getInterleavedIterationCount() == 2 && world.getTgsStatus().isOk();
}

bool articulationWorldPairs()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	return sharedContact(world, true) && world.getArticulationStatus().isOk();
}

bool allTgsPairs()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 4);
	world.setTgsIterations(4, 2);
	world.setGravity(btVector3(0, -32, 0));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body lower(world, sphere, 1, btVector3(0, btScalar(.5), 0), btVector3(1, 0, 0));
	Body upper(world, sphere, 1, btVector3(0, btScalar(1.5), 0), btVector3(1, -4, 0));
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 2 && routes.getPreparedNormalRowCount() == 2);
	CHECK(world.getBulletPreparedContactRowCount() == 0);
	const btManifoldPoint* lowerPoint = findPoint(s.m_dispatcher, lower, ground);
	const btManifoldPoint* upperPoint = findPoint(s.m_dispatcher, lower, upper);
	CHECK(lowerPoint && upperPoint && lowerPoint->m_appliedImpulse > 0 && upperPoint->m_appliedImpulse > 0);
	CHECK(near(lower.getLinearVelocity().y(), -btScalar(.5) + lowerPoint->m_appliedImpulse - upperPoint->m_appliedImpulse));
	CHECK(near(upper.getLinearVelocity().y(), -btScalar(4.5) + upperPoint->m_appliedImpulse));
	CHECK(near(lower.getCenterOfMassPosition().x(), kDt) && near(upper.getCenterOfMassPosition().x(), kDt));
	std::cout << "tgs_manifolds=2 bullet_rows=0 upper_impulse=" << upperPoint->m_appliedImpulse
		<< " lower_impulse=" << lowerPoint->m_appliedImpulse << " integrated_shared_body_x=" << lower.getCenterOfMassPosition().x() << '\n';
	return true;
}

bool twoSubsteps()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	configure(world, 3);
	world.setGravity(btVector3(0, -64, 0));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body body(world, sphere, 2, btVector3(0, btScalar(.5), 0), btVector3(1, 0, 0));
	btPhysXContactRouting& routes = world.getContactRouting();
	btPhysXContactPairSettings settings;
	settings.m_endpoints[0].m_maxContactImpulse = 1;
	CHECK(routes.setPairBackend(body, ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	CHECK(world.stepSimulation(2 * kDt, 2, kDt) == 2 && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 1 && routes.getPreparedNormalRowCount() == 1);
	CHECK(near(body.getLinearVelocity().y(), -1) && near(body.getCenterOfMassPosition().y(), btScalar(.5) - btScalar(1.5) * kDt));
	CHECK(near(body.getCenterOfMassPosition().x(), 2 * kDt));
	const btManifoldPoint* point = findPoint(s.m_dispatcher, body, ground);
	CHECK(point && near(point->m_appliedImpulse, 1));
	std::cout << "world_substeps=2 normal_impulse_per_step=1 final_velocity_y=" << body.getLinearVelocity().y()
		<< " final_position_y=" << body.getCenterOfMassPosition().y() << '\n';
	return true;
}

bool ordinaryJoints()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 1);
	world.setTgsIterations(1, 0);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape shape(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body a(world, shape, 1, btVector3(0, btScalar(.5), 0));
	Body b(world, shape, 1, btVector3(0, btScalar(2.5), 0));
	Body c(world, shape, 1, btVector3(0, btScalar(4.5), 0), btVector3(0, -4, 0));

	btDistanceConstraint migrated(a, b, kZero, kZero);
	btDistanceConstraintParameters p;
	p.m_minDistance = p.m_maxDistance = 2;
	p.m_tolerance = 0;
	p.m_flags = BT_DISTANCE_MIN_ENABLED | BT_DISTANCE_MAX_ENABLED;
	CHECK(migrated.setParameters(p).isOk());
	btPoint2PointConstraint native(b, c, btVector3(0, 1, 0), btVector3(0, -1, 0));
	world.addConstraint(&migrated, true);
	world.addConstraint(&native, true);
	const bool configured = world.setConstraintBackend(&native, BT_CONSTRAINT_BACKEND_BULLET).isOk() &&
		world.getContactRouting().setPairBackend(a, ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk();
	const int steps = configured ? world.stepSimulation(kDt, 0) : 0;
	world.removeConstraint(&native);
	world.removeConstraint(&migrated);
	CHECK(steps == 1 && world.getTgsStatus().isOk() && world.getContactRouting().getStatus().isOk());
	CHECK(world.getTgsPreparedRowCount() == 1 && world.getBulletPreparedJointRowCount() == 3);
	CHECK(world.getBulletPreparedContactRowCount() == 0 && world.getContactRouting().getPreparedNormalRowCount() == 1);
	CHECK(near(a.getLinearVelocity().y(), 0) && near(b.getLinearVelocity().y(), -1) && near(c.getLinearVelocity().y(), -2));
	const btManifoldPoint* pt = findPoint(s.m_dispatcher, a, ground);
	CHECK(pt && near(pt->m_appliedImpulse, 1));
	std::cout << "bullet_joint_rows=3 tgs_joint_rows=1 tgs_normal_impulse=" << pt->m_appliedImpulse << '\n';
	return true;
}

bool articulationBridge()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulation loaded, linkContact;
	btSphereShape shape(btScalar(.5));
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(1);
	links[0].m_mass = 1;
	btPhysXArticulationState state;
	state.m_rootPose.getOrigin().setY(btScalar(2.5));
	state.m_rootLinearVelocity.setY(-4);
	CHECK(loaded.initialize(1, false, links, &state).isOk());
	state.m_rootPose.getOrigin().setValue(4, btScalar(.5), 0);
	state.m_rootLinearVelocity.setY(-3);
	CHECK(linkContact.initialize(2, false, links, &state).isOk());

	std::unique_ptr<btMultiBodyPoint2Point> joint;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	configure(world, 2);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = input.m_velocityIterations = 1;
	CHECK(world.addArticulation(loaded, input).isOk() && world.addArticulation(linkContact, input).isOk());
	CHECK(world.setLinkCollisionShape(linkContact, 0, &shape).isOk());
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	Body ground(world, plane, 0, kZero);
	Body body(world, shape, 1, btVector3(0, btScalar(.5), 0));
	joint.reset(new btMultiBodyPoint2Point(world.getArticulationView(loaded), -1, &body, btVector3(0, -2, 0), kZero));
	world.addMultiBodyConstraint(joint.get());
	btPhysXContactRouting& routes = world.getContactRouting();
	btMultiBodyLinkCollider& link = *world.getLinkCollider(linkContact, 0);
	CHECK(routes.setPairBackend(link, ground, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	CHECK(routes.getPreparedNormalRowCount() == 1);
	const btManifoldPoint* tgs = findPoint(s.m_dispatcher, body, ground);
	const btManifoldPoint* bullet = findPoint(s.m_dispatcher, link, ground);
	CHECK(tgs && bullet && near(tgs->m_appliedImpulse, 3) && near(bullet->m_appliedImpulse, 3));
	CHECK(near(body.getLinearVelocity().y(), 0) && near(linkContact.getState().m_rootLinearVelocity.y(), 0));
	CHECK(near(loaded.getState().m_rootLinearVelocity.y(), -1));
	CHECK(near(body.getCenterOfMassPosition().y(), btScalar(.5)));
	CHECK(near(loaded.getState().m_rootPose.getOrigin().y(), btScalar(2.5) - 2 * kDt));
	std::cout << "tree_link_bullet_impulse=" << bullet->m_appliedImpulse << " rigid_tgs_impulse=" << tgs->m_appliedImpulse
		<< " coupled_tree_final_velocity=" << loaded.getState().m_rootLinearVelocity.y() << '\n';
	return true;
}

bool switchBackend()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 4);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	const btVector3 center(0, btScalar(.5), 0), incoming(1, -3, 0);
	Body ground(world, plane, 0, kZero);
	Body body(world, sphere, 1, center, incoming);
	body.setFriction(1);
	ground.setFriction(1);
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0);
	const btManifoldPoint* pt = findPoint(s.m_dispatcher, body, ground);
	CHECK(pt && near(pt->m_appliedImpulse, 3) && btFabs(pt->m_appliedImpulseLateral1) > btScalar(.1));

	reset(body, center, incoming);
	btPhysXContactPairSettings settings;
	settings.m_endpoints[0].m_maxContactImpulse = btScalar(.75);
	CHECK(routes.setPairBackend(ground, body, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	pt = findPoint(s.m_dispatcher, body, ground);
	CHECK(pt && near(pt->m_appliedImpulse, btScalar(.75)) && !(pt->m_appliedImpulseLateral1 || pt->m_appliedImpulseLateral2));
	CHECK(world.getBulletPreparedContactRowCount() == 0 && near(body.getLinearVelocity().x(), 1));
	CHECK(near(body.getLinearVelocity().y(), btScalar(-2.25)));

	reset(body, center, kZero);
	routes.clearPairBackend(body, ground);
	world.getSolverInfo().m_numIterations = 0;
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0);
	pt = findPoint(s.m_dispatcher, body, ground);
	CHECK(pt && pt->m_appliedImpulse == 0 && body.getLinearVelocity().isZero());

	CHECK(routes.setPairBackend(body, ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	world.removeRigidBody(&body);
	world.addRigidBody(&body);
	CHECK(routes.getPairBackend(body, ground) == BT_CONSTRAINT_BACKEND_BULLET);
	std::cout << "switched_bullet_tgs_bullet=1 tgs_cap=0.75 stale_warmstart=0 removed_pair_setting=1\n";
	return true;
}

bool kinematicParams()
{
	Services s;
	btSphereShape sphere(btScalar(.5));
	btDefaultMotionState motion;
	motion.m_graphicsWorldTrans.getOrigin().setY(btScalar(-.5));
	btRigidBody platform(0, &motion, &sphere);
	platform.setCollisionFlags(platform.getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
	platform.setActivationState(DISABLE_DEACTIVATION);
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 4);
	world.addRigidBody(&platform);
	const btScalar penetration = btScalar(1) / 128;
	Body ball(world, sphere, 2, btVector3(0, btScalar(.5) + 2 * kDt - penetration, 0), btVector3(0, -1, 0));
	btPhysXContactPairSettings settings;
	settings.m_targetVelocity.setY(btScalar(-.5));
	settings.m_endpoints[0].m_restOffset = -penetration;
	settings.m_endpoints[1].m_inverseMassScale = btScalar(.5);
	CHECK(world.getContactRouting().setPairBackend(platform, ball, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	motion.m_graphicsWorldTrans.getOrigin().setY(btScalar(-.5) + 2 * kDt);
	CHECK(world.stepSimulation(kDt, 0) == 1 && world.getContactRouting().getStatus().isOk());
	const btManifoldPoint* pt = findPoint(s.m_dispatcher, ball, platform);
	CHECK(pt && near(platform.getLinearVelocity().y(), 2) && near(platform.getWorldTransform().getOrigin().y(), btScalar(-.5) + 2 * kDt));
	CHECK(near(ball.getLinearVelocity().y(), btScalar(2.5)) && near(pt->m_appliedImpulse, 14));
	CHECK(near(ball.getWorldTransform().getOrigin().y(), btScalar(.5) + btScalar(4.5) * kDt - penetration));
	std::cout << "kinematic_speed=2 target_relative_speed=0.5 scaled_normal_impulse=" << pt->m_appliedImpulse << '\n';
	world.removeRigidBody(&platform);
	return true;
}

bool eligibility()
{
	Services s;
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	btCollisionObject ground;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 4);
	ground.setCollisionShape(&plane);
	ground.setCollisionFlags(btCollisionObject::CF_STATIC_OBJECT);
	world.addCollisionObject(&ground);
	Body ball(world, sphere, 1, btVector3(0, btScalar(.5), 0), btVector3(0, -3, 0));
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setPairBackend(ball, ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	ground.setCollisionFlags(ground.getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0);
	CHECK(near(ball.getLinearVelocity().y(), -3));
	ground.setCollisionFlags(btCollisionObject::CF_STATIC_OBJECT);
	reset(ball, btVector3(0, btScalar(.5), 0), btVector3(0, -3, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedNormalRowCount() == 1);
	CHECK(near(ball.getLinearVelocity().y(), 0));
	ground.setRestitution(btScalar(.5));
	ball.setRestitution(btScalar(-.2));
	reset(ball, btVector3(0, btScalar(.5), 0), btVector3(0, -3, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().m_code == BT_CONSTRAINT_UNSUPPORTED);
	CHECK(routes.getPreparedNormalRowCount() == 0 && world.getBulletPreparedContactRowCount() > 0);
	ground.setRestitution(0);
	ball.setRestitution(0);

	world.getDispatchInfo().m_useContinuous = true;
	ball.setCcdMotionThreshold(btScalar(.01));
	ball.setCcdSweptSphereRadius(btScalar(.4));
	CHECK(routes.setPairBackend(ball, ground, BT_CONSTRAINT_BACKEND_PHYSX_TGS).m_code == BT_CONSTRAINT_UNSUPPORTED);
	reset(ball, btVector3(0, btScalar(.5), 0), btVector3(0, -3, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().m_code == BT_CONSTRAINT_UNSUPPORTED);
	CHECK(routes.getPreparedManifoldCount() == 0 && world.getBulletPreparedContactRowCount() > 0);
	CHECK(near(ball.getLinearVelocity().y(), 0));
	routes.clearPairBackend(ball, ground);
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	reset(ball, btVector3(0, btScalar(1.3), 0), btVector3(0, -96, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 0 && ball.getCenterOfMassPosition().y() >= btScalar(.39));
	world.removeCollisionObject(&ground);
	std::cout << "trigger_passes_through=1 bullet_negative_restitution_fallback=1 ccd_bullet_only=1 ccd_y="
		<< ball.getCenterOfMassPosition().y() << '\n';
	return true;
}

template <class World>
bool sharedPatch(World& world, bool defaultPatch)
{
	configure(world, 2);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body lower(world, sphere, 1, btVector3(0, btScalar(.5), 0));
	Body upper(world, sphere, 1, btVector3(0, btScalar(1.5), 0), btVector3(3, -4, 4));
	ground.setFriction(1);
	lower.setFriction(btScalar(.8));
	upper.setFriction(btScalar(.5));
	btPhysXContactRouting& routes = world.getContactRouting();
	if (defaultPatch)
	{
		CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk());
		CHECK(routes.setPairBackend(lower, ground, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	}
	else
	{
		btPhysXContactPairSettings settings;
		settings.m_enablePatchFriction = true;
		settings.m_overrideMaterial = true;
		settings.m_material.m_staticFriction = btScalar(.6);
		settings.m_material.m_dynamicFriction = btScalar(.4);
		CHECK(routes.setPairBackend(upper, lower, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	}
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 1 && routes.getPreparedNormalRowCount() == 1 && routes.getPreparedFrictionRowCount() == 2);
	const btPersistentManifold* tgs = findManifold(*world.getDispatcher(), upper, lower);
	const btPersistentManifold* bullet = findManifold(*world.getDispatcher(), lower, ground);
	CHECK(tgs && bullet);
	const btManifoldPoint& tgsPoint = tgs->getContactPoint(0);
	const btManifoldPoint& bulletPoint = bullet->getContactPoint(0);
	CHECK(near(tgsPoint.m_appliedImpulse, 3) && near(bulletPoint.m_appliedImpulse, 2));
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>* impulses = routes.getFrictionImpulses(*tgs);
	CHECK(impulses && impulses->size() == 1 && (*impulses)[0].m_sourceIndex == 0);
	const btVector3 applied = (*impulses)[0].getWorldImpulse() * (tgs->getBody0() == &upper ? 1 : -1);
	const btVector3 floorImpulse = (bulletPoint.m_lateralFrictionDir1 * bulletPoint.m_appliedImpulseLateral1 +
		bulletPoint.m_lateralFrictionDir2 * bulletPoint.m_appliedImpulseLateral2) * (bullet->getBody0() == &lower ? 1 : -1);
	CHECK(near(applied.length(), btScalar(1.2)) && floorImpulse.length() > btScalar(.1));
	CHECK(!tgsPoint.m_appliedImpulseLateral1 && !tgsPoint.m_appliedImpulseLateral2);
	CHECK((upper.getLinearVelocity() - btVector3(3, -1, 4) - applied).length() < btScalar(2e-5));
	CHECK((lower.getLinearVelocity() - btVector3(0, -1, 0) + applied - floorImpulse).length() < btScalar(2e-5));
	std::cout << "patch_normal_impulse=3 patch_tangent_norm=" << applied.length()
		<< " bullet_tangent_norm=" << floorImpulse.length() << " shared_momentum_checked=1\n";
	return true;
}

bool patchRigid()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	world.setTgsIterations(1, 1);
	return sharedPatch(world, false) && world.getBulletPreparedContactRowCount() == 1 && world.getTgsStatus().isOk();
}

bool patchArticulation()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	return sharedPatch(world, true) && world.getArticulationStatus().isOk();
}

bool patchCacheInWorld()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	configure(world, 4);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body body(world, sphere, 1, btVector3(0, btScalar(.5), 0), btVector3(0, -2, 0));
	ground.setFriction(1);
	body.setFriction(1);
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	const btPersistentManifold* first = findManifold(s.m_dispatcher, body, ground);
	CHECK(first && routes.getFrictionImpulses(*first));
	const uint64_t originalId = first->getContactSolverCacheId();
	CHECK(originalId);

	reset(body, btVector3(btScalar(.006), btScalar(.5), 0), btVector3(0, -2, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	const btPersistentManifold* second = findManifold(s.m_dispatcher, body, ground);
	CHECK(second && second->getContactSolverCacheId() == originalId);
	const btScalar driftCorrection = body.getCenterOfMassPosition().x() - btScalar(.006);
	CHECK(driftCorrection < btScalar(-.001));

	CHECK(routes.setPairBackend(body, ground, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	routes.clearPairBackend(body, ground);
	reset(body, btVector3(btScalar(.012), btScalar(.5), 0), btVector3(0, -2, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk() && near(body.getLinearVelocity().x(), 0));
	routes.invalidatePairPatches(ground, body);
	reset(body, btVector3(btScalar(.018), btScalar(.5), 0), btVector3(0, -2, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk() && near(body.getLinearVelocity().x(), 0));

	reset(body, btVector3(btScalar(.018), 2, 0), kZero);
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0);
	reset(body, btVector3(btScalar(.024), btScalar(.5), 0), btVector3(0, -2, 0));
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk() && near(body.getLinearVelocity().x(), 0));
	const btPersistentManifold* restored = findManifold(s.m_dispatcher, body, ground);
	CHECK(restored);
	const uint64_t restoredId = restored->getContactSolverCacheId();
	world.removeRigidBody(&body);
	reset(body, btVector3(btScalar(.03), btScalar(.5), 0), btVector3(0, -2, 0));
	world.addRigidBody(&body);
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk() && near(body.getLinearVelocity().x(), 0));
	const btPersistentManifold* replacement = findManifold(s.m_dispatcher, body, ground);
	CHECK(replacement && replacement->getContactSolverCacheId() != restoredId);
	std::cout << "world_anchor_drift_correction=" << driftCorrection << " switch_invalidate_separate_recreate_cold=1\n";
	return true;
}

template <class World>
bool sharedTorsion(World& world, bool bulletFloor)
{
	configure(world, 2);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body lower(world, sphere, 1, btVector3(0, btScalar(.5), 0));
	Body upper(world, sphere, 1, btVector3(0, btScalar(1.5), 0), btVector3(0, -4, 0));
	upper.setAngularVelocity(btVector3(0, 4, 0));
	ground.setFriction(1);
	ground.setRollingFriction(btScalar(.05));
	ground.setSpinningFriction(1);
	lower.setRollingFriction(btScalar(.05));
	lower.setSpinningFriction(btScalar(.2));

	btPhysXContactPairSettings settings;
	settings.m_enablePatchFriction = true;
	settings.m_overrideMaterial = true;
	settings.m_material.m_staticFriction = btScalar(.6);
	settings.m_material.m_dynamicFriction = btScalar(.4);
	settings.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk());
	CHECK(routes.setPairBackend(lower, upper, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	if (bulletFloor) CHECK(routes.setPairBackend(lower, ground, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	const int expectedPairs = bulletFloor ? 1 : 2;
	CHECK(routes.getPreparedManifoldCount() == expectedPairs && routes.getPreparedNormalRowCount() == expectedPairs);
	CHECK(routes.getPreparedFrictionRowCount() == 2 * expectedPairs + 1 && routes.getPreparedTorsionalRowCount() == 1);
	const btPersistentManifold* tgs = findManifold(*world.getDispatcher(), upper, lower);
	const btPersistentManifold* floor = findManifold(*world.getDispatcher(), lower, ground);
	CHECK(tgs && floor && floor->getContactPoint(0).m_appliedImpulse > 0);
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* impulses = routes.getTorsionalImpulses(*tgs);
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* floorImpulses = routes.getTorsionalImpulses(*floor);
	CHECK(impulses && impulses->size() == 1 && near((*impulses)[0].m_effectiveRadius, btScalar(.2)));
	CHECK(bulletFloor ? !floorImpulses : (floorImpulses && !floorImpulses->size()));
	const btScalar applied = (*impulses)[0].getWorldAngularImpulse().y() * (tgs->getBody0() == &upper ? 1 : -1);
	const btScalar normal = tgs->getContactPoint(0).m_appliedImpulse;
	CHECK(applied < 0 && near(-applied, normal * btScalar(.4) * btScalar(.2)));
	CHECK(near(upper.getAngularVelocity().y(), 4 + applied));
	const btScalar floorSpin = lower.getAngularVelocity().y() + applied;
	CHECK(bulletFloor ? floorSpin < btScalar(-.05) : near(floorSpin, 0));
	CHECK(near(upper.getLinearVelocity().y(), -4 + normal));
	std::cout << "bullet_floor=" << bulletFloor << " tgs_normal=" << normal << " tgs_twist=" << applied
		<< " floor_angular_impulse=" << floorSpin << " shared_angular_momentum_checked=1\n";
	return true;
}

bool torsionalRigid()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	world.setTgsIterations(1, 1);
	CHECK(sharedTorsion(world, true) && world.getBulletPreparedContactRowCount() == 1 && world.getTgsStatus().isOk());
	return sharedTorsion(world, false) && world.getBulletPreparedContactRowCount() == 0 && world.getTgsStatus().isOk();
}

bool torsionalArticulation()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	return sharedTorsion(world, true) && sharedTorsion(world, false) && world.getArticulationStatus().isOk();
}

template <class World>
bool sharedCompliant(World& world, btConstraintSpringMode mode, bool bulletFloor, bool patch)
{
	configure(world, 2);
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, kZero);
	Body lower(world, sphere, 1, btVector3(0, btScalar(.5), 0));
	Body upper(world, sphere, 1, btVector3(0, btScalar(1.5), 0), btVector3(3, -4, 0));
	upper.setAngularVelocity(btVector3(0, 4, 0));
	ground.setFriction(0);
	if (bulletFloor) ground.setContactStiffnessAndDamping(1500, 20);

	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(bulletFloor ? BT_CONSTRAINT_BACKEND_BULLET : BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	btPhysXContactPairSettings settings;
	settings.m_overrideMaterial = true;
	settings.m_enablePatchFriction = patch;
	settings.m_material.m_restitution = -512;
	settings.m_material.m_damping = 12;
	settings.m_material.m_staticFriction = btScalar(.6);
	settings.m_material.m_dynamicFriction = btScalar(.4);
	if (mode == BT_CONSTRAINT_ACCELERATION_SPRING) settings.m_material.m_flags = BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	settings.m_endpoints[1].m_minTorsionalPatchRadius = btScalar(.2);
	CHECK(routes.setPairBackend(lower, upper, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getStatus().isOk());
	const int expectedPairs = bulletFloor ? 1 : 2;
	CHECK(routes.getPreparedManifoldCount() == expectedPairs && routes.getPreparedNormalRowCount() == expectedPairs);
	CHECK(routes.getPreparedFrictionRowCount() == (patch ? 3 : 0) && routes.getPreparedTorsionalRowCount() == (patch ? 1 : 0));
	const btPersistentManifold* compliant = findManifold(*world.getDispatcher(), upper, lower);
	const btPersistentManifold* floor = findManifold(*world.getDispatcher(), lower, ground);
	CHECK(compliant && floor);
	const btManifoldPoint& upperPoint = compliant->getContactPoint(0);
	const btManifoldPoint& floorPoint = floor->getContactPoint(0);
	const btScalar normal = upperPoint.m_appliedImpulse;
	const btScalar floorImpulse = floorPoint.m_appliedImpulse;
	CHECK(normal > 0 && normal < 2 && floorImpulse > 0);
	CHECK(bool(floorPoint.m_contactPointFlags & BT_CONTACT_FLAG_CONTACT_STIFFNESS_DAMPING) == bulletFloor);
	CHECK(near(upper.getLinearVelocity().y(), -4 + normal));
	CHECK(near(lower.getLinearVelocity().y(), floorImpulse - normal));
	CHECK(!upperPoint.m_appliedImpulseLateral1 && !upperPoint.m_appliedImpulseLateral2);
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>* tangents = routes.getFrictionImpulses(*compliant);
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* torsion = routes.getTorsionalImpulses(*compliant);
	if (patch)
	{
		CHECK(tangents && tangents->size() == 1 && torsion && torsion->size() == 1);
		const btScalar sign = compliant->getBody0() == &upper ? btScalar(1) : btScalar(-1);
		const btVector3 tangentImpulse = (*tangents)[0].getWorldImpulse() * sign;
		const btScalar twist = (*torsion)[0].getWorldAngularImpulse().y() * sign;
		CHECK(near(tangentImpulse.x(), -btScalar(.4) * normal) && near(twist, -btScalar(.08) * normal));
		CHECK(near(upper.getLinearVelocity().x(), 3 + tangentImpulse.x()));
		CHECK(near(upper.getAngularVelocity().y(), 4 + twist) && near(lower.getAngularVelocity().y(), -twist));
	}
	else
	{
		CHECK(!tangents && !torsion && near(upper.getLinearVelocity().x(), 3) && near(upper.getAngularVelocity().y(), 4));
	}
	std::cout << "compliant_world_mode=" << mode << " bullet_floor=" << bulletFloor << " patch=" << patch
		<< " tgs_normal=" << normal << " floor_normal=" << floorImpulse << " shared_normal_momentum_checked=1\n";
	return true;
}

bool compliantRigid()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	world.setTgsIterations(1, 1);
	CHECK(sharedCompliant(world, BT_CONSTRAINT_FORCE_SPRING, true, true) && world.getBulletPreparedContactRowCount() == 1);
	CHECK(sharedCompliant(world, BT_CONSTRAINT_FORCE_SPRING, false, false) && world.getBulletPreparedContactRowCount() == 0);
	CHECK(sharedCompliant(world, BT_CONSTRAINT_ACCELERATION_SPRING, true, false) && world.getBulletPreparedContactRowCount() == 1);
	CHECK(sharedCompliant(world, BT_CONSTRAINT_ACCELERATION_SPRING, false, true) && world.getBulletPreparedContactRowCount() == 0);
	return world.getTgsStatus().isOk();
}

bool compliantArticulation()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	CHECK(sharedCompliant(world, BT_CONSTRAINT_FORCE_SPRING, true, false));
	CHECK(sharedCompliant(world, BT_CONSTRAINT_FORCE_SPRING, false, true));
	CHECK(sharedCompliant(world, BT_CONSTRAINT_ACCELERATION_SPRING, true, true));
	CHECK(sharedCompliant(world, BT_CONSTRAINT_ACCELERATION_SPRING, false, false));
	return world.getArticulationStatus().isOk();
}

bool sharedLinkContact(bool bulletFloor)
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulation tree;
	btStaticPlaneShape plane(btVector3(1, 0, 0), 0);
	btSphereShape sphere(btScalar(.5));
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	configure(world, 2);
	CHECK(ExtendedContactFixture::slider(tree, 1, btScalar(.5), 1, 0));
	btPhysXArticulationTgsInput treeInput;
	treeInput.m_positionIterations = treeInput.m_velocityIterations = 1;
	treeInput.m_linkCfmScales.resize(2, btScalar(0));
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	CHECK(world.addArticulation(tree, treeInput).isOk());
	CHECK(world.setLinkCollisionShape(tree, 1, &sphere).isOk());
	Body ground(world, plane, 0, kZero);
	ground.setFriction(0);
	Body upper(world, sphere, 1, btVector3(btScalar(1.5), 0, 0), btVector3(-4, 3, 0));
	upper.setAngularVelocity(btVector3(4, 0, 0));
	btMultiBodyLinkCollider& link = *world.getLinkCollider(tree, 1);
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	if (bulletFloor) CHECK(routes.setPairBackend(link, ground, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	btPhysXContactPairSettings settings;
	settings.m_overrideMaterial = settings.m_enablePatchFriction = true;
	settings.m_material.m_staticFriction = btScalar(.6);
	settings.m_material.m_dynamicFriction = btScalar(.4);
	settings.m_endpoints[0].m_minTorsionalPatchRadius = btScalar(.2);
	CHECK(routes.setPairBackend(link, upper, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == (bulletFloor ? 1 : 2));
	CHECK(routes.getPreparedNormalRowCount() == (bulletFloor ? 1 : 2));
	CHECK(routes.getPreparedFrictionRowCount() == 3 && routes.getPreparedTorsionalRowCount() == 1);
	const btPersistentManifold* shared = findManifold(s.m_dispatcher, upper, link);
	const btManifoldPoint* floor = findPoint(s.m_dispatcher, link, ground);
	CHECK(shared && floor && floor->m_appliedImpulse > 0);
	const btScalar normal = shared->getContactPoint(0).m_appliedImpulse;
	CHECK(near(normal, 3));
	CHECK(near(upper.getLinearVelocity().x(), -4 + normal));
	CHECK(near(tree.getState().m_jointVelocity[0], floor->m_appliedImpulse - normal));
	CHECK(near(tree.getState().m_jointPosition[0], bulletFloor ? -2 * kDt : btScalar(0)));
	CHECK(near(upper.getCenterOfMassPosition().x(), btScalar(1.5) - 2 * kDt));
	const btAlignedObjectArray<btPhysXContactFrictionImpulse>* sliding = routes.getFrictionImpulses(*shared);
	const btAlignedObjectArray<btPhysXContactTorsionalImpulse>* twisting = routes.getTorsionalImpulses(*shared);
	CHECK(sliding && sliding->size() == 1 && twisting && twisting->size() == 1);
	const btScalar sign = shared->getBody0() == &upper ? btScalar(1) : btScalar(-1);
	CHECK(near((*sliding)[0].getWorldImpulse().y() * sign, btScalar(-1.2)));
	CHECK(near((*twisting)[0].getWorldAngularImpulse().x() * sign, btScalar(-.24)));
	CHECK(near(upper.getAngularVelocity().x(), btScalar(3.76)));
	std::cout << "extended_shared_bullet_floor=" << bulletFloor << " tgs_normal=" << normal
		<< " floor_normal=" << floor->m_appliedImpulse << " mid_link_speed=" << tree.getState().m_jointVelocity[0]
		<< " mid_link_displacement=" << tree.getState().m_jointPosition[0] << '\n';
	return true;
}

bool extendedRigidLink()
{
	return sharedLinkContact(true) && sharedLinkContact(false);
}

bool extendedCrossTree()
{
	using namespace ExtendedContactFixture;
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulation trees[2], reference[2];
	btSphereShape sphere(btScalar(.5));
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	configure(world, 1);
	CHECK(world.setContactTgsIterations(1, 1).isOk());
	btPhysXArticulationTgsInput inputs[2];
	inputs[0].m_positionIterations = 3;
	inputs[0].m_velocityIterations = 0;
	inputs[1].m_positionIterations = 1;
	inputs[1].m_velocityIterations = 3;
	for (int i = 0; i < 2; ++i)
	{
		const btVector3 position(btScalar(i), 0, 0);
		const btVector3 velocity(i == 0 ? 1 : -3, 0, 0);
		CHECK(floating(trees[i], i + 1, 1, position, velocity, kZero, i + 1));
		CHECK(floating(reference[i], i + 1, 1, position, velocity, kZero, i + 1));
		CHECK(world.addArticulation(trees[i], inputs[i]).isOk() && world.setLinkCollisionShape(trees[i], 0, &sphere).isOk());
	}
	btMultiBodyLinkCollider& a = *world.getLinkCollider(trees[0], 0);
	btMultiBodyLinkCollider& b = *world.getLinkCollider(trees[1], 0);
	btPhysXContactRouting& routes = world.getContactRouting();
	btPhysXContactPairSettings settings;
	settings.m_overrideMaterial = true;
	settings.m_material.m_restitution = -1024;
	settings.m_material.m_damping = 16;
	settings.m_material.m_flags = BT_PHYSX_CONTACT_ACCELERATION_SPRING | BT_PHYSX_CONTACT_DISABLE_FRICTION;
	CHECK(routes.setPairBackend(a, b, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 1 && routes.getPreparedNormalRowCount() == 1);
	const btManifoldPoint* actual = findPoint(s.m_dispatcher, a, b);
	CHECK(actual && actual->m_appliedImpulse > 0);
	const Link links[] = {Link(reference[0], 0, inputs[0]), Link(reference[1], 0, inputs[1])};
	btPhysXContactPairInput pair = ContactTestFixture::rigidContact();
	bindLink(pair.m_endpoints[0], links[0]);
	bindLink(pair.m_endpoints[1], links[1]);
	pair.m_points[0].m_position.setX(btScalar(.5));
	pair.m_points[0].m_normal.setValue(-1, 0, 0);
	pair.m_points[0].m_material = settings.m_material;
	btPhysXContactFrame frame;
	CHECK(btBuildPhysXContactFrame(pair, frame).isOk());
	btPhysXTgsRigidBodyState states[2];
	btPhysXPatchContactResult out;
	CHECK(step(frame, kDt, 3, 3, links, states, out).isOk());
	CHECK(near(actual->m_appliedImpulse, out.m_normalImpulses[0].m_impulse));
	for (int i = 0; i < 2; ++i)
	{
		CHECK(near(trees[i].getState().m_rootPose.getOrigin().x(), reference[i].getState().m_rootPose.getOrigin().x()));
		CHECK(near(trees[i].getState().m_rootLinearVelocity.x(), reference[i].getState().m_rootLinearVelocity.x()));
	}
	std::cout << "extended_cross_world_impulse=" << actual->m_appliedImpulse << " synchronized_iterations=3+3\n";
	return true;
}

bool extendedSelfCollision()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulation tree;
	btSphereShape sphere(btScalar(.5));
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	configure(world, 1);
	CHECK(ExtendedContactFixture::floating(tree, 1, 3, kZero, kZero));
	CHECK(world.addArticulation(tree).isOk());
	CHECK(world.setLinkCollisionShape(tree, 0, &sphere).isOk() && world.setLinkCollisionShape(tree, 2, &sphere).isOk());
	btMultiBodyLinkCollider& a = *world.getLinkCollider(tree, 0);
	btMultiBodyLinkCollider& b = *world.getLinkCollider(tree, 2);
	btPhysXContactRouting& routes = world.getContactRouting();
	CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0);
	CHECK(world.setArticulationSelfCollision(tree, true).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	CHECK(routes.getPreparedManifoldCount() == 1 && routes.getPreparedFrictionRowCount() == 2);
	const btPersistentManifold* manifold = findManifold(s.m_dispatcher, a, b);
	CHECK(manifold && manifold->getContactPoint(0).m_appliedImpulse > 0);
	const uint64_t activeId = manifold->getContactSolverCacheId();
	CHECK(tree.getState().m_rootLinearVelocity.length2() < btScalar(1e-12));
	CHECK(tree.getState().m_rootAngularVelocity.length2() < btScalar(1e-12));
	CHECK(world.setArticulationSelfCollision(tree, false).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 0 && !findManifold(s.m_dispatcher, a, b));
	CHECK(world.setArticulationSelfCollision(tree, true).isOk());
	CHECK(world.stepSimulation(kDt, 0) == 1 && routes.getPreparedManifoldCount() == 1);
	manifold = findManifold(s.m_dispatcher, a, b);
	CHECK(manifold && activeId != manifold->getContactSolverCacheId());
	std::cout << "extended_same_world_manifold_recreated=1 momentum_preserved=1\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"rigid_pairs", rigidPairs}, {"articulation_world_pairs", articulationWorldPairs},
		{"all_tgs_pairs", allTgsPairs}, {"two_substeps", twoSubsteps},
		{"ordinary_joints", ordinaryJoints}, {"articulation_bridge", articulationBridge},
		{"switch_backend", switchBackend}, {"kinematic_params", kinematicParams}, {"eligibility", eligibility},
		{"patch_rigid", patchRigid}, {"patch_articulation", patchArticulation}, {"patch_cache", patchCacheInWorld},
		{"torsional_rigid", torsionalRigid}, {"torsional_articulation", torsionalArticulation},
		{"compliant_rigid", compliantRigid}, {"compliant_articulation", compliantArticulation},
		{"extended_rigid_link", extendedRigidLink}, {"extended_cross_tree", extendedCrossTree},
		{"extended_self_collision", extendedSelfCollision}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0) return test.run() ? 0 : 1;
	return 2;
}
