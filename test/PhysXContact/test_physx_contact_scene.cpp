#include "btBulletDynamicsCommon.h"
#include "BulletCollision/CollisionShapes/btHeightfieldTerrainShape.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "extended_contact_fixture.h"
#include <cstring>
#include <iostream>

#ifdef BT_TEST_NATIVE_SCENE_CONTACT
#include "PxPhysicsAPI.h"
#include "PxImmediateMode.h"
#endif

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar dt = btScalar(1) / 64;
const btVector3 zero(0, 0, 0);

struct Services
{
	btDefaultCollisionConfiguration m_config;
	btCollisionDispatcher m_dispatcher;
	btDbvtBroadphase m_broadphase;
	Services() : m_dispatcher(&m_config) {}
};

btTransform pose(const btVector3& origin)
{
	btTransform transform = btTransform::getIdentity();
	transform.setOrigin(origin);
	return transform;
}

struct Body : btRigidBody
{
	btDiscreteDynamicsWorld& m_world;
	Body(btDiscreteDynamicsWorld& world, btCollisionShape& shape, btScalar mass, const btVector3& at)
		: btRigidBody(mass, 0, &shape, mass ? btVector3(1, 1, 1) : zero), m_world(world)
	{
		move(at);
		world.addRigidBody(this);
	}
	~Body() { m_world.removeRigidBody(this); }
	void move(const btVector3& at, const btVector3& velocity = zero)
	{
		setCenterOfMassTransform(pose(at));
		setLinearVelocity(velocity);
		setAngularVelocity(zero);
		activate();
	}
};

bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-5); }

const btPersistentManifold* manifold(btDispatcher& dispatcher, const btCollisionObject& a, const btCollisionObject& b)
{
	for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
	{
		const btPersistentManifold* m = dispatcher.getManifoldByIndexInternal(i);
		if (m->getNumContacts() && ((m->getBody0() == &a && m->getBody1() == &b) ||
			(m->getBody0() == &b && m->getBody1() == &a))) return m;
	}
	return 0;
}

template <class World>
bool nativeScene(World& world, bool full, bool patch = true)
{
	world.setGravity(zero);
	return world.getContactRouting().setSceneContactGeneration(true).isOk() &&
		world.getContactRouting().setDefaultBackend(full ? BT_CONSTRAINT_BACKEND_PHYSX_TGS : BT_CONSTRAINT_BACKEND_BULLET, patch).isOk();
}

bool positiveGap()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btSphereShape sphere(btScalar(.5));
	Body fixed(world, sphere, 0, zero);
	Body moving(world, sphere, 1, btVector3(btScalar(1.18), 0, 0));
	btPhysXContactSceneShapeSettings fixedSettings, movingSettings;
	fixedSettings.m_endpoint.m_contactOffset = btScalar(.08);
	fixedSettings.m_endpoint.m_restOffset = btScalar(.03);
	movingSettings.m_endpoint.m_contactOffset = btScalar(.14);
	movingSettings.m_endpoint.m_restOffset = btScalar(.02);
	auto& routes = world.getContactRouting();
	CHECK(routes.setSceneShapeSettings(fixed, fixedSettings).isOk());
	CHECK(routes.setSceneShapeSettings(moving, movingSettings).isOk());
	world.performDiscreteCollisionDetection();
	const auto* marker = manifold(s.m_dispatcher, fixed, moving);
	CHECK(marker && s.m_dispatcher.getNumManifolds() == 1);
	const auto* frame = routes.getSceneContactFrame(*marker);
	CHECK(frame && frame->m_input.m_points.size() == 1);
	CHECK(near(frame->m_contactDistance, btScalar(.22)) && near(frame->m_restDistance, btScalar(.05)));
	CHECK(near(frame->m_input.m_points[0].m_separation, btScalar(.18)));
	moving.setLinearVelocity(btVector3(-12, 0, 0));
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	const auto* impulses = routes.getNormalImpulses(*marker);
	CHECK(impulses && impulses->size() == 1 && (*impulses)[0].m_impulse > 0);
	CHECK(world.getBulletPreparedContactRowCount() == 0 && routes.getSceneFallbackPairCount() == 0);
	std::cout << "positive_gap=0.18 contact_distance=0.22 rest_distance=0.05 impulse=" << (*impulses)[0].m_impulse << '\n';
	moving.move(btVector3(btScalar(1.23), 0, 0));
	world.performDiscreteCollisionDetection();
	CHECK(!manifold(s.m_dispatcher, fixed, moving));
	return true;
}

bool mixedAndFull()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, false));
	world.setTgsIterations(4, 2);
	world.getSolverInfo().m_numIterations = 6;
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, zero);
	Body lower(world, sphere, 1, btVector3(0, btScalar(.49), 0));
	Body upper(world, sphere, 1, btVector3(0, btScalar(1.48), 0));
	ground.setFriction(btScalar(.6));
	lower.setFriction(btScalar(.6));
	upper.setFriction(btScalar(.6));
	auto& routes = world.getContactRouting();
	btPhysXContactPairSettings settings;
	settings.m_enablePatchFriction = true;
	CHECK(routes.setPairBackend(upper, lower, BT_CONSTRAINT_BACKEND_PHYSX_TGS, settings).isOk());
	for (int mode = 0; mode < 2; ++mode)
	{
		lower.move(btVector3(0, btScalar(.49), 0));
		upper.move(btVector3(0, btScalar(1.48), 0), btVector3(0, -4, 0));
		if (mode)
		{
			routes.clearPairBackend(upper, lower);
			CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk());
		}
		CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
		const auto* gp = manifold(s.m_dispatcher, ground, lower);
		const auto* pp = manifold(s.m_dispatcher, lower, upper);
		CHECK(gp && pp && routes.getSceneContactFrame(*pp));
		CHECK((routes.getSceneContactFrame(*gp) != 0) == (mode != 0));
		CHECK(gp->getContactPoint(0).m_appliedImpulse > 0 && pp->getContactPoint(0).m_appliedImpulse > 0);
		CHECK(world.getBulletPreparedContactRowCount() == (mode ? 0 : 1));
		CHECK(routes.getPreparedNormalRowCount() == (mode ? 2 : 1) && routes.getSceneFallbackPairCount() == 0);
		int activeManifolds = 0;
		for (int i = 0; i < s.m_dispatcher.getNumManifolds(); ++i)
			if (s.m_dispatcher.getManifoldByIndexInternal(i)->getNumContacts()) ++activeManifolds;
		CHECK(routes.getPreparedFrictionRowCount() >= 2 && activeManifolds == 2);
		std::cout << "mode=" << (mode ? "full" : "mixed") << " bullet_normal_rows=" << world.getBulletPreparedContactRowCount()
			<< " tgs_normal_rows=" << routes.getPreparedNormalRowCount() << '\n';
	}
	CHECK(routes.setSceneContactGeneration(false).isOk());
	CHECK(s.m_dispatcher.getNumManifolds() == 0);
	return true;
}

bool speculativeCcd()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btSphereShape sphere(btScalar(.5));
	Body fixed(world, sphere, 0, zero);
	Body moving(world, sphere, 1, btVector3(btScalar(1.18), 0, 0));
	auto& routes = world.getContactRouting();
	btPhysXContactSceneShapeSettings settings;
	settings.m_speculativeCcd = true;
	settings.m_endpoint.m_restOffset = btScalar(.005);
	CHECK(routes.setSceneShapeSettings(moving, settings).isOk());
	world.performDiscreteCollisionDetection();
	CHECK(!manifold(s.m_dispatcher, fixed, moving));
	moving.setLinearVelocity(btVector3(btScalar(-12.8), 0, 0));
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	const auto* marker = manifold(s.m_dispatcher, fixed, moving);
	CHECK(marker && marker->getContactPoint(0).m_appliedImpulse > 0);
	const auto* frame = routes.getSceneContactFrame(*marker);
	CHECK(frame && near(frame->m_contactDistance, btScalar(.24)) && near(frame->m_restDistance, btScalar(.005)));
	CHECK(near(frame->m_input.m_speculativeInflation, btScalar(.2)));

	moving.move(btVector3(btScalar(1.18), 0, 0));
	moving.setAngularVelocity(btVector3(0, btScalar(12.8), 0));
	world.performDiscreteCollisionDetection();
	marker = manifold(s.m_dispatcher, fixed, moving);
	CHECK(marker);
	frame = routes.getSceneContactFrame(*marker);
	CHECK(frame && near(frame->m_input.m_speculativeInflation, btScalar(.1) * btSqrt(btScalar(3))));
	CHECK(near(frame->m_restDistance, btScalar(.005)));
	std::cout << "speculative_linear_inflation=0.2 angular_inflation=" << frame->m_input.m_speculativeInflation << '\n';
	moving.setAngularVelocity(zero);
	world.performDiscreteCollisionDetection();
	CHECK(!manifold(s.m_dispatcher, fixed, moving));
	return true;
}

struct Modification : btPhysXContactSceneCallbacks
{
	unsigned int m_flags = BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_SOLVE | BT_PHYSX_SCENE_MODIFY |
		BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST;
	bool m_ignore = false, m_invalid = false;

	unsigned int filterPair(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&, bool) override { return m_flags; }
	void modifyContacts(const btPhysXContactSceneShape& a, const btPhysXContactSceneShape&, btPhysXContactSceneEdit& edit) override
	{
		const int dynamicSlot = a.m_object->isStaticObject() ? 1 : 0;
		edit.m_inverseMassScale[dynamicSlot] = btScalar(.5);
		edit.m_inverseInertiaScale[dynamicSlot] = btScalar(.75);
		edit.m_hasTargetVelocity = true;
		for (int i = 0; i < edit.m_count; ++i)
		{
			auto& point = edit.m_points[i];
			point.m_hasMaxImpulse = true;
			point.m_maxImpulse = m_invalid ? -1 : btScalar(.25);
			point.m_targetVelocity = btVector3(dynamicSlot ? -1 : 1, 0, 0);
			if (m_ignore) edit.ignore(i);
		}
	}
};

bool modifyAndFilter()
{
	Services s;
	Modification callbacks;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, zero);
	Body moving(world, sphere, 1, btVector3(0, btScalar(.49), 0));
	moving.setLinearVelocity(btVector3(0, -4, 0));
	auto& routes = world.getContactRouting();
	routes.setSceneCallbacks(&callbacks);
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getSceneEvents().size() == 1 && routes.getSceneEvents()[0].m_type == BT_PHYSX_SCENE_TOUCH_FOUND);
	const auto* marker = manifold(s.m_dispatcher, ground, moving);
	CHECK(marker && near(marker->getContactPoint(0).m_appliedImpulse, btScalar(.25)));
	const auto* frame = routes.getSceneContactFrame(*marker);
	CHECK(frame && frame->m_input.m_hasTargetVelocity && frame->m_input.m_disableStrongFriction);
	const int slot = marker->getBody0() == &moving ? 0 : 1;
	CHECK(near(frame->m_input.m_endpoints[slot].m_inverseMassScale, btScalar(.5)));
	CHECK(near(frame->m_input.m_endpoints[slot].m_inverseInertiaScale, btScalar(.75)));
	CHECK(near(moving.getLinearVelocity().y(), btScalar(-3.875)));
	callbacks.m_ignore = true;
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getSceneEvents().size() == 1 && routes.getSceneEvents()[0].m_type == BT_PHYSX_SCENE_TOUCH_PERSISTS &&
		routes.getSceneEvents()[0].m_detectedPoints == 1 && !routes.getSceneEvents()[0].m_manifold);
	CHECK(routes.getSceneEvents()[0].m_frame && !routes.getSceneEvents()[0].m_frame->m_input.m_points.size());
	CHECK(!manifold(s.m_dispatcher, ground, moving) && routes.getPreparedNormalRowCount() == 0);
	callbacks.m_flags = 0;
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getSceneEvents().size() == 1 && routes.getSceneEvents()[0].m_type == BT_PHYSX_SCENE_TOUCH_LOST);
	CHECK(s.m_dispatcher.getNumManifolds() == 0);
	callbacks.m_flags = BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_SOLVE | BT_PHYSX_SCENE_MODIFY;
	callbacks.m_invalid = true;
	callbacks.m_ignore = false;
	moving.move(btVector3(0, btScalar(.45), 0));
	world.stepSimulation(dt, 0);
	CHECK(routes.getStatus().m_code == BT_CONSTRAINT_INVALID_PARAMETER && s.m_dispatcher.getNumManifolds() == 0);
	return true;
}

bool trigger()
{
	Services s;
	Modification callbacks;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btSphereShape sphere(btScalar(.5));
	Body sensor(world, sphere, 0, zero);
	Body moving(world, sphere, 1, btVector3(btScalar(1.1), 0, 0));
	auto& routes = world.getContactRouting();
	btPhysXContactSceneShapeSettings settings;
	settings.m_trigger = true;
	settings.m_endpoint.m_contactOffset = btScalar(.2);
	CHECK(routes.setSceneShapeSettings(sensor, settings).isOk());
	routes.setSceneCallbacks(&callbacks);
	world.performDiscreteCollisionDetection();
	CHECK(routes.getSceneEvents().size() == 0);
	moving.move(btVector3(btScalar(.95), 0, 0));
	world.performDiscreteCollisionDetection();
	CHECK(routes.getSceneEvents().size() == 1 && routes.getSceneEvents()[0].m_trigger &&
		routes.getSceneEvents()[0].m_type == BT_PHYSX_SCENE_TOUCH_FOUND);
	world.performDiscreteCollisionDetection();
	CHECK(routes.getSceneEvents().size() == 0 && s.m_dispatcher.getNumManifolds() == 0);
	moving.move(btVector3(5, 0, 0));
	world.performDiscreteCollisionDetection();
	CHECK(routes.getSceneEvents().size() == 1 && routes.getSceneEvents()[0].m_trigger &&
		routes.getSceneEvents()[0].m_type == BT_PHYSX_SCENE_TOUCH_LOST);
	btConeShape cone(btScalar(.5), 1);
	Body unsupported(world, cone, 1, btVector3(btScalar(.2), 0, 0));
	world.performDiscreteCollisionDetection();
	CHECK(routes.getStatus().m_code == BT_CONSTRAINT_UNSUPPORTED && routes.getSceneFallbackPairCount() == 0);
	CHECK(!manifold(s.m_dispatcher, sensor, unsupported) && s.m_dispatcher.getNumManifolds() == 0);
	return true;
}

struct FaceMaterial : btPhysXContactSceneCallbacks
{
	int m_faces = 0;
	void sampleMaterial(const btPhysXContactSceneShape&, int part, int face, btPhysXContactShapeMaterial& material) override
	{
		if (part == 0 && 0 <= face && face < 4)
		{
			m_faces |= 1 << face;
			material.m_values.m_dynamicFriction = material.m_values.m_staticFriction = btScalar(.1) * (face + 1);
			material.m_frictionCombine = BT_PHYSX_CONTACT_MIN;
		}
	}
};

bool meshAndFullStream()
{
	Services s;
	FaceMaterial callbacks;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btTriangleMesh mesh;
	mesh.addTriangle(btVector3(-2, 0, -2), btVector3(-2, 0, 2), btVector3(2, 0, 2));
	mesh.addTriangle(btVector3(-2, 0, -2), btVector3(2, 0, 2), btVector3(2, 0, -2));
	mesh.addTriangle(btVector3(0, -2, -2), btVector3(0, 2, -2), btVector3(0, 2, 2));
	mesh.addTriangle(btVector3(0, -2, -2), btVector3(0, 2, 2), btVector3(0, -2, 2));
	btBvhTriangleMeshShape meshShape(&mesh, true);
	btBoxShape box(btVector3(btScalar(.5), btScalar(.5), btScalar(.5)));
	Body ground(world, meshShape, 0, zero);
	Body moving(world, box, 1, btVector3(btScalar(.48), btScalar(.48), 0));
	moving.setLinearVelocity(btVector3(-2, -2, 0));
	auto& routes = world.getContactRouting();
	routes.setSceneCallbacks(&callbacks);
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	const auto* marker = manifold(s.m_dispatcher, ground, moving);
	CHECK(marker && routes.getSceneFallbackPairCount() == 0);
	const auto* frame = routes.getSceneContactFrame(*marker);
	CHECK(frame && (callbacks.m_faces & 3) && (callbacks.m_faces & 12));
	CHECK(frame->m_input.m_points.size() > marker->getNumContacts() && marker->getNumContacts() == 4);
	const auto* impulses = routes.getNormalImpulses(*marker);
	CHECK(impulses && impulses->size() == frame->m_input.m_points.size() && routes.getPreparedNormalRowCount() == impulses->size());
	const int slot = marker->getBody0() == &ground ? 0 : 1;
	for (int i = 0; i < frame->m_input.m_points.size(); ++i)
	{
		const auto& p = frame->m_input.m_points[i];
		CHECK(p.m_faceIndex[slot] < 4 && p.m_faceIndex[1 - slot] == UINT32_MAX &&
			near(p.m_material.m_dynamicFriction, btScalar(.1) * (p.m_faceIndex[slot] + 1)));
	}
	std::cout << "native_points=" << impulses->size() << " bullet_marker_points=" << marker->getNumContacts()
		<< " original_face_mask=" << callbacks.m_faces << '\n';
	return true;
}

bool compound()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	btCompoundShape compound;
	compound.addChildShape(pose(btVector3(-1, 0, 0)), &sphere);
	compound.addChildShape(pose(btVector3(1, 0, 0)), &sphere);
	Body ground(world, plane, 0, zero);
	Body moving(world, compound, 1, btVector3(0, btScalar(.49), 0));
	auto& routes = world.getContactRouting();
	world.performDiscreteCollisionDetection();
	CHECK(s.m_dispatcher.getNumManifolds() == 2);
	const auto* m0 = s.m_dispatcher.getManifoldByIndexInternal(0);
	const auto* m1 = s.m_dispatcher.getManifoldByIndexInternal(1);
	const auto* a = routes.getSceneContactFrame(*m0);
	const auto* b = routes.getSceneContactFrame(*m1);
	CHECK(a && b && a->m_input.m_points.size() == 1 && b->m_input.m_points.size() == 1);
	const int slot = m0->getBody0() == &moving ? 0 : 1;
	CHECK(a->m_key.m_shapes[slot].m_shapeId != b->m_key.m_shapes[slot].m_shapeId);
	CHECK(near(btFabs(a->m_input.m_points[0].m_position.x() - b->m_input.m_points[0].m_position.x()), 2));
	compound.removeChildShapeByIndex(1);
	routes.invalidateSceneGeometry(moving);
	world.performDiscreteCollisionDetection();
	CHECK(s.m_dispatcher.getNumManifolds() == 1 && routes.getSceneFallbackPairCount() == 0);
	world.removeRigidBody(&moving);
	CHECK(s.m_dispatcher.getNumManifolds() == 0);
	world.addRigidBody(&moving);
	return true;
}

bool geometryShapes()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	auto& routes = world.getContactRouting();
	{
		btStaticPlaneShape plane(btVector3(0, 1, 0), btScalar(.2));
		btCapsuleShape capsule(btScalar(.25), btScalar(.8));
		btConvexHullShape hull;
		for (int x : {-1, 1})
			for (int y : {-1, 1})
				for (int z : {-1, 1})
					hull.addPoint(btVector3(x, y, z) * btScalar(.5), false);
		hull.recalcLocalAabb();
		hull.setMargin(btScalar(.1));
		Body ground(world, plane, 0, zero);
		Body cap(world, capsule, 1, btVector3(-3, btScalar(.84), 0));
		Body convex(world, hull, 1, btVector3(3, btScalar(.69), 0));
		world.performDiscreteCollisionDetection();
		const auto* a = manifold(s.m_dispatcher, ground, cap);
		const auto* b = manifold(s.m_dispatcher, ground, convex);
		CHECK(a && b && routes.getSceneFallbackPairCount() == 0);
		const auto* capFrame = routes.getSceneContactFrame(*a);
		const auto* hullFrame = routes.getSceneContactFrame(*b);
		CHECK(capFrame && hullFrame && capFrame->m_input.m_points.size() == 1);
		CHECK(near(capFrame->m_input.m_points[0].m_separation, btScalar(-.01)));
		CHECK(hullFrame->m_input.m_points.size() >= 3 && near(hullFrame->m_input.m_points[0].m_separation, btScalar(-.01)));
	}
	const float heights[] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
	btHeightfieldTerrainShape terrain(3, 3, heights, btScalar(0), btScalar(0), 1, false);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, terrain, 0, zero);
	Body moving(world, sphere, 1, btVector3(btScalar(.2), btScalar(.49), btScalar(.1)));
	world.performDiscreteCollisionDetection();
	const auto* a = manifold(s.m_dispatcher, ground, moving);
	CHECK(a && routes.getSceneFallbackPairCount() == 0);
	const auto* frame = routes.getSceneContactFrame(*a);
	CHECK(frame && frame->m_input.m_points.size() >= 1);
	const int slot = a->getBody0() == &ground ? 0 : 1;
	CHECK(frame->m_input.m_points[0].m_faceIndex[slot] != UINT32_MAX);
	std::cout << "native_capsule_and_hull_separation=-0.01 triangulated_heightfield_points=" << frame->m_input.m_points.size() << '\n';
	return true;
}

bool compliantAndTwist()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, zero);
	Body moving(world, sphere, 2, btVector3(0, btScalar(.48), 0));
	auto& routes = world.getContactRouting();
	btPhysXContactSceneShapeSettings settings;
	settings.m_endpoint.m_torsionalPatchRadius = btScalar(.2);
	settings.m_endpoint.m_minTorsionalPatchRadius = btScalar(.05);
	settings.m_material.m_values.m_restitution = -400;
	settings.m_material.m_values.m_damping = 15;
	settings.m_material.m_values.m_staticFriction = btScalar(.8);
	settings.m_material.m_values.m_dynamicFriction = btScalar(.5);
	for (int mode = 0; mode < 2; ++mode)
	{
		settings.m_material.m_values.m_flags = mode ? BT_PHYSX_CONTACT_ACCELERATION_SPRING : 0;
		CHECK(routes.setSceneShapeSettings(ground, settings).isOk());
		moving.move(btVector3(0, btScalar(.48), 0), btVector3(2, -3, 0));
		moving.setAngularVelocity(btVector3(0, 4, 0));
		CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
		const auto* a = manifold(s.m_dispatcher, ground, moving);
		CHECK(a && world.getBulletPreparedContactRowCount() == 0 && routes.getPreparedTorsionalRowCount() == 1);
		const auto* frame = routes.getSceneContactFrame(*a);
		CHECK(frame && frame->m_input.m_points.size() == 1);
		CHECK(frame->m_input.m_points[0].m_material.getSpringMode() ==
			(mode ? BT_CONSTRAINT_ACCELERATION_SPRING : BT_CONSTRAINT_FORCE_SPRING));
		CHECK(routes.getFrictionImpulses(*a) && routes.getTorsionalImpulses(*a) &&
			a->getContactPoint(0).m_appliedImpulse > 0 && moving.getAngularVelocity().y() < 4);
	}
	return true;
}

bool articulation()
{
	Services s;
	btPhysXArticulationConstraintSolver solver;
	btPhysXArticulationDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, solver, &s.m_config);
	CHECK(nativeScene(world, true));
	CHECK(world.setContactTgsIterations(4, 2).isOk());
	btPhysXArticulation tree;
	CHECK(ExtendedContactFixture::slider(tree, 1, btScalar(.48), 2, -3));
	CHECK(world.addArticulation(tree).isOk());
	btStaticPlaneShape plane(btVector3(1, 0, 0), 0);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, zero);
	CHECK(world.setLinkCollisionShape(tree, 1, &sphere).isOk());
	const auto* link = world.getLinkCollider(tree, 1);
	auto& routes = world.getContactRouting();
	CHECK(world.stepSimulation(dt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	const auto* marker = manifold(s.m_dispatcher, ground, *link);
	CHECK(marker && routes.getPreparedNormalRowCount() == 1 && routes.getSceneFallbackPairCount() == 0);
	const auto* frame = routes.getSceneContactFrame(*marker);
	const int slot = marker->getBody0() == link ? 0 : 1;
	CHECK(frame && frame->m_input.m_endpoints[slot].m_type == BT_PHYSX_CONTACT_ARTICULATION &&
		frame->m_key.m_shapes[slot].m_object.m_link == 0);
	CHECK(marker->getContactPoint(0).m_appliedImpulse > 0 && tree.getState().m_jointVelocity[0] > -3);
	std::cout << "scene_link=0 impulse=" << marker->getContactPoint(0).m_appliedImpulse
		<< " joint_velocity=" << tree.getState().m_jointVelocity[0] << '\n';
	const btVector3 linkPosition = tree.getLinkState(1)->m_comWorld.getOrigin();
	Body rigid(world, sphere, 1, linkPosition + btVector3(0, btScalar(.98), 0));
	rigid.setLinearVelocity(btVector3(-2, -2, 0));
	CHECK(routes.setPairBackend(ground, rigid, BT_CONSTRAINT_BACKEND_BULLET).isOk());
	CHECK(world.stepSimulation(dt, 0) == 1 && world.getArticulationStatus().isOk() && routes.getStatus().isOk());
	const auto* native = manifold(s.m_dispatcher, *link, rigid);
	const auto* bullet = manifold(s.m_dispatcher, ground, rigid);
	CHECK(native && bullet && routes.getSceneContactFrame(*native) && !routes.getSceneContactFrame(*bullet));
	CHECK(native->getContactPoint(0).m_appliedImpulse > 0 && bullet->getContactPoint(0).m_appliedImpulse > 0);
	CHECK(routes.getSceneFallbackPairCount() == 0);
	CHECK(world.removeArticulation(tree).isOk() && s.m_dispatcher.getNumManifolds() == 1);
	return true;
}

bool fallback()
{
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btStaticPlaneShape plane(btVector3(0, 1, 0), 0);
	btConeShape cone(btScalar(.5), 1);
	btSphereShape sphere(btScalar(.5));
	Body ground(world, plane, 0, zero);
	Body unsupported(world, cone, 1, btVector3(-3, btScalar(.4), 0));
	Body ccd(world, sphere, 1, btVector3(3, btScalar(.4), 0));
	ccd.setCcdMotionThreshold(btScalar(.05));
	ccd.setCcdSweptSphereRadius(btScalar(.4));
	unsupported.setLinearVelocity(btVector3(0, -2, 0));
	ccd.setLinearVelocity(btVector3(0, -2, 0));
	auto& routes = world.getContactRouting();
	CHECK(world.stepSimulation(dt, 0) == 1 && routes.getStatus().isOk());
	CHECK(routes.getSceneFallbackPairCount() == 2 && routes.getPreparedNormalRowCount() == 0);
	const auto* a = manifold(s.m_dispatcher, ground, unsupported);
	const auto* b = manifold(s.m_dispatcher, ground, ccd);
	CHECK(a && b && !routes.getSceneContactFrame(*a) && !routes.getSceneContactFrame(*b));
	CHECK(a->getContactPoint(0).m_appliedImpulse > 0 && b->getContactPoint(0).m_appliedImpulse > 0);
	return true;
}

#ifdef BT_TEST_NATIVE_SCENE_CONTACT
struct NativeCache : physx::PxCacheAllocator
{
	void* m_previous = 0;
	void* m_current = 0;
	~NativeCache() { btAlignedFree(m_previous); btAlignedFree(m_current); }
	physx::PxU8* allocateCacheData(physx::PxU32 bytes) override
	{
		btAlignedFree(m_previous);
		m_previous = m_current;
		m_current = btAlignedAlloc(bytes, 16);
		return static_cast<physx::PxU8*>(m_current);
	}
};

struct NativePoints : physx::immediate::PxContactRecorder
{
	btAlignedObjectArray<physx::PxContactPoint> m_points;
	bool recordContacts(const physx::PxContactPoint* points, physx::PxU32 size, physx::PxU32) override
	{
		for (physx::PxU32 i = 0; i < size; ++i) m_points.push_back(points[i]);
		return true;
	}
};

bool comparePcm()
{
	using namespace physx;
	Services s;
	btPhysXTgsDynamicsWorld world(&s.m_dispatcher, &s.m_broadphase, &s.m_config);
	CHECK(nativeScene(world, true));
	btBoxShape box(btVector3(btScalar(.5), btScalar(.5), btScalar(.5)));
	Body fixed(world, box, 0, zero);
	Body moving(world, box, 1, btVector3(0, btScalar(.99), 0));
	btPhysXContactSceneShapeSettings settings;
	settings.m_endpoint.m_contactOffset = btScalar(.05);
	auto& routes = world.getContactRouting();
	CHECK(routes.setSceneShapeSettings(fixed, settings).isOk() && routes.setSceneShapeSettings(moving, settings).isOk());
	const PxBoxGeometry nativeBox(.5f, .5f, .5f);
	const PxGeometry* geometry = &nativeBox;
	const PxTransform identity(PxIdentity);
	PxCache cache;
	NativeCache allocator;
	btScalar maxError = 0;
	int totalPoints = 0, empty = 0;
	for (int i = 0; i < 24; ++i)
	{
		const float x = (i % 8) * .008f;
		const float y = i >= 8 && i < 12 ? 1.5f : .99f + (i % 8) * .009f;
		const float angle = (i % 12) * .009f;
		const btQuaternion rotation(btVector3(0, 0, 1), btScalar(angle));
		btTransform t(rotation, btVector3(x, y, 0));
		moving.setCenterOfMassTransform(t);
		world.performDiscreteCollisionDetection();
		const PxTransform nativePose(PxVec3(x, y, 0), PxQuat(angle, PxVec3(0, 0, 1)));
		NativePoints reference;
		CHECK(PxGenerateContacts(&geometry, &geometry, &identity, &nativePose, &cache, 1, reference, .1f, .01f, 1.f, allocator));
		const auto* marker = manifold(s.m_dispatcher, fixed, moving);
		if (!reference.m_points.size())
		{
			CHECK(!marker);
			++empty;
			continue;
		}
		CHECK(marker && marker->getBody0() == &fixed);
		const auto* frame = routes.getSceneContactFrame(*marker);
		CHECK(frame && frame->m_input.m_points.size() == reference.m_points.size());
		for (int p = 0; p < reference.m_points.size(); ++p)
		{
			const auto& a = frame->m_input.m_points[p];
			const auto& b = reference.m_points[p];
			maxError = btMax(maxError, btFabs(a.m_separation - b.separation));
			for (int axis = 0; axis < 3; ++axis)
			{
				maxError = btMax(maxError, btFabs(a.m_position[axis] - b.point[axis]));
				maxError = btMax(maxError, btFabs(a.m_normal[axis] - b.normal[axis]));
			}
			++totalPoints;
		}
	}
	std::cout << "pcm_frames=24 pcm_points=" << totalPoints << " empty_frames=" << empty << " max_error=" << maxError << '\n';
	CHECK(totalPoints > 40 && empty == 4 && maxError < btScalar(2e-5));
	return true;
}

bool sdkPcm()
{
	physx::PxDefaultAllocator allocator;
	physx::PxDefaultErrorCallback errors;
	physx::PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errors);
	CHECK(foundation);
	const bool result = comparePcm();
	foundation->release();
	return result;
}
#endif
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"positive_gap", positiveGap}, {"mixed_and_full", mixedAndFull}, {"speculative_ccd", speculativeCcd}, {"modify_filter", modifyAndFilter},
		{"trigger", trigger}, {"mesh_stream", meshAndFullStream}, {"compound", compound},
		{"geometry_shapes", geometryShapes}, {"compliant_twist", compliantAndTwist},
		{"articulation", articulation}, {"fallback", fallback},
#ifdef BT_TEST_NATIVE_SCENE_CONTACT
		{"sdk_pcm", sdkPcm},
#endif
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (!std::strcmp(argv[1], test.name)) return test.run() ? 0 : 1;
	return 2;
}
