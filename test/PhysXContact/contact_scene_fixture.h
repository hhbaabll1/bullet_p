#ifndef BT_TEST_CONTACT_SCENE_FIXTURE_H
#define BT_TEST_CONTACT_SCENE_FIXTURE_H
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

#endif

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
	~Body() { if (getWorldArrayIndex()>=0) m_world.removeRigidBody(this); }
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

}
#endif
