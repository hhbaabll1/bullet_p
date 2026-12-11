/* Private adapter for the pinned PhysX CPU geometry and PCM. Bullet zlib license. */
#include "btPhysXSceneGeometry.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btCapsuleShape.h"
#include "BulletCollision/CollisionShapes/btConcaveShape.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletCollision/CollisionShapes/btStaticPlaneShape.h"
#include "LinearMath/btAlignedAllocator.h"
#include "GuContactMethodImpl.h"
#include "PxImmediateMode.h"
#include "foundation/PxPhysicsVersion.h"
#include "cooking/PxCooking.h"
#include "extensions/PxDefaultAllocator.h"
#include "foundation/PxErrorCallback.h"
#include "foundation/PxFoundation.h"
#include "geometry/PxGeometryHelpers.h"
#include "geometry/PxGeometryQuery.h"
#include "geometry/PxTriangleMesh.h"
#include <array>
#include <map>
#include <vector>

using namespace physx;

namespace
{
PxVec3 native(const btVector3& v) { return PxVec3(float(v.x()), float(v.y()), float(v.z())); }

PxTransform native(const btTransform& pose)
{
	const btQuaternion q = pose.getRotation();
	return PxTransform(native(pose.getOrigin()), PxQuat(float(q.x()), float(q.y()), float(q.z()), float(q.w())).getNormalized());
}

btVector3 bullet(const PxVec3& v) { return btVector3(v.x, v.y, v.z); }

struct GeometryFoundation : PxErrorCallback
{
	PxDefaultAllocator m_allocator;
	PxFoundation* m_foundation;
	GeometryFoundation() : m_foundation(PxCreateFoundation(PX_PHYSICS_VERSION, m_allocator, *this)) {}
	~GeometryFoundation() { if (m_foundation) m_foundation->release(); }
	void reportError(PxErrorCode::Enum, const char*, const char*, int) override {}
};

std::shared_ptr<GeometryFoundation> foundation()
{
	static const std::shared_ptr<GeometryFoundation> instance = std::make_shared<GeometryFoundation>();
	return instance;
}

// PxGenerateContacts can read the previous allocation while filling the next.
struct CacheBuffer : PxCacheAllocator
{
	PxU8* m_data = 0;
	~CacheBuffer() { btAlignedFree(m_data); }
	PxU8* allocateCacheData(PxU32 size) override
	{
		btAlignedFree(m_data);
		m_data = static_cast<PxU8*>(btAlignedAlloc(size, 16));
		return m_data;
	}
};

struct TriangleSource : btTriangleCallback
{
	std::map<std::array<float, 3>, PxU32> m_vertexIndices;
	std::vector<PxVec3> m_vertices;
	std::vector<PxU32> m_triangles;
	std::vector<std::array<int, 2> > m_features;
	bool m_valid = true;

	void processTriangle(btVector3* triangle, int part, int face) override
	{
		if (!m_valid) return;
		PxVec3 vertices[3] = {native(triangle[0]), native(triangle[1]), native(triangle[2])};
		for (int i = 0; i < 3; ++i)
		{
			const PxVec3& point = vertices[i];
			if (!point.isFinite())
			{
				m_valid = false;
				return;
			}
			const std::array<float, 3> key = {{point.x, point.y, point.z}};
			const auto index = m_vertexIndices.emplace(key, PxU32(m_vertices.size()));
			if (index.second) m_vertices.push_back(point);
			m_triangles.push_back(index.first->second);
		}
		m_features.push_back({{part, face}});
	}
};

struct ContactRecorder : immediate::PxContactRecorder
{
	btAlignedObjectArray<btPhysXSceneGeometryPoint>& m_points;
	const std::vector<std::array<int, 2> >& m_features;
	int m_meshSlot;
	ContactRecorder(btAlignedObjectArray<btPhysXSceneGeometryPoint>& points,
		const std::vector<std::array<int, 2> >& features, int meshSlot)
		: m_points(points), m_features(features), m_meshSlot(meshSlot) {}
	bool recordContacts(const PxContactPoint* contacts, PxU32 count, PxU32) override
	{
		for (PxU32 i = 0; i < count; ++i)
		{
			const PxContactPoint& contact = contacts[i];
			btPhysXSceneGeometryPoint point = {bullet(contact.point), bullet(contact.normal), contact.separation, {-1, -1}, {-1, -1}};
			if (m_meshSlot >= 0 && contact.internalFaceIndex1 < m_features.size())
			{
				const auto& feature = m_features[contact.internalFaceIndex1];
				point.m_part[m_meshSlot] = feature[0];
				point.m_face[m_meshSlot] = feature[1];
			}
			m_points.push_back(point);
		}
		return true;
	}
};
}

struct btPhysXSceneGeometryCache::State
{
	Gu::Cache m_cache;
	CacheBuffer m_data[2];
	unsigned int m_write = 0;
};

btPhysXSceneGeometryCache::btPhysXSceneGeometryCache() {}
btPhysXSceneGeometryCache::~btPhysXSceneGeometryCache() {}
void btPhysXSceneGeometryCache::reset() { m_state.reset(); }

bool btPhysXSceneGeometry::available() { return true; }

struct btPhysXSceneGeometry::State
{
	std::shared_ptr<GeometryFoundation> m_foundation;
	PxGeometryHolder m_geometry;
	btTransform m_localPose = btTransform::getIdentity();
	PxConvexMesh* m_convex = 0;
	PxTriangleMesh* m_mesh = 0;
	std::vector<std::array<int, 2> > m_features;
	~State()
	{
		if (m_convex) m_convex->release();
		if (m_mesh) m_mesh->release();
	}
};

bool btPhysXSceneGeometry::supports(const btCollisionShape& shape)
{
	switch (shape.getShapeType())
	{
		case SPHERE_SHAPE_PROXYTYPE:
		case BOX_SHAPE_PROXYTYPE:
		case CAPSULE_SHAPE_PROXYTYPE:
		case STATIC_PLANE_PROXYTYPE:
		case CONVEX_HULL_SHAPE_PROXYTYPE:
		case TRIANGLE_MESH_SHAPE_PROXYTYPE:
		case SCALED_TRIANGLE_MESH_SHAPE_PROXYTYPE:
		case TERRAIN_SHAPE_PROXYTYPE:
			return true;
		default:
			return false;
	}
}

bool btPhysXSceneGeometry::build(const btCollisionShape& shape)
{
	if (!supports(shape)) return false;
	const auto state = std::make_shared<State>();
	state->m_foundation = foundation();
	if (!state->m_foundation->m_foundation) return false;
	PxGeometryHolder& geometry = state->m_geometry;
	const btVector3 xAxis(1, 0, 0);
	switch (shape.getShapeType())
	{
		case SPHERE_SHAPE_PROXYTYPE:
		{
			const PxSphereGeometry g(float(static_cast<const btSphereShape&>(shape).getRadius()));
			if (!g.isValid()) return false;
			geometry.storeAny(g);
			break;
		}
		case BOX_SHAPE_PROXYTYPE:
		{
			const PxBoxGeometry g(native(static_cast<const btBoxShape&>(shape).getHalfExtentsWithMargin()));
			if (!g.isValid()) return false;
			geometry.storeAny(g);
			break;
		}
		case CAPSULE_SHAPE_PROXYTYPE:
		{
			const btCapsuleShape& capsule = static_cast<const btCapsuleShape&>(shape);
			const PxCapsuleGeometry g(float(capsule.getRadius()), float(capsule.getHalfHeight()));
			if (!g.isValid()) return false;
			btVector3 up(0, 0, 0);
			up[capsule.getUpAxis()] = 1;
			state->m_localPose.setRotation(shortestArcQuat(xAxis, up));
			geometry.storeAny(g);
			break;
		}
		case STATIC_PLANE_PROXYTYPE:
		{
			const btStaticPlaneShape& plane = static_cast<const btStaticPlaneShape&>(shape);
			state->m_localPose.setRotation(shortestArcQuat(xAxis, plane.getPlaneNormal()));
			state->m_localPose.setOrigin(plane.getPlaneNormal() * plane.getPlaneConstant());
			geometry.storeAny(PxPlaneGeometry());
			break;
		}
		case CONVEX_HULL_SHAPE_PROXYTYPE:
		{
			const btConvexHullShape& hull = static_cast<const btConvexHullShape&>(shape);
			std::vector<PxVec3> points;
			points.reserve(hull.getNumPoints());
			for (int i = 0; i < hull.getNumPoints(); ++i)
			{
				const PxVec3 point = native(hull.getScaledPoint(i));
				if (!point.isFinite()) return false;
				points.push_back(point);
			}
			PxConvexMeshDesc desc;
			desc.points.count = PxU32(points.size());
			desc.points.stride = sizeof(PxVec3);
			desc.points.data = points.data();
			desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;
			const PxCookingParams params(PxTolerancesScale{});
			state->m_convex = PxCreateConvexMesh(params, desc);
			if (!state->m_convex) return false;
			geometry.storeAny(PxConvexMeshGeometry(state->m_convex));
			break;
		}
		default:
		{
			TriangleSource triangles;
			const btConcaveShape& mesh = static_cast<const btConcaveShape&>(shape);
			mesh.processAllTriangles(&triangles, btVector3(-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT),
				btVector3(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT));
			if (!triangles.m_valid || triangles.m_features.empty()) return false;
			PxTriangleMeshDesc desc;
			desc.points.count = PxU32(triangles.m_vertices.size());
			desc.points.stride = sizeof(PxVec3);
			desc.points.data = triangles.m_vertices.data();
			desc.triangles.count = PxU32(triangles.m_features.size());
			desc.triangles.stride = 3 * sizeof(PxU32);
			desc.triangles.data = triangles.m_triangles.data();
			const PxCookingParams params(PxTolerancesScale{});
			state->m_mesh = PxCreateTriangleMesh(params, desc);
			if (!state->m_mesh) return false;
			const PxU32* remap = state->m_mesh->getTrianglesRemap();
			for (PxU32 i = 0; i < state->m_mesh->getNbTriangles(); ++i)
				state->m_features.push_back(triangles.m_features[remap ? remap[i] : i]);
			geometry.storeAny(PxTriangleMeshGeometry(state->m_mesh));
			break;
		}
	}
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::supportsPair(const btPhysXSceneGeometry& other) const
{
	if (!m_state || !other.m_state) return false;
	const auto typeA = m_state->m_geometry.getType();
	const auto typeB = other.m_state->m_geometry.getType();
	return !(typeA == PxGeometryType::ePLANE && typeB == PxGeometryType::ePLANE) &&
		!(m_state->m_mesh && (other.m_state->m_mesh || typeB == PxGeometryType::ePLANE)) &&
		!(other.m_state->m_mesh && typeA == PxGeometryType::ePLANE);
}

btScalar btPhysXSceneGeometry::boundsRadius(const btTransform& pose) const
{
	PxBounds3 bounds;
	PxGeometryQuery::computeGeomBounds(bounds, m_state->m_geometry.any(), native(pose * m_state->m_localPose));
	return bounds.getExtents().magnitude();
}

void btPhysXSceneGeometry::generate(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose,
	btScalar contactDistance, btScalar lengthScale, btScalar meshContactMargin, btPhysXSceneGeometryCache& cache,
	btAlignedObjectArray<btPhysXSceneGeometryPoint>& points) const
{
	points.resize(0);
	if (!cache.m_state) cache.m_state.reset(new btPhysXSceneGeometryCache::State);
	auto& state = *cache.m_state;
	const PxGeometry* a = &m_state->m_geometry.any();
	const PxGeometry* b = &other.m_state->m_geometry.any();
	const PxTransform pa = native(pose * m_state->m_localPose);
	const PxTransform pb = native(otherPose * other.m_state->m_localPose);
	const int meshSlot = m_state->m_mesh ? 0 : (other.m_state->m_mesh ? 1 : -1);
	ContactRecorder recorder(points, meshSlot == 0 ? m_state->m_features : other.m_state->m_features, meshSlot);
	immediate::PxGenerateContacts(&a, &b, &pa, &pb, &state.m_cache, 1, recorder, float(contactDistance),
		float(meshContactMargin), float(lengthScale), state.m_data[state.m_write]);
	state.m_write ^= 1;
}

bool btPhysXSceneGeometry::overlap(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose) const
{
	return PxGeometryQuery::overlap(m_state->m_geometry.any(), native(pose * m_state->m_localPose),
		other.m_state->m_geometry.any(), native(otherPose * other.m_state->m_localPose));
}
