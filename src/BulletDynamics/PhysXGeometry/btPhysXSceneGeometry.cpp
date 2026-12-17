/* Private adapter for the pinned PhysX CPU geometry and PCM. Bullet zlib license. */
#include "btPhysXSceneGeometry.h"
#include "btPhysXGeometryLegacy.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btCapsuleShape.h"
#include "BulletCollision/CollisionShapes/btConcaveShape.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletCollision/CollisionShapes/btStaticPlaneShape.h"
#include "LinearMath/btAlignedAllocator.h"
#include "GuContactMethodImpl.h"
#include "GuCCDSweepConvexMesh.h"
#include "GuConvexMesh.h"
#include "GuBounds.h"
#include "PxImmediateMode.h"
#include "foundation/PxPhysicsVersion.h"
#include "cooking/PxCooking.h"
#include "extensions/PxDefaultAllocator.h"
#include "foundation/PxErrorCallback.h"
#include "foundation/PxFoundation.h"
#include "geometry/PxGeometryHelpers.h"
#include "geometry/PxGeometryQuery.h"
#include "geometry/PxTriangleMesh.h"
#include "geometry/PxHeightField.h"
#include "geometry/PxHeightFieldDesc.h"
#include "geomutils/PxContactBuffer.h"
#include <cmath>
#include <cstring>
#include <limits>
#include <array>
#include <map>
#include <vector>

using namespace physx;

namespace
{
PxVec3 native(const btVector3& v) { return PxVec3(float(v.x()), float(v.y()), float(v.z())); }

bool validPose(const btTransform& pose)
{
	const auto& basis = pose.getBasis();
	if (!native(pose.getOrigin()).isFinite() || btFabs(basis.determinant()-1)>btScalar(1e-5)) return false;
	for (int i=0; i<3; ++i)
		if (!native(basis[i]).isFinite() || btFabs(basis[i].length2()-1)>btScalar(1e-5) ||
			btFabs(basis[i].dot(basis[(i+1)%3]))>btScalar(1e-5)) return false;
	return true;
}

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

btTransform bullet(const PxTransform& t)
{
	return btTransform(btQuaternion(t.q.x,t.q.y,t.q.z,t.q.w),bullet(t.p));
}

// The query-specific peer and validation state never live in the shared asset.
struct CustomAdapter : PxCustomGeometry::Callbacks
{
	const btPhysXCustomContactGeometry* callback = nullptr;
	const btPhysXSceneGeometry* peer = nullptr;
	mutable bool valid = true;
	PxCustomGeometry::Type getCustomType() const override
	{
		static const PxCustomGeometry::Type type;
		return type;
	}
	PxBounds3 getLocalBounds(const PxGeometry&) const override
	{
		btVector3 lo,hi;
		callback->getLocalBounds(lo,hi);
		return PxBounds3(native(lo),native(hi));
	}
	bool generateContacts(const PxGeometry&, const PxGeometry&, const PxTransform& a, const PxTransform& b,
		PxReal distance, PxReal margin, PxReal scale, PxContactBuffer& output) const override
	{
		btPhysXCustomContactQuery query = {*peer,bullet(a),bullet(b),distance,margin,scale};
		btPhysXCustomContactBuffer points;
		const bool touch = callback->generateContacts(query,points);
		if (!points.valid() || touch != (points.size() != 0))
		{
			valid = false;
			return false;
		}
		for (int i = 0; i < points.size(); ++i)
		{
			const auto& p = points[i];
			if (!output.contact(native(p.m_position),native(p.m_normal),float(p.m_separation),PxU32(p.m_face[1])))
			{
				valid = false;
				return false;
			}
		}
		return touch;
	}
	bool overlap(const PxGeometry&, const PxTransform& a, const PxGeometry&, const PxTransform& b,
		PxOverlapThreadContext*) const override
	{
		const btPhysXCustomContactQuery query = {*peer,bullet(a),bullet(b),0,0,0};
		return callback->overlap(query);
	}
	bool usePersistentContactManifold(const PxGeometry&, PxReal& threshold) const override
	{
		btScalar value = threshold;
		if (!callback->usePersistentContactManifold(value)) return false;
		if (!PxIsFinite(float(value)) || value < 0) { valid=false; return false; }
		threshold = float(value);
		return true;
	}
	PxU32 raycast(const PxVec3&,const PxVec3&,const PxGeometry&,const PxTransform&,PxReal,PxHitFlags,
		PxU32,PxGeomRaycastHit*,PxU32,PxRaycastThreadContext*) const override { return 0; }
	bool sweep(const PxVec3& dir, PxReal length, const PxGeometry&, const PxTransform& a, const PxGeometry&,
		const PxTransform& b, PxGeomSweepHit& out, PxHitFlags, PxReal, PxSweepThreadContext*) const override
	{
		btPhysXCustomContactQuery query = {*peer,bullet(a),bullet(b),0,0,1};
		btVector3 p(0,0,0), n(0,0,0);
		btScalar distance = 0;
		int face = -1;
		if (!callback->sweep(query,bullet(dir),length,p,n,distance,face)) return false;
		valid = native(p).isFinite() && native(n).isFinite() && btFabs(n.length2()-1)<btScalar(1e-4) &&
			PxIsFinite(float(distance)) && distance>=0 && distance<=length && face>=-1;
		if (!valid) return false;
		out.position = native(p);
		out.normal = native(n);
		out.distance = float(distance);
		out.faceIndex = PxU32(face);
		return true;
	}
	void visualize(const PxGeometry&,PxRenderOutput&,const PxTransform&,const PxBounds3&) const override {}
	void computeMassProperties(const PxGeometry&,PxMassProperties&) const override {}
};

struct GeometryArg
{
	CustomAdapter adapter;
	PxCustomGeometry custom;
	const PxGeometry* geometry;
	GeometryArg(const PxGeometry& g, const btPhysXCustomContactGeometry* callback, const btPhysXSceneGeometry& peer)
		: custom(adapter), geometry(callback ? &custom : &g)
	{
		adapter.callback=callback;
		adapter.peer=&peer;
	}
};

// Gu::SDF allocates from dimensions, then the cooker gathers the supplied
// counts (dense uses the dimensions again). Check both before handing off.
bool sdfProduct(PxU32& value, PxU32 factor)
{
	if (!factor || value > UINT32_MAX/factor) return false;
	value *= factor;
	return true;
}

bool sdfStream(const btPhysXSdfBuffer& src, PxU32 count, PxU32 width, PxBoundedData& dst)
{
	if (!count) return !src.m_data && !src.m_sizeBytes;
	const PxU32 stride = src.m_stride ? src.m_stride : width;
	if (!src.m_data || stride < width || count > UINT32_MAX/width ||
		count > std::numeric_limits<size_t>::max()/stride) return false;
	const size_t span = size_t(count)*stride;
	if (src.m_sizeBytes < span-stride+width || src.m_sizeBytes > span) return false;
	dst.data = src.m_data;
	dst.count = count;
	dst.stride = stride;
	return true;
}

template<class T>
T sdfElement(const PxBoundedData& stream, PxU32 index)
{
	T value;
	std::memcpy(&value, static_cast<const PxU8*>(stream.data)+size_t(index)*stream.stride, sizeof(T));
	return value;
}

bool importSdf(const btPhysXSdfData& src, PxSDFDesc& out)
{
	const PxU32 s = out.subgridSize;
	const auto& d = src.m_dims;
	const auto& blocks = src.m_subgridTextureBlocks;
	out.dims = {d[0],d[1],d[2]};
	out.meshLower = native(src.m_meshLower);
	out.sdfSubgrids3DTexBlockDim = {blocks[0],blocks[1],blocks[2]};
	out.subgridsMinSdfValue = src.m_subgridsMinSdfValue;
	out.subgridsMaxSdfValue = src.m_subgridsMaxSdfValue;
	const float range = out.subgridsMaxSdfValue-out.subgridsMinSdfValue;
	if (!out.meshLower.isFinite() || !PxIsFinite(1.f/out.spacing) || !PxIsFinite(range) || range < 0) return false;

	PxU32 samples = 1, slots = s ? 1 : 0, blockSamples = 1;
	const bool hasTexture = blocks[0] || blocks[1] || blocks[2];
	PxU32 bytes = hasTexture ? PxU32(out.bitsPerSubgridPixel) : 0;
	for (unsigned i=0; i<3; ++i)
	{
		// CollisionSDF interpolates two neighbours per axis. Dense samples
		// are cell centred, sparse dimensions count fine cells between nodes.
		if (d[i] > INT32_MAX || (s ? (!d[i] || d[i]%s) : d[i]<2)) return false;
		const float upper = out.meshLower[i]+out.spacing*float(s ? d[i] : d[i]-1);
		if (!PxIsFinite(upper) || upper <= out.meshLower[i]) return false;
		if (!sdfProduct(samples,s ? d[i]/s+1 : d[i])) return false;
		if (s && (!sdfProduct(slots,d[i]/s) || !sdfProduct(blockSamples,s+1))) return false;
		if (hasTexture && (!s || blocks[i]>1024 || !sdfProduct(bytes,blocks[i]) || !sdfProduct(bytes,s+1))) return false;
	}
	// Non-watertight meshes also need a float scratch block for mass properties.
	if (blockSamples > UINT32_MAX/sizeof(float) ||
		!sdfStream(src.m_sdf,samples,sizeof(PxReal),out.sdf) ||
		!sdfStream(src.m_startSlots,slots,sizeof(PxU32),out.sdfStartSlots) ||
		!sdfStream(src.m_subgrids,bytes,1,out.sdfSubgrids) || !out.isValid()) return false;

	for (PxU32 i=0; i<samples; ++i)
		if (!PxIsFinite(sdfElement<PxReal>(out.sdf,i))) return false;
	for (PxU32 i=0; i<slots; ++i)
	{
		const PxU32 slot = sdfElement<PxU32>(out.sdfStartSlots,i);
		if (slot == UINT32_MAX) continue;
		if ((slot&1023)>=blocks[0] || ((slot>>10)&1023)>=blocks[1] || (slot>>20)>=blocks[2]) return false;
	}
	if (out.bitsPerSubgridPixel == PxSdfBitsPerSubgridPixel::e32_BIT_PER_PIXEL)
	{
		// PxSDFDesc::sdfSubgrids is a byte stream even for float pixels.
		for (PxU32 i=0; i<bytes; i+=sizeof(PxReal))
		{
			PxReal value;
			for (PxU32 j=0; j<sizeof(value); ++j)
				reinterpret_cast<PxU8*>(&value)[j] = sdfElement<PxU8>(out.sdfSubgrids,i+j);
			if (!PxIsFinite(value)) return false;
		}
	}
	return true;
}

bool sdfParameters(const btPhysXSdfSettings& settings, const std::vector<PxVec3>& vertices, PxSDFDesc& out)
{
	if (vertices.empty() || !PxIsFinite(float(settings.m_spacing)) || float(settings.m_spacing) <= 0) return false;
	switch (settings.m_bitsPerPixel)
	{
		case 8: out.bitsPerSubgridPixel=PxSdfBitsPerSubgridPixel::e8_BIT_PER_PIXEL; break;
		case 16: out.bitsPerSubgridPixel=PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL; break;
		case 32: out.bitsPerSubgridPixel=PxSdfBitsPerSubgridPixel::e32_BIT_PER_PIXEL; break;
		default: return false;
	}
	out.spacing = float(settings.m_spacing);
	out.subgridSize = settings.m_subgridSize;
	if (settings.m_precomputed) return importSdf(*settings.m_precomputed,out);
	if (!PxIsFinite(float(settings.m_narrowBand)) || settings.m_narrowBand < 0 || !settings.m_threads) return false;
	out.narrowBandThicknessRelativeToSdfBoundsDiagonal = float(settings.m_narrowBand);
	out.numThreadsForSdfConstruction = settings.m_threads;
	PxBounds3 bounds = PxBounds3::empty();
	for (const auto& p : vertices) bounds.include(p);
	if (settings.m_useBounds)
	{
		const PxVec3 lo = native(settings.m_min), hi = native(settings.m_max);
		if (!lo.isFinite() || !hi.isFinite() || lo.x>=hi.x || lo.y>=hi.y || lo.z>=hi.z) return false;
		bounds = PxBounds3(lo,hi);
		out.sdfBounds = bounds;
	}
	// The cooker indexes its voxel grid and byte counts with 32-bit values.
	const PxVec3 size = bounds.maximum - bounds.minimum;
	double cells = 1;
	for (unsigned i=0; i<3; ++i)
	{
		if (size[i] <= 0 || !PxIsFinite(size[i])) return false;
		cells *= std::ceil(double(size[i]) / out.spacing / .9999) + 4.0 + 2.0*out.subgridSize;
	}
	return cells <= double(UINT32_MAX)/sizeof(float) && out.isValid();
}

struct ContactRecorder : immediate::PxContactRecorder
{
	btAlignedObjectArray<btPhysXSceneGeometryPoint>& m_points;
	const std::vector<std::array<int, 2> >& m_features;
	int m_meshSlot, m_hfSlot;
	ContactRecorder(btAlignedObjectArray<btPhysXSceneGeometryPoint>& points,
		const std::vector<std::array<int, 2> >& features, int meshSlot, int hfSlot)
		: m_points(points), m_features(features), m_meshSlot(meshSlot), m_hfSlot(hfSlot) {}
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
			if (m_hfSlot >= 0 && contact.internalFaceIndex1 <= INT32_MAX)
				point.m_face[m_hfSlot] = int(contact.internalFaceIndex1);
			m_points.push_back(point);
		}
		return true;
	}
};
}

struct btPhysXSceneGeometryCache::State
{
	std::weak_ptr<void> m_pair[2];
	btPhysXNarrowPhaseOptions m_options;
	Gu::Cache m_cache;
	CacheBuffer m_data[2];
	unsigned int m_write = 0;
};

btPhysXSceneGeometryCache::btPhysXSceneGeometryCache() {}
btPhysXSceneGeometryCache::~btPhysXSceneGeometryCache() {}
void btPhysXSceneGeometryCache::reset() { m_state.reset(); m_result = NotGenerated; }

bool btPhysXSceneGeometry::available() { return true; }

struct btPhysXSceneGeometry::State
{
	std::shared_ptr<GeometryFoundation> m_foundation;
	PxGeometryHolder m_geometry;
	btTransform m_localPose = btTransform::getIdentity();
	PxConvexMesh* m_convex = 0;
	PxTriangleMesh* m_mesh = 0;
	PxHeightField* m_height = 0;
	btPhysXConvexCore m_core;
	std::vector<btPhysXContactShapeMaterial> m_materials;
	std::shared_ptr<const btPhysXCustomContactGeometry> m_callback;
	CustomAdapter m_adapter;
	bool cook(TriangleSource& triangles, const btPhysXSdfSettings* sdf, const uint16_t* materialIndices = nullptr);
	std::vector<uint16_t> m_triangleMaterials;
	int m_requiredMaterials = 1;
	std::vector<std::array<int, 2> > m_features;
	~State()
	{
		if (m_height) m_height->release();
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
			return buildMesh(shape,nullptr);
		}
	}
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::State::cook(TriangleSource& triangles, const btPhysXSdfSettings* sdf, const uint16_t* materialIndices)
{
	if (!triangles.m_valid || triangles.m_features.empty() || triangles.m_vertices.size() > UINT32_MAX ||
		triangles.m_triangles.size() > UINT32_MAX) return false;
	PxTriangleMeshDesc desc;
	desc.points.count = PxU32(triangles.m_vertices.size());
	desc.points.stride = sizeof(PxVec3);
	desc.points.data = triangles.m_vertices.data();
	desc.triangles.count = PxU32(triangles.m_features.size());
	desc.triangles.stride = 3 * sizeof(PxU32);
	desc.triangles.data = triangles.m_triangles.data();
	if (materialIndices)
	{
		desc.materialIndices.data = materialIndices;
		desc.materialIndices.stride = sizeof(uint16_t);
		desc.materialIndices.count = desc.triangles.count;
		for (PxU32 i=0; i<desc.triangles.count; ++i)
			m_requiredMaterials = btMax(m_requiredMaterials, int(materialIndices[i])+1);
		if (m_requiredMaterials > UINT16_MAX) return false;
	}
	PxSDFDesc grid;
	grid.sdfSubgrids3DTexBlockDim = {0,0,0}; // The SDK leaves this unset for generated dense grids.
	if (sdf)
	{
		if (!sdfParameters(*sdf,triangles.m_vertices,grid)) return false;
		desc.sdfDesc = &grid;
	}
	if (!desc.isValid()) return false;
	m_foundation = foundation();
	if (!m_foundation->m_foundation) return false;
	const PxCookingParams params(PxTolerancesScale{});
	m_mesh = PxCreateTriangleMesh(params,desc);
	if (!m_mesh || (sdf && !m_mesh->getSDF())) return false;
	if (sdf) m_mesh->setPreferSDFProjection(sdf->m_preferProjection);
	const PxU32* remap = m_mesh->getTrianglesRemap();
	for (PxU32 i=0; i<m_mesh->getNbTriangles(); ++i)
	{
		const PxU32 source = remap ? remap[i] : i;
		if (source >= desc.triangles.count) return false;
		m_features.push_back(triangles.m_features[source]);
		if (materialIndices && m_mesh->getTriangleMaterialIndex(i) != materialIndices[source]) return false;
	}
	// Discrete and CCD reports both expose the original (pre-cooking) face.
	if (materialIndices) m_triangleMaterials.assign(materialIndices,materialIndices+desc.triangles.count);
	m_geometry.storeAny(PxTriangleMeshGeometry(m_mesh));
	return true;
}

bool btPhysXSceneGeometry::buildMesh(const btCollisionShape& shape, const btPhysXSdfSettings* sdf)
{
	const int type = shape.getShapeType();
	if (type != TRIANGLE_MESH_SHAPE_PROXYTYPE && type != SCALED_TRIANGLE_MESH_SHAPE_PROXYTYPE &&
		(type != TERRAIN_SHAPE_PROXYTYPE || sdf)) return false;
	TriangleSource triangles;
	const btConcaveShape& mesh = static_cast<const btConcaveShape&>(shape);
	mesh.processAllTriangles(&triangles, btVector3(-BT_LARGE_FLOAT,-BT_LARGE_FLOAT,-BT_LARGE_FLOAT),
		btVector3(BT_LARGE_FLOAT,BT_LARGE_FLOAT,BT_LARGE_FLOAT));
	auto state = std::make_shared<State>();
	if (!state->cook(triangles,sdf)) return false;
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::buildSdf(const btCollisionShape& mesh, const btPhysXSdfSettings& settings)
{
	return buildMesh(mesh,&settings);
}

bool btPhysXSceneGeometry::buildTriangleMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices, int indexCount)
{
	return buildIndexedMesh(vertices,vertexCount,indices,indexCount,nullptr);
}

bool btPhysXSceneGeometry::buildSdf(const btVector3* vertices, int vertexCount, const unsigned int* indices,
	int indexCount, const btPhysXSdfSettings& settings)
{
	return buildIndexedMesh(vertices,vertexCount,indices,indexCount,&settings);
}

bool btPhysXSceneGeometry::buildTriangleMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices,
	int indexCount, const btAlignedObjectArray<uint16_t>& materialIndices, const btPhysXSdfSettings* sdf)
{
	if (indexCount < 3 || materialIndices.size() != indexCount/3) return false;
	return buildIndexedMesh(vertices,vertexCount,indices,indexCount,sdf,&materialIndices[0]);
}

int btPhysXSceneGeometry::getRequiredMeshMaterialCount() const
{
	return m_state && m_state->m_mesh ? m_state->m_requiredMaterials : 0;
}

int btPhysXSceneGeometry::getTriangleMaterialIndex(int sourceFace) const
{
	if (!m_state || sourceFace < 0 || size_t(sourceFace) >= m_state->m_triangleMaterials.size()) return -1;
	return m_state->m_triangleMaterials[sourceFace];
}

bool btPhysXSceneGeometry::buildIndexedMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices,
	int indexCount, const btPhysXSdfSettings* sdf, const uint16_t* materialIndices)
{
	if (!vertices || !indices || vertexCount < (sdf ? 4 : 3) || indexCount < 3 || indexCount%3) return false;
	TriangleSource triangles;
	for (int i=0; i<vertexCount; ++i)
	{
		const PxVec3 p = native(vertices[i]);
		if (!p.isFinite()) return false;
		triangles.m_vertices.push_back(p);
	}
	for (int i=0; i<indexCount; ++i)
	{
		if (indices[i] >= unsigned(vertexCount)) return false;
		triangles.m_triangles.push_back(indices[i]);
		if (i%3 == 0) triangles.m_features.push_back({{0,i/3}});
	}
	auto state = std::make_shared<State>();
	if (!state->cook(triangles,sdf,materialIndices)) return false;
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::buildConvexCore(const btPhysXConvexCore& core)
{
	const PxVec3 v = native(core.m_dimensions);
	const float m = float(core.m_margin);
	if (!v.isFinite() || !PxIsFinite(m) || m<0) return false;
	PxConvexCoreGeometry g;
	switch (core.m_type)
	{
		case btPhysXConvexCore::Point: g=PxConvexCoreGeometry(PxConvexCore::Point(),m); break;
		case btPhysXConvexCore::Segment: g=PxConvexCoreGeometry(PxConvexCore::Segment(v.x),m); break;
		case btPhysXConvexCore::Box: g=PxConvexCoreGeometry(PxConvexCore::Box(v),m); break;
		case btPhysXConvexCore::Ellipsoid: g=PxConvexCoreGeometry(PxConvexCore::Ellipsoid(v),m); break;
		case btPhysXConvexCore::Cylinder: g=PxConvexCoreGeometry(PxConvexCore::Cylinder(v.x,v.y),m); break;
		case btPhysXConvexCore::Cone: g=PxConvexCoreGeometry(PxConvexCore::Cone(v.x,v.y),m); break;
		default: return false;
	}
	if (!g.isValid()) return false;
	auto state = std::make_shared<State>();
	state->m_foundation = foundation();
	if (!state->m_foundation->m_foundation) return false;
	state->m_geometry.storeAny(g);
	state->m_core = core;
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::buildHeightField(const btPhysXHeightFieldDesc& d)
{
	if (d.m_rows<2 || d.m_columns<2 || int64_t(d.m_rows)*d.m_columns != d.m_samples.size() ||
		d.m_samples.size()>INT32_MAX/2 || d.m_materials.size()>127 || !PxIsFinite(float(d.m_convexEdgeThreshold))) return false;
	if (!PxIsFinite(float(d.m_heightScale)) || !PxIsFinite(float(d.m_rowScale)) || !PxIsFinite(float(d.m_columnScale)) ||
		float(d.m_heightScale)<PX_MIN_HEIGHTFIELD_Y_SCALE || float(d.m_rowScale)<PX_MIN_HEIGHTFIELD_XZ_SCALE ||
		float(d.m_columnScale)<PX_MIN_HEIGHTFIELD_XZ_SCALE) return false;
	auto state = std::make_shared<State>();
	for (int i=0; i<d.m_materials.size(); ++i)
	{
		btPhysXContactMaterial combined;
		if (!btCombinePhysXContactMaterials(d.m_materials[i],btPhysXContactShapeMaterial(),combined).isOk()) return false;
		state->m_materials.push_back(d.m_materials[i]);
	}
	std::vector<PxHeightFieldSample> samples(d.m_samples.size());
	const int count = btMax(d.m_materials.size(),1);
	for (int i=0; i<d.m_samples.size(); ++i)
	{
		const auto& s = d.m_samples[i];
		if ((s.m_material0>=count && s.m_material0!=btPhysXHeightFieldSample::Hole) ||
			(s.m_material1>=count && s.m_material1!=btPhysXHeightFieldSample::Hole)) return false;
		samples[i].height = s.m_height;
		samples[i].materialIndex0 = PxBitAndByte(s.m_material0,s.m_tessellated);
		samples[i].materialIndex1 = PxBitAndByte(s.m_material1);
	}
	PxHeightFieldDesc desc;
	desc.nbRows = PxU32(d.m_rows);
	desc.nbColumns = PxU32(d.m_columns);
	desc.samples.data = samples.data();
	desc.samples.stride = sizeof(PxHeightFieldSample);
	desc.convexEdgeThreshold = float(d.m_convexEdgeThreshold);
	if (d.m_noBoundaryEdges) desc.flags |= PxHeightFieldFlag::eNO_BOUNDARY_EDGES;
	if (!desc.isValid()) return false;
	state->m_foundation = foundation();
	if (!state->m_foundation->m_foundation) return false;
	state->m_height = PxCreateHeightField(desc);
	if (!state->m_height) return false;
	const PxHeightFieldGeometry g(state->m_height,PxMeshGeometryFlags(),float(d.m_heightScale),
		float(d.m_rowScale),float(d.m_columnScale));
	if (!g.isValid()) return false;
	state->m_geometry.storeAny(g);
	m_state = state;
	return true;
}

bool btPhysXSceneGeometry::buildCustom(const std::shared_ptr<const btPhysXCustomContactGeometry>& callbacks)
{
	if (!callbacks) return false;
	btVector3 lo,hi;
	callbacks->getLocalBounds(lo,hi);
	if (!native(lo).isFinite() || !native(hi).isFinite() || lo.x()>hi.x() || lo.y()>hi.y() || lo.z()>hi.z()) return false;
	auto state = std::make_shared<State>();
	state->m_foundation = foundation();
	if (!state->m_foundation->m_foundation) return false;
	state->m_callback = callbacks;
	state->m_adapter.callback = callbacks.get();
	state->m_geometry.storeAny(PxCustomGeometry(state->m_adapter));
	m_state = state;
	return true;
}

btPhysXSceneGeometry::Type btPhysXSceneGeometry::type() const
{
	if (!m_state) return Empty;
	switch (m_state->m_geometry.getType())
	{
		case PxGeometryType::eSPHERE: return Sphere;
		case PxGeometryType::ePLANE: return Plane;
		case PxGeometryType::eCAPSULE: return Capsule;
		case PxGeometryType::eBOX: return Box;
		case PxGeometryType::eCONVEXCORE: return ConvexCore;
		case PxGeometryType::eCONVEXMESH: return ConvexMesh;
		case PxGeometryType::eTRIANGLEMESH: return TriangleMesh;
		case PxGeometryType::eHEIGHTFIELD: return HeightField;
		case PxGeometryType::eCUSTOM: return Custom;
		default: return Empty;
	}
}

btVector3 btPhysXSceneGeometry::dimensions() const
{
	switch (type())
	{
		case Sphere: return btVector3(m_state->m_geometry.sphere().radius,0,0);
		case Capsule: return btVector3(m_state->m_geometry.capsule().radius,m_state->m_geometry.capsule().halfHeight,0);
		case Box: return bullet(m_state->m_geometry.box().halfExtents);
		case ConvexCore: return m_state->m_core.m_dimensions;
		default: return btVector3(0,0,0);
	}
}

bool btPhysXSceneGeometry::getConvexCore(btPhysXConvexCore& out) const
{
	if (type()!=ConvexCore) return false;
	out = m_state->m_core;
	return true;
}

const btPhysXCustomContactGeometry* btPhysXSceneGeometry::getCustom() const
{
	return m_state ? m_state->m_callback.get() : nullptr;
}

bool btPhysXSceneGeometry::getSdfDimensions(unsigned int& x, unsigned int& y, unsigned int& z) const
{
	if (!m_state || !m_state->m_mesh || !m_state->m_mesh->getSDF()) return false;
	m_state->m_mesh->getSDFDimensions(x,y,z);
	return true;
}

bool btPhysXSceneGeometry::getHeightFieldMaterial(int face, btPhysXContactShapeMaterial& out) const
{
	if (face<0 || !m_state || !m_state->m_height) return false;
	const auto& hf = *m_state->m_height;
	const unsigned cell = unsigned(face)/2;
	if (cell/hf.getNbColumns() >= hf.getNbRows()-1 || cell%hf.getNbColumns() >= hf.getNbColumns()-1) return false;
	const unsigned index = hf.getTriangleMaterialIndex(PxU32(face));
	if (index >= m_state->m_materials.size()) return false;
	out = m_state->m_materials[index];
	return true;
}

bool btPhysXSceneGeometry::supportsPair(const btPhysXSceneGeometry& other) const
{
	if (!m_state || !other.m_state) return false;
	const Type a=type(), b=other.type();
	if (a==Plane && b==Plane) return false;
	if (a==HeightField || b==HeightField)
	{
		const Type peer = a==HeightField ? b : a;
		return peer!=Plane && peer!=HeightField && peer!=TriangleMesh;
	}
	if ((a==ConvexCore && b==Custom) || (a==Custom && b==ConvexCore)) return false;
	if (a==TriangleMesh && b==TriangleMesh)
		return m_state->m_mesh->getSDF() || other.m_state->m_mesh->getSDF();
	return true;
}

bool btPhysXSceneGeometry::supportsOverlap(const btPhysXSceneGeometry& other) const
{
	// GuOverlapTests.cpp permits Custom vs ConvexCore and mesh vs mesh
	// without an SDF. It does not provide a plane vs mesh overlap test.
	const Type a=type(), b=other.type();
	if (a==Empty || b==Empty) return false;
	if (a==Custom || b==Custom || (a==TriangleMesh && b==TriangleMesh)) return true;
	if ((a==Plane && b==TriangleMesh) || (b==Plane && a==TriangleMesh)) return false;
	return supportsPair(other);
}

bool btPhysXSceneGeometry::bounds(const btTransform& pose, btVector3& low, btVector3& high) const
{
	if (!m_state || !validPose(pose)) return false;
	PxBounds3 box;
	PxGeometryQuery::computeGeomBounds(box,m_state->m_geometry.any(),native(pose*m_state->m_localPose));
	if (!box.isValid() || box.isEmpty()) return false;
	low=bullet(box.minimum);
	high=bullet(box.maximum);
	return true;
}

btScalar btPhysXSceneGeometry::boundsRadius(const btTransform& pose) const
{
	btVector3 lo,hi;
	return bounds(pose,lo,hi) ? (hi-lo).length()*btScalar(.5) : 0;
}

bool btPhysXSceneGeometry::generate(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose,
	btScalar contactDistance, btScalar lengthScale, btScalar meshContactMargin, btPhysXSceneGeometryCache& cache,
	btAlignedObjectArray<btPhysXSceneGeometryPoint>& points, const btPhysXNarrowPhaseOptions& options) const
{
	points.resize(0);
	cache.m_result = btPhysXSceneGeometryCache::NotGenerated;
	if (!supportsPair(other) || !validPose(pose) || !validPose(otherPose) ||
		!PxIsFinite(float(contactDistance)) || contactDistance<0 ||
		!PxIsFinite(float(lengthScale)) || float(lengthScale)<=0 ||
		!PxIsFinite(float(meshContactMargin)) || float(meshContactMargin)<=0) return false;
	// PCM and legacy use different payloads in Gu::Cache. Never reinterpret a
	// previous mode's data or reuse the cache for a different ordered pair.
	if (!cache.m_state || cache.m_state->m_pair[0].lock()!=m_state || cache.m_state->m_pair[1].lock()!=other.m_state ||
		cache.m_state->m_options.m_enablePcm != options.m_enablePcm ||
		(!options.m_enablePcm && cache.m_state->m_options.m_disableContactCache != options.m_disableContactCache))
	{
		cache.m_state.reset(new btPhysXSceneGeometryCache::State);
		cache.m_state->m_options = options;
		cache.m_state->m_pair[0] = m_state;
		cache.m_state->m_pair[1] = other.m_state;
	}
	auto& state = *cache.m_state;
	GeometryArg a(m_state->m_geometry.any(),getCustom(),other);
	GeometryArg b(other.m_state->m_geometry.any(),other.getCustom(),*this);
	const PxTransform pa = native(pose*m_state->m_localPose);
	const PxTransform pb = native(otherPose*other.m_state->m_localPose);
	if (!pa.isValid() || !pb.isValid()) return false;
	const bool twoMeshes = m_state->m_mesh && other.m_state->m_mesh;
	const int meshSlot = twoMeshes ? -1 : (m_state->m_mesh ? 0 : (other.m_state->m_mesh ? 1 : -1));
	const int hfSlot = m_state->m_height ? 0 : (other.m_state->m_height ? 1 : -1);
	ContactRecorder recorder(points,meshSlot==0 ? m_state->m_features : other.m_state->m_features,meshSlot,hfSlot);
	if (options.m_enablePcm)
	{
		if (immediate::PxGenerateContacts(&a.geometry,&b.geometry,&pa,&pb,&state.m_cache,1,recorder,
			float(contactDistance),float(meshContactMargin),float(lengthScale),state.m_data[state.m_write]))
			cache.m_result = btPhysXSceneGeometryCache::Pcm;
		state.m_write ^= 1;
	}
	else
	{
		const Gu::NarrowPhaseParams params{float(contactDistance),float(meshContactMargin),float(lengthScale)};
		cache.m_result = btGenerateLegacyContacts(*a.geometry,*b.geometry,pa,pb,params,state.m_cache,
			state.m_data[0],recorder,options.m_disableContactCache);
	}
	if (cache.m_result == btPhysXSceneGeometryCache::NotGenerated || !a.adapter.valid || !b.adapter.valid)
	{
		points.resize(0);
		cache.reset();
		return false;
	}
	return true;
}

bool btPhysXSceneGeometry::overlap(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose) const
{
	if (!supportsOverlap(other) || !validPose(pose) || !validPose(otherPose)) return false;
	GeometryArg a(m_state->m_geometry.any(),getCustom(),other);
	GeometryArg b(other.m_state->m_geometry.any(),other.getCustom(),*this);
	return PxGeometryQuery::overlap(*a.geometry,native(pose*m_state->m_localPose),*b.geometry,native(otherPose*other.m_state->m_localPose));
}

// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Adapted from PhysX 5.6.1 PxsCCD.cpp, computeCCDThreshold and sweepFindToi.
static float shapeThreshold(const PxGeometry& geometry)
{
	// Box, Convex, Mesh and HeightField will compute local bounds and pose to world space.
	// Sphere, Capsule & Plane will compute world space bounds directly.

	const PxReal inSphereRatio = 0.75f;

	//The CCD thresholds are as follows:
	//(1) sphere = inSphereRatio * radius
	//(2) plane = inf (we never need CCD against this shape)
	//(3) capsule = inSphereRatio * radius
	//(4) box = inSphereRatio * (box minimum extent axis)
	//(5) convex = inSphereRatio * convex in-sphere * min scale
	//(6) triangle mesh = 0.0f (polygons have 0 thickness)
	//(7) heightfields = 0.0f (polygons have 0 thickness)

	//The decision to enter CCD depends on the sum of the shapes' CCD thresholds. One of the 2 shapes must be a
	//sphere/capsule/box/convex so the sum of the CCD thresholds will be non-zero.

	switch (geometry.getType())
	{
		case PxGeometryType::eSPHERE:
		{
			const PxSphereGeometry& shape = static_cast<const PxSphereGeometry&>(geometry);
			return shape.radius*inSphereRatio;
		}
		case PxGeometryType::ePLANE:
		{
			return PX_MAX_REAL;
		}
		case PxGeometryType::eCAPSULE:
		{
			const PxCapsuleGeometry& shape = static_cast<const PxCapsuleGeometry&>(geometry);
			return shape.radius * inSphereRatio;
		}

		case PxGeometryType::eBOX:
		{
			const PxBoxGeometry& shape = static_cast<const PxBoxGeometry&>(geometry);
			return PxMin(PxMin(shape.halfExtents.x, shape.halfExtents.y), shape.halfExtents.z)*inSphereRatio;
		}

		case PxGeometryType::eCONVEXCORE:
		{
			const PxBounds3 bounds = Gu::computeBounds(geometry, PxTransform(PxIdentity));
			const PxVec3 halfExtents = bounds.getDimensions() * 0.5f;
			return PxMin(PxMin(halfExtents.x, halfExtents.y), halfExtents.z) * inSphereRatio;
		}

		case PxGeometryType::eCONVEXMESH:
		{
			const PxConvexMeshGeometry& shape = static_cast<const PxConvexMeshGeometry&>(geometry);
			const Gu::ConvexHullData& hullData = static_cast<const Gu::ConvexMesh*>(shape.convexMesh)->getHull();
			return PxMin(shape.scale.scale.z, PxMin(shape.scale.scale.x, shape.scale.scale.y)) * hullData.mInternal.mInternalRadius * inSphereRatio;
		}

		case PxGeometryType::eTRIANGLEMESH:		{ return 0.0f;	}
		case PxGeometryType::eHEIGHTFIELD:		{ return 0.0f;	}
		case PxGeometryType::eTETRAHEDRONMESH:	{ return 0.0f;	}
		case PxGeometryType::ePARTICLESYSTEM:	{ return 0.0f;	}
		case PxGeometryType::eCUSTOM:			{ return 0.0f;	}

		default:
		{
			PX_ASSERT(0);
			PxGetFoundation().error(PxErrorCode::eINTERNAL_ERROR, PX_FL, "Gu::computeBoundsWithCCDThreshold::computeBounds: Unknown shape type.");
		}
	}
	return PX_MAX_REAL;
}

bool btPhysXSceneGeometry::supportsSweepCcd(const btPhysXSceneGeometry& other) const
{
	const Type lo = std::min(type(),other.type()), hi = std::max(type(),other.type());
	if (lo == Empty || lo == Plane || lo == ConvexCore || hi == Plane || hi == ConvexCore) return false;
	return lo <= ConvexMesh || hi == Custom;
}

btScalar btPhysXSceneGeometry::ccdThreshold() const
{
	return m_state ? shapeThreshold(m_state->m_geometry.any()) : PX_MAX_REAL;
}

bool btPhysXSceneGeometry::sweepCcd(const btPhysXSceneGeometry& other,
	const btTransform& start, const btTransform& end, const btTransform& otherStart, const btTransform& otherEnd,
	btScalar restDistance, btScalar threshold, btPhysXCcdSweepHit& hit) const
{
	hit = btPhysXCcdSweepHit();
	if (!supportsSweepCcd(other) || !validPose(start) || !validPose(end) ||
		!validPose(otherStart) || !validPose(otherEnd) || !PxIsFinite(float(restDistance)) ||
		!PxIsFinite(float(threshold)) || float(threshold) <= 0) return false;

	GeometryArg a(m_state->m_geometry.any(),getCustom(),other);
	GeometryArg b(other.m_state->m_geometry.any(),other.getCustom(),*this);
	const bool swap = a.geometry->getType() > b.geometry->getType();
	Gu::CCDShape shapes[2] = {};
	auto setup = [](Gu::CCDShape& s, const PxGeometry* g, const btTransform& prev, const btTransform& curr)
	{
		s.mGeometry = g;
		s.mFastMovingThreshold = shapeThreshold(*g);
		s.mPrevTransform = native(prev);
		s.mCurrentTransform = native(curr);
		const PxBounds3 bounds = Gu::computeBounds(*g,s.mCurrentTransform);
		s.mExtents = bounds.getExtents();
		s.mCenter = bounds.getCenter() - (s.mCurrentTransform.p - s.mPrevTransform.p);
	};
	setup(shapes[swap],a.geometry,start*m_state->m_localPose,end*m_state->m_localPose);
	setup(shapes[!swap],b.geometry,otherStart*other.m_state->m_localPose,otherEnd*other.m_state->m_localPose);
	const auto& s0 = shapes[0];
	const auto& s1 = shapes[1];
	const PxVec3 tr0 = s0.mCurrentTransform.p - s0.mPrevTransform.p;
	const PxVec3 tr1 = s1.mCurrentTransform.p - s1.mPrevTransform.p;
	const float limit = PxMin(s0.mFastMovingThreshold+s1.mFastMovingThreshold,float(threshold));
	const float rest = PxMax(0.f,float(restDistance));
	if ((tr0-tr1).magnitudeSquared() <= limit*limit) return true;
	float estimate;
	if (s1.mGeometry->getType() == PxGeometryType::eTRIANGLEMESH)
		estimate = Gu::SweepEstimateAnyShapeMesh(s0,s1,rest,limit);
	else if (s1.mGeometry->getType() == PxGeometryType::eHEIGHTFIELD)
		estimate = Gu::SweepEstimateAnyShapeHeightfield(s0,s1,rest,limit);
	else
		estimate = Gu::sweepAABBAABB(s0.mCenter,(s0.mExtents+PxVec3(rest))*1.1f,s1.mCenter,s1.mExtents*1.1f,tr0,tr1);
	if (estimate > 1.f) return true;

	PxVec3 n(0.f), p(0.f);
	PxU32 face = 0xffffffffu;
	const float toi = Gu::SweepShapeShape(s0,s1,PxTransform32(s0.mCurrentTransform),PxTransform32(s1.mCurrentTransform),
		PxTransform32(s0.mPrevTransform),PxTransform32(s1.mPrevTransform),rest,n,p,estimate,face,limit);
	if (!a.adapter.valid || !b.adapter.valid || !PxIsFinite(toi)) return false;
	const float motion = (tr0-tr1).dot(-n);
	if (toi >= 1 || motion < limit || motion <= 0) return true;
	if (!n.isFinite() || !p.isFinite() || !PxIsFinite(motion)) return false;
	hit.m_hit = true;
	hit.m_fraction = PxMax(0.f,toi);
	hit.m_penetration = PxMax(0.f,-toi);
	hit.m_linearMotion = motion;
	hit.m_position = bullet(p);
	hit.m_normal = bullet(swap ? -n : n);
	const State& target = swap ? *m_state : *other.m_state;
	if (face < target.m_features.size())
	{
		hit.m_part[!swap] = target.m_features[face][0];
		hit.m_face[!swap] = target.m_features[face][1];
	}
	else if (face <= INT32_MAX) hit.m_face[!swap] = int(face);
	return true;
}

#include "btPhysXCpuBroadPhase.inl"
