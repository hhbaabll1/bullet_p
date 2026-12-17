/* CPU contact geometry. The SDK types stay private to BulletDynamics. Bullet zlib license. */
#ifndef BT_PHYSX_SCENE_GEOMETRY_H
#define BT_PHYSX_SCENE_GEOMETRY_H

#include "BulletDynamics/ConstraintSolver/btPhysXContactInput.h"
#include <cstddef>
#include <memory>

class btCollisionShape;
class btPhysXSceneGeometry;

struct btPhysXConvexCore
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	enum Type { Point, Segment, Box, Ellipsoid, Cylinder, Cone };
	Type m_type;
	// Segment length along X. Box full side lengths. Ellipsoid radii.
	// Cylinder and cone use (height along X, radius, 0).
	btVector3 m_dimensions;
	btScalar m_margin;
	btPhysXConvexCore(Type type = Point, const btVector3& dimensions = btVector3(0,0,0), btScalar margin = 0)
		: m_type(type), m_dimensions(dimensions), m_margin(margin) {}
};

struct btPhysXHeightFieldSample
{
	enum { Hole = 127 };
	int16_t m_height;
	uint8_t m_material0, m_material1;
	bool m_tessellated;
	btPhysXHeightFieldSample(int16_t height=0, uint8_t material0=0, uint8_t material1=0, bool tessellated=false)
		: m_height(height), m_material0(material0), m_material1(material1), m_tessellated(tessellated) {}
};

struct btPhysXHeightFieldDesc
{
	int m_rows = 0, m_columns = 0;
	btScalar m_heightScale = 1, m_rowScale = 1, m_columnScale = 1, m_convexEdgeThreshold = 0;
	bool m_noBoundaryEdges = false;
	// Native origin at sample (0,0). Rows follow X, columns Z, height Y.
	btAlignedObjectArray<btPhysXHeightFieldSample> m_samples;
	// Empty uses the leaf material for index 0. Hole is always reserved.
	btAlignedObjectArray<btPhysXContactShapeMaterial> m_materials;
};

// Borrowed until buildSdf/buildTriangleMesh returns. Size and stride are in bytes.
// A zero stride selects packed storage. The final element may omit trailing padding.
struct btPhysXSdfBuffer
{
	const void* m_data;
	std::size_t m_sizeBytes;
	unsigned int m_stride;
	btPhysXSdfBuffer(const void* data = nullptr, std::size_t bytes = 0, unsigned int stride = 0)
		: m_data(data), m_sizeBytes(bytes), m_stride(stride) {}
};

// Native-endian PxSDFDesc data in mesh space, X fastest. Float samples stay
// 32-bit in double builds. Spacing, subgrid size and pixel format are in settings.
struct btPhysXSdfData
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btVector3 m_meshLower = btVector3(0,0,0);
	unsigned int m_dims[3] = {}; // Dense samples or sparse fine cells.
	btPhysXSdfBuffer m_sdf; // Dense or coarse background floats.
	unsigned int m_subgridTextureBlocks[3] = {};
	btPhysXSdfBuffer m_subgrids; // Texture bytes (stride per byte, even for 16/32 bits).
	btPhysXSdfBuffer m_startSlots; // uint32_t x | y<<10 | z<<20, UINT32_MAX selects background.
	float m_subgridsMinSdfValue = 0, m_subgridsMaxSdfValue = 0;
};

struct btPhysXSdfSettings
{
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btScalar m_spacing = 0, m_narrowBand = btScalar(.01);
	unsigned int m_subgridSize = 0, m_bitsPerPixel = 16, m_threads = 1;
	bool m_preferProjection = true, m_useBounds = false;
	btVector3 m_min = btVector3(0,0,0), m_max = btVector3(0,0,0);
	// If set, import exactly these samples. Bounds, narrow band and threads
	// apply only to generation. Invalid input fails without replacing the geometry.
	const btPhysXSdfData* m_precomputed = nullptr;
};

struct btPhysXSceneGeometryPoint
{
	btVector3 m_position, m_normal;
	btScalar m_separation;
	int m_part[2], m_face[2];
};

struct btPhysXCcdSweepHit
{
	bool m_hit = false;
	btScalar m_fraction = 1, m_penetration = 0, m_linearMotion = 0;
	btVector3 m_position{0,0,0}, m_normal{0,0,0}; // world, other towards this
	int m_part[2] = {-1,-1}, m_face[2] = {-1,-1};
};

struct btPhysXCustomContactQuery
{
	const btPhysXSceneGeometry& m_other;
	btTransform m_pose, m_otherPose;
	btScalar m_contactDistance, m_meshContactMargin, m_lengthScale;
};

class btPhysXCustomContactBuffer
{
	btAlignedObjectArray<btPhysXSceneGeometryPoint> m_points;
	bool m_valid = true;
public:
	// World-space point, unit normal pointing from the other geometry to this one.
	bool add(const btVector3& point, const btVector3& normal, btScalar separation, int otherFace = -1);
	int size() const { return m_points.size(); }
	bool valid() const { return m_valid; }
	const btPhysXSceneGeometryPoint& operator[](int i) const { return m_points[i]; }
};

class btPhysXCustomContactGeometry
{
public:
	virtual ~btPhysXCustomContactGeometry() {}
	virtual void getLocalBounds(btVector3& low, btVector3& high) const = 0;
	virtual bool generateContacts(const btPhysXCustomContactQuery&, btPhysXCustomContactBuffer&) const = 0;
	// The peer sweeps along unitDir relative to this custom shape.
	virtual bool sweep(const btPhysXCustomContactQuery&, const btVector3& /*unitDir*/, btScalar /*length*/,
		btVector3& /*position*/, btVector3& /*normal*/, btScalar& /*distance*/, int& /*face*/) const { return false; }
	virtual bool overlap(const btPhysXCustomContactQuery&) const = 0;
	virtual bool usePersistentContactManifold(btScalar& /*breakingThreshold*/) const { return false; }
};

// Scene creation flags corresponding to eENABLE_PCM and eDISABLE_CONTACT_CACHE.
// The latter controls the legacy local-contact cache, not PCM or PATCH history.
struct btPhysXNarrowPhaseOptions
{
	bool m_enablePcm = true;
	bool m_disableContactCache = false;
};

class btPhysXSceneGeometryCache
{
public:
	enum Result { NotGenerated, Pcm, LegacyUncached, LegacyMiss, LegacyHit };
	Result lastResult() const { return m_result; }
private:
	Result m_result = NotGenerated;
	struct State;
	std::unique_ptr<State> m_state;
	friend class btPhysXSceneGeometry;
public:
	btPhysXSceneGeometryCache();
	~btPhysXSceneGeometryCache();
	void reset();
};

class btPhysXSceneGeometry
{
	struct State;
	std::shared_ptr<State> m_state;
	bool buildMesh(const btCollisionShape& shape, const btPhysXSdfSettings* sdf);
	bool buildIndexedMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices,
		int indexCount, const btPhysXSdfSettings* sdf, const uint16_t* materialIndices = nullptr);
public:
	enum Type { Empty, Sphere, Plane, Capsule, Box, ConvexCore, ConvexMesh, TriangleMesh, HeightField, Custom };
	static bool available();
	static bool supports(const btCollisionShape& shape);
	bool build(const btCollisionShape& shape);
	bool buildConvexCore(const btPhysXConvexCore& core);
	bool buildHeightField(const btPhysXHeightFieldDesc& desc);
	bool buildCustom(const std::shared_ptr<const btPhysXCustomContactGeometry>& callbacks);
	// indexCount is the number of indices. Preserve the submitted triangle order when cooking.
	bool buildTriangleMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices, int indexCount);
	// One material index per source triangle. Tables belong to the shape, not to the mesh.
	bool buildTriangleMesh(const btVector3* vertices, int vertexCount, const unsigned int* indices, int indexCount,
		const btAlignedObjectArray<uint16_t>& materialIndices, const btPhysXSdfSettings* sdf = nullptr);
	int getTriangleMaterialIndex(int sourceFace) const;
	int getRequiredMeshMaterialCount() const;
	bool buildSdf(const btCollisionShape& mesh, const btPhysXSdfSettings& settings);
	bool buildSdf(const btVector3* vertices, int vertexCount, const unsigned int* indices,
		int indexCount, const btPhysXSdfSettings& settings);
	Type type() const;
	bool empty() const { return !m_state; }
	bool sameResource(const btPhysXSceneGeometry& other) const { return m_state == other.m_state; }
	bool getConvexCore(btPhysXConvexCore& out) const;
	const btPhysXCustomContactGeometry* getCustom() const;
	bool getSdfDimensions(unsigned int& x, unsigned int& y, unsigned int& z) const;
	bool getHeightFieldMaterial(int face, btPhysXContactShapeMaterial& out) const;
	// Sphere radius in X, capsule (radius, half-height, 0), box half extents.
	btVector3 dimensions() const;
	// PCM dispatch and trigger overlap have distinct PhysX tables.
	bool supportsPair(const btPhysXSceneGeometry& other) const;
	btScalar ccdThreshold() const;
	bool supportsSweepCcd(const btPhysXSceneGeometry& other) const;
	// False means unsupported/invalid. A valid miss returns true with m_hit == false.
	bool sweepCcd(const btPhysXSceneGeometry& other, const btTransform& start, const btTransform& end,
		const btTransform& otherStart, const btTransform& otherEnd, btScalar restDistance,
		btScalar threshold, btPhysXCcdSweepHit& hit) const;
	bool supportsOverlap(const btPhysXSceneGeometry& other) const;
	bool bounds(const btTransform& pose, btVector3& low, btVector3& high) const;
	btScalar boundsRadius(const btTransform& pose) const;
	bool generate(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose,
		btScalar contactDistance, btScalar lengthScale, btScalar meshContactMargin, btPhysXSceneGeometryCache& cache,
		btAlignedObjectArray<btPhysXSceneGeometryPoint>& points,
		const btPhysXNarrowPhaseOptions& options = btPhysXNarrowPhaseOptions()) const;
	bool overlap(const btPhysXSceneGeometry& other, const btTransform& pose, const btTransform& otherPose) const;
};

#endif
