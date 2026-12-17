/* Geometry adapter for builds without the native CPU narrowphase. Bullet zlib license. */
#include "btPhysXSceneGeometry.h"

struct btPhysXSceneGeometryCache::State {};
btPhysXSceneGeometryCache::btPhysXSceneGeometryCache() {}
btPhysXSceneGeometryCache::~btPhysXSceneGeometryCache() {}
void btPhysXSceneGeometryCache::reset() { m_result = NotGenerated; }

bool btPhysXSceneGeometry::available() { return false; }
bool btPhysXSceneGeometry::supports(const btCollisionShape&) { return false; }
bool btPhysXSceneGeometry::build(const btCollisionShape&) { return false; }
bool btPhysXSceneGeometry::supportsPair(const btPhysXSceneGeometry&) const { return false; }
bool btPhysXSceneGeometry::supportsOverlap(const btPhysXSceneGeometry&) const { return false; }
btScalar btPhysXSceneGeometry::boundsRadius(const btTransform&) const { return 0; }
bool btPhysXSceneGeometry::generate(const btPhysXSceneGeometry&, const btTransform&, const btTransform&,
	btScalar, btScalar, btScalar, btPhysXSceneGeometryCache&, btAlignedObjectArray<btPhysXSceneGeometryPoint>& points,
	const btPhysXNarrowPhaseOptions&) const
{
	points.resize(0);
	return false;
}
bool btPhysXSceneGeometry::overlap(const btPhysXSceneGeometry&, const btTransform&, const btTransform&) const { return false; }

bool btPhysXSceneGeometry::buildHeightField(const btPhysXHeightFieldDesc&) { return false; }
bool btPhysXSceneGeometry::buildConvexCore(const btPhysXConvexCore&) { return false; }
bool btPhysXSceneGeometry::buildCustom(const std::shared_ptr<const btPhysXCustomContactGeometry>&) { return false; }
bool btPhysXSceneGeometry::buildTriangleMesh(const btVector3*, int, const unsigned int*, int) { return false; }
bool btPhysXSceneGeometry::buildTriangleMesh(const btVector3*, int, const unsigned int*, int,
	const btAlignedObjectArray<uint16_t>&, const btPhysXSdfSettings*) { return false; }
int btPhysXSceneGeometry::getTriangleMaterialIndex(int) const { return -1; }
int btPhysXSceneGeometry::getRequiredMeshMaterialCount() const { return 0; }
bool btPhysXSceneGeometry::buildSdf(const btCollisionShape&, const btPhysXSdfSettings&) { return false; }
bool btPhysXSceneGeometry::buildSdf(const btVector3*, int, const unsigned int*, int, const btPhysXSdfSettings&) { return false; }
btPhysXSceneGeometry::Type btPhysXSceneGeometry::type() const { return Empty; }
bool btPhysXSceneGeometry::getConvexCore(btPhysXConvexCore&) const { return false; }
const btPhysXCustomContactGeometry* btPhysXSceneGeometry::getCustom() const { return 0; }
bool btPhysXSceneGeometry::getSdfDimensions(unsigned int&, unsigned int&, unsigned int&) const { return false; }
bool btPhysXSceneGeometry::getHeightFieldMaterial(int, btPhysXContactShapeMaterial&) const { return false; }
btVector3 btPhysXSceneGeometry::dimensions() const { return btVector3(0,0,0); }
bool btPhysXSceneGeometry::bounds(const btTransform&, btVector3&, btVector3&) const { return false; }

btScalar btPhysXSceneGeometry::ccdThreshold() const { return 0; }
bool btPhysXSceneGeometry::supportsSweepCcd(const btPhysXSceneGeometry&) const { return false; }
bool btPhysXSceneGeometry::sweepCcd(const btPhysXSceneGeometry&, const btTransform&, const btTransform&,
	const btTransform&, const btTransform&, btScalar, btScalar, btPhysXCcdSweepHit& hit) const
{
	hit = btPhysXCcdSweepHit();
	return false;
}

#include "btPhysXCpuBroadPhase.h"
btPhysXCpuBroadPhaseState* btPhysXCpuBroadPhaseState::create(const btPhysXCpuSceneSettings&) { return nullptr; }
