/* Geometry adapter for builds without the native CPU narrowphase. Bullet zlib license. */
#include "btPhysXSceneGeometry.h"

struct btPhysXSceneGeometryCache::State {};
btPhysXSceneGeometryCache::btPhysXSceneGeometryCache() {}
btPhysXSceneGeometryCache::~btPhysXSceneGeometryCache() {}
void btPhysXSceneGeometryCache::reset() {}

bool btPhysXSceneGeometry::available() { return false; }
bool btPhysXSceneGeometry::supports(const btCollisionShape&) { return false; }
bool btPhysXSceneGeometry::build(const btCollisionShape&) { return false; }
bool btPhysXSceneGeometry::supportsPair(const btPhysXSceneGeometry&) const { return false; }
btScalar btPhysXSceneGeometry::boundsRadius(const btTransform&) const { return 0; }
void btPhysXSceneGeometry::generate(const btPhysXSceneGeometry&, const btTransform&, const btTransform&,
	btScalar, btScalar, btScalar, btPhysXSceneGeometryCache&, btAlignedObjectArray<btPhysXSceneGeometryPoint>& points) const
{
	points.resize(0);
}
bool btPhysXSceneGeometry::overlap(const btPhysXSceneGeometry&, const btTransform&, const btTransform&) const { return false; }
