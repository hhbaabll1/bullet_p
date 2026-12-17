/* Private CPU contact generation. Bullet zlib license. */
#ifndef BT_PHYSX_GEOMETRY_LEGACY_H
#define BT_PHYSX_GEOMETRY_LEGACY_H

#include "btPhysXSceneGeometry.h"
#include "GuContactMethodImpl.h"
#include "PxImmediateMode.h"

btPhysXSceneGeometryCache::Result btGenerateLegacyContacts(
	const physx::PxGeometry& a, const physx::PxGeometry& b,
	const physx::PxTransform& poseA, const physx::PxTransform& poseB,
	const physx::Gu::NarrowPhaseParams& params, physx::Gu::Cache& cache,
	physx::PxCacheAllocator& allocator, physx::immediate::PxContactRecorder& recorder, bool disableCache);

#endif
