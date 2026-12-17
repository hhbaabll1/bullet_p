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

// PxcContactCache.cpp and PxcNpBatch.cpp, PhysX 5.6.1.
// Store the original local-contact payload in the pair's own aligned buffer.
// Hits keep that block without copying it to a new frame allocator.
#include "btPhysXGeometryLegacy.h"
#include "PxcContactMethodImpl.h"
#include "CmMatrix34.h"
#include "geomutils/PxContactBuffer.h"
#include "geometry/PxGeometry.h"
#include <cstring>
#include <new>

using namespace physx;

namespace physx
{
	const bool g_CanUseContactCache[][PxGeometryType::eGEOMETRY_COUNT] =
	{
		//PxGeometryType::eSPHERE
		{
			false,		//PxcContactSphereSphere
			false,		//PxcContactSpherePlane
			true,		//PxcContactSphereCapsule
			false,		//PxcContactSphereBox
			false,		//PxConvexCoreGeometry
			true,		//PxcContactSphereConvex
			false,		//ParticleSystem
			true,		//SoftBody
			true,		//PxcContactSphereMesh
			true,		//PxcContactSphereHeightField
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::ePLANE
		{
			false,		//-
			false,		//PxcInvalidContactPair
			true,		//PxcContactPlaneCapsule
			true,		//PxcContactPlaneBox
			false,		//PxConvexCoreGeometry
			true,		//PxcContactPlaneConvex
			false,		//ParticleSystem
			true,		//SoftBody
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::eCAPSULE
		{
			false,		//-
			false,		//-
			true,		//PxcContactCapsuleCapsule
			true,		//PxcContactCapsuleBox
			false,		//PxConvexCoreGeometry
			true,		//PxcContactCapsuleConvex
			false,		//ParticleSystem
			true,		//SoftBody
			true,		//PxcContactCapsuleMesh
			true,		//PxcContactCapsuleHeightField
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::eBOX
		{
			false,		//-
			false,		//-
			false,		//-
			true,		//PxcContactBoxBox
			false,		//PxConvexCoreGeometry
			true,		//PxcContactBoxConvex
			false,		//ParticleSystem
			true,		//SoftBody
			true,		//PxcContactBoxMesh
			true,		//PxcContactBoxHeightField
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::eCONVEXCORE
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//PxConvexCoreGeometry
			false,		//PxcContactBoxConvex
			false,		//ParticleSystem
			false,		//SoftBody
			false,		//PxcContactBoxMesh
			false,		//PxcContactBoxHeightField
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::eCONVEXMESH
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			true,		//PxcContactConvexConvex
			false,		//-
			true,		//-
			true,		//PxcContactConvexMesh2
			true,		//PxcContactConvexHeightField
			false,		//PxcContactGeometryCustomGeometry
		},

		//PxGeometryType::ePARTICLESYSTEM
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
		},

		//PxGeometryType::eTETRAHEDRONMESH
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
		},

		//PxGeometryType::eTRIANGLEMESH
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			true,		//-
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
		},

		//PxGeometryType::eHEIGHTFIELD
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			true,		//-
			false,		//-
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
		},

		//PxGeometryType::eCUSTOM
		{
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			false,		//-
			true,		//-
			false,		//-
			false,		//PxcInvalidContactPair
			false,		//PxcInvalidContactPair
		},
	};
	PX_COMPILE_TIME_ASSERT(sizeof(g_CanUseContactCache) / sizeof(g_CanUseContactCache[0]) == PxGeometryType::eGEOMETRY_COUNT);
}

namespace
{
// Same data as the PxcLocalContactsCache payload plus its byte count.
struct LocalContacts
{
	PxTransform mTransform0, mTransform1;
	PxU16 mNbCachedContacts;
	bool mUseFaceIndices, mSameNormal;
	PxU32 mBytes;
};

static PX_FORCE_INLINE void updateContact(	PxContactPoint& dst, const LocalContacts& contactsData,
											const PxMat34& world0, const PxMat34& world1,
											const PxVec3& point, const PxVec3& normal, float separation)
{
	const PxVec3 tmp0 = contactsData.mTransform0.transformInv(point);
	const PxVec3 worldpt0 = world0.transform(tmp0);

	const PxVec3 tmp1 = contactsData.mTransform1.transformInv(point);
	const PxVec3 worldpt1 = world1.transform(tmp1);

	const PxVec3 motion = worldpt0 - worldpt1;
	dst.normal		= normal;
	dst.point		= (worldpt0 + worldpt1)*0.5f;
	dst.separation	= separation + motion.dot(normal);
}

static PX_FORCE_INLINE PxReal maxComponentDeltaPos(const PxTransform& t0, const PxTransform& t1)
{
	PxReal delta =       PxAbs(t0.p.x - t1.p.x);
	delta = PxMax(delta, PxAbs(t0.p.y - t1.p.y));
	delta = PxMax(delta, PxAbs(t0.p.z - t1.p.z));
	return delta;
}

static PX_FORCE_INLINE PxReal maxComponentDeltaRot(const PxTransform& t0, const PxTransform& t1)
{
	PxReal delta =       PxAbs(t0.q.x - t1.q.x);
	delta = PxMax(delta, PxAbs(t0.q.y - t1.q.y));
	delta = PxMax(delta, PxAbs(t0.q.z - t1.q.z));
	delta = PxMax(delta, PxAbs(t0.q.w - t1.q.w));
	return delta;
}

template<class T>
void writeValue(PxU8*& data, const T& value)
{
	std::memcpy(data, &value, sizeof(value));
	data += sizeof(value);
}

template<class T>
void readValue(const PxU8*& data, T& value)
{
	std::memcpy(&value, data, sizeof(value));
	data += sizeof(value);
}

void saveContacts(Gu::Cache& cache, PxCacheAllocator& allocator, const PxTransform& tm0,
	const PxTransform& tm1, const PxContactBuffer& buffer)
{
	const PxU32 count = buffer.count;
	const PxContactPoint* src = buffer.contacts;
	const bool faces = count && src[0].internalFaceIndex1 != PXC_CONTACT_NO_FACE_INDEX;
	bool shared = count != 0;
	for (PxU32 i = 1; i < count && shared; ++i) shared = src[i].normal == src[0].normal;
	const PxU32 bytes = (shared ? 1 : count) * sizeof(PxVec3) +
		count * (sizeof(PxVec3) + sizeof(PxReal) + (faces ? sizeof(PxU32) : 0));
	const PxU32 size = (sizeof(LocalContacts) + bytes + 15u) & ~15u;
	PxU8* memory = allocator.allocateCacheData(size);
	if (!memory) return;
	cache.mCachedData = memory;
	cache.mCachedSize = PxU16(size);
	new (memory) LocalContacts{tm0, tm1, PxU16(count), faces, shared, bytes};
	PxU8* data = memory + sizeof(LocalContacts);
	for (PxU32 i = 0; i < count; ++i)
	{
		if (!shared || i == 0) writeValue(data, src[i].normal);
		writeValue(data, src[i].point);
		writeValue(data, src[i].separation);
		if (faces) writeValue(data, src[i].internalFaceIndex1);
	}
	PX_ASSERT(data == memory + sizeof(LocalContacts) + bytes);
}

bool restoreContacts(const Gu::Cache& cache, const PxTransform& tm0, const PxTransform& tm1,
	const Gu::NarrowPhaseParams& params, PxContactBuffer& buffer)
{
	if (!cache.mCachedData) return false;
	const LocalContacts& stored = *reinterpret_cast<const LocalContacts*>(cache.mCachedData);
	const PxTransform current = tm1.transformInv(tm0);
	const PxTransform reference = stored.mTransform1.transformInv(stored.mTransform0);
	// Compare against the last generated pair, not the previous cache hit.
	const PxReal epsilon = 0.01f;
	if (!(maxComponentDeltaPos(current, reference) < epsilon * params.mToleranceLength &&
		maxComponentDeltaRot(current, reference) < epsilon)) return false;
	buffer.count = stored.mNbCachedContacts;
	if (!buffer.count) return true;
	const Cm::Matrix34FromTransform world0(tm0), world1(tm1);
	const PxU8* data = cache.mCachedData + sizeof(LocalContacts);
	PxVec3 point, normal;
	PxReal separation;
	for (PxU32 i = 0; i < buffer.count; ++i)
	{
		if (!stored.mSameNormal || i == 0) readValue(data, normal);
		readValue(data, point);
		readValue(data, separation);
		PxContactPoint& dst = buffer.contacts[i];
		updateContact(dst, stored, world0, world1, point, normal, separation);
		if (stored.mUseFaceIndices) readValue(data, dst.internalFaceIndex1);
		else dst.internalFaceIndex1 = PXC_CONTACT_NO_FACE_INDEX;
	}
	PX_ASSERT(data == cache.mCachedData + sizeof(LocalContacts) + stored.mBytes);
	return true;
}
}

btPhysXSceneGeometryCache::Result btGenerateLegacyContacts(
	const PxGeometry& a, const PxGeometry& b, const PxTransform& poseA, const PxTransform& poseB,
	const Gu::NarrowPhaseParams& params, Gu::Cache& cache, PxCacheAllocator& allocator,
	immediate::PxContactRecorder& recorder, bool disableCache)
{
	const bool flip = a.getType() > b.getType();
	const PxGeometry& first = flip ? b : a;
	const PxGeometry& second = flip ? a : b;
	PxTransform32 tm0, tm1;
	tm0 = flip ? poseB : poseA;
	tm1 = flip ? poseA : poseB;
	const PxcContactMethod method = g_ContactMethodTable[first.getType()][second.getType()];
	if (!method) return btPhysXSceneGeometryCache::NotGenerated;
	const bool cacheable = !disableCache && g_CanUseContactCache[first.getType()][second.getType()];
	PxContactBuffer buffer;
	buffer.reset();
	const bool hit = cacheable && restoreContacts(cache, tm0, tm1, params, buffer);
	if (!hit)
	{
		// Keep the SAT feature in mPairData even with the local cache disabled.
		cache.mCachedData = nullptr;
		cache.mCachedSize = 0;
		method(first, second, tm0, tm1, params, cache, buffer, nullptr);
		if (cacheable) saveContacts(cache, allocator, tm0, tm1, buffer);
	}
	if (flip)
		for (PxU32 i = 0; i < buffer.count; ++i)
			buffer.contacts[i].normal = -buffer.contacts[i].normal;
	if (buffer.count && !recorder.recordContacts(buffer.contacts, buffer.count, 0))
		return btPhysXSceneGeometryCache::NotGenerated;
	if (!cacheable) return btPhysXSceneGeometryCache::LegacyUncached;
	return hit ? btPhysXSceneGeometryCache::LegacyHit : btPhysXSceneGeometryCache::LegacyMiss;
}
