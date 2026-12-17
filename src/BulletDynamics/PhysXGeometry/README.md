# PhysX CPU scene geometry

The upstream files are from PhysX 5.6.1 commit `7845321d31fa3619917ebe127ab5e08e73de0bdb`. The compiled sources are listed in `upstream-sources.cmake` and originate from upstream Common, Foundation and Cooking plus the CPU contact dispatch table. The source license is distributed with the library. [Pinned upstream source](https://github.com/NVIDIA-Omniverse/PhysX/tree/7845321d31fa3619917ebe127ab5e08e73de0bdb) · [License](upstream/LICENSE.md)

`btPhysXGeometryPcm.cpp` includes the PCM caching table from `PxsContext.cpp` and the CPU contact generation routine from `NpImmediateMode.cpp`. `btPhysXSceneGeometry.cpp` converts Bullet shapes, cooks mesh data and copies ordered contact points. The target compiles into BulletDynamics under a distinct namespace and symbol prefix. External PhysX SDK builds can link into the same test process.

The local copies of `PxBase.h` and `CmRefCountable.h` give the reference-count helper access to the existing counter on `PxRefCounted`. This removes the invalid downcast exposed by UBSan when a cooked triangle or convex mesh is released. Layout, atomic operations and virtual release behavior are preserved.

The public contact-only adapter in `Dynamics/btPhysXSceneGeometry.h` also supports ConvexCore, native height fields, custom callbacks and dense or sparse SDF triangle meshes. Resources are shared by value. PCM caches are maintained per ordered pair. See [binding, dispatch limits and validation](../../../docs/physx-integration/native-contact-geometry.md).

The private copy of `GuConvexSupport.h` aligns the existing core storage to `ConvexCore::PointsCore`. Triangle support in ConvexCore mesh and height field code stores a pointer in that buffer. UBSan diagnosed unaligned access in the original byte storage on x86-64. The independent reference SDK is unchanged.

The default remains PCM. `btPhysXGeometryLegacy.cpp` uses the pinned non-PCM `g_ContactMethodTable` with eligibility, relative-pose tests and contact reconstruction from `PxcContactCache.cpp` and dispatch from `PxcNpBatch.cpp`. A pair-owned aligned buffer keeps a compact copy of the original contacts including empty results. A hit leaves the original generation poses intact. The scene's disable-contact-cache option applies only to this legacy local cache. See [selection, lifetime and verification](../../../docs/physx-integration/native-contact-legacy.md).

## CPU broad phase

The `BroadPhase/` sources use the same pinned PhysX revision and retain their BSD notices. `BpBroadPhase*.cpp` and private headers are from `physx/source/lowlevelaabb/src`, public headers from `lowlevelaabb/include`, `PxcScratchAllocator.h` from `lowlevel/common/include/utils` and `PxvConfig.h` from `lowlevel/api/include`. `btPhysXCpuBroadPhase.inl` owns the synchronous bridge, following the update contract in `NpImmediateMode.cpp`. The CMake target isolates the upstream ABP and MBP internal namespaces when an independent SDK oracle is linked.

Of the 20 imported files, 19 are byte-identical. `BpBroadPhaseSapAux.cpp` expresses the original hash's wrapping 32-bit steps using unsigned arithmetic and explicit sign extension. This preserves the signed right shift on the tested platform and avoids signed overflow under UBSan. The reference SDK is unchanged. See [CPU policy and validation](../../../docs/physx-integration/native-cpu-policy.md).
