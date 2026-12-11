# PhysX CPU scene geometry

The upstream files are from PhysX 5.6.1 commit `7845321d31fa3619917ebe127ab5e08e73de0bdb`. The compiled sources are listed in `upstream-sources.cmake` and originate from upstream Common, Foundation and Cooking plus the CPU contact dispatch table. The source license is distributed with the library. [Pinned upstream source](https://github.com/NVIDIA-Omniverse/PhysX/tree/7845321d31fa3619917ebe127ab5e08e73de0bdb) · [License](upstream/LICENSE.md)

`btPhysXGeometryPcm.cpp` includes the PCM caching table from `PxsContext.cpp` and the CPU contact generation routine from `NpImmediateMode.cpp`. `btPhysXSceneGeometry.cpp` converts Bullet shapes, cooks mesh data and copies ordered contact points. The target compiles into BulletDynamics under a distinct namespace and symbol prefix. External PhysX SDK builds can link into the same test process.

The local copies of `PxBase.h` and `CmRefCountable.h` give the reference-count helper access to the existing counter on `PxRefCounted`. This removes the invalid downcast exposed by UBSan when a cooked triangle or convex mesh is released. Layout, atomic operations and virtual release behavior are preserved.
