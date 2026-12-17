set(px_root "${CMAKE_CURRENT_SOURCE_DIR}/upstream/physx")
set(px_source "${px_root}/source")
include(upstream-sources.cmake)

# Compile the CPU narrowphase into BulletDynamics. Isolate all SDK symbols so
# an application can independently link its own PhysX SDK (including oracles).
set(px_bp_sources
    BroadPhase/BpBroadPhase.cpp
    BroadPhase/BpBroadPhaseABP.cpp
    BroadPhase/BpBroadPhaseMBP.cpp
    BroadPhase/BpBroadPhaseSap.cpp
    BroadPhase/BpBroadPhaseSapAux.cpp
    BroadPhase/BpBroadPhaseShared.cpp
    BroadPhase/BpBroadPhaseUpdate.cpp
    BroadPhase/BpFiltering.cpp
)
set_source_files_properties(${px_bp_sources} PROPERTIES
    COMPILE_DEFINITIONS "internalABP=btNativeInternalABP;internalMBP=btNativeInternalMBP")
set_source_files_properties(${px_bp_sources} btPhysXSceneGeometry.cpp
    PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/BroadPhase")
add_library(BulletPhysXSceneGeometry OBJECT
    ${px_bp_sources}
    btPhysXSceneGeometry.cpp btPhysXGeometryPcm.cpp btPhysXGeometryLegacy.cpp
    ${px_sources} ${px_platform_sources})
set_target_properties(BulletPhysXSceneGeometry PROPERTIES
    CXX_STANDARD 14 CXX_STANDARD_REQUIRED YES POSITION_INDEPENDENT_CODE ON)
target_include_directories(BulletPhysXSceneGeometry PRIVATE
    "${px_root}/include" "${px_source}/common/include" "${px_source}/common/src"
    "${px_source}/geomutils/include" "${px_source}/geomutils/src"
    "${px_source}/lowlevel/common/include/collision")
foreach(dir contact common convex distance sweep gjk intersection mesh hf pcm ccd)
    target_include_directories(BulletPhysXSceneGeometry PRIVATE "${px_source}/geomutils/src/${dir}")
endforeach()

# These upstream helpers also have linkage outside the physx namespace.
foreach(symbol
    BV4BuildParams BVData BoxTraceSegmentReport CapsuleTraceSegmentReport
    CompanionPrunerAABBTree CompanionPrunerBucket CompanionPrunerIncremental
    ConvexMeshContactGenerationCallback ConvexTraceSegmentReport HeightFieldTraceSegmentReport
    MeshMTDGenerationCallback MidPhaseQueryLocalReport PCMCapsuleVsHeightfieldContactGenerationCallback
    QuantizerImpl RTreeCookerRemap RayMeshColliderCallback RayRTreeCallback
    assembleDeformableVolumeMesh aux computeCollisionData computeHullPolygons computeModelsMapping
    computeSimulationData cookBVH cookConvexMesh cookDeformableVolumeMesh cookHeightField
    cookTetrahedronMesh cookTriangleMesh createAABBPruner createBVH createBucketPruner
    createConvexMesh createDeformableVolumeMesh createHeightField createIncrementalPruner
    createTetrahedronMesh createTriangleMesh gGeomMTDMethodTable gGeomOverlapMethodTable
    gGeomSweepFuncs gRaycastMap getInsertionCallback getTempAllocFreeTable getTempAllocMutex
    pcmDistanceSegmentTriangleSquaredExported setBit smoothMassRatiosWhilePreservingTotalMass
    validateConvexMesh validateTriangleMesh)
    target_compile_definitions(BulletPhysXSceneGeometry PRIVATE ${symbol}=btNativeGeometry_${symbol})
endforeach()
set_source_files_properties(
    "${px_source}/geomutils/src/cooking/GuCookingConvexHullLib.cpp"
    "${px_source}/geomutils/src/cooking/GuCookingConvexHullUtils.cpp"
    "${px_source}/geomutils/src/cooking/GuCookingQuickHullConvexHullLib.cpp"
    PROPERTIES COMPILE_DEFINITIONS local=btNativeGeometryLocal)
target_compile_definitions(BulletPhysXSceneGeometry PRIVATE
    physx=btPhysXGeometrySource
    g_ContactMethodTable=btNativeGeometryContactMethods
    g_PCMContactMethodTable=btNativeGeometryPcmMethods
    DISABLE_CUDA_PHYSX NDEBUG PX_PHYSX_STATIC_LIB PX_PUBLIC_RELEASE=1
    PX_SUPPORT_OMNI_PVD=0 PX_SUPPORT_PVD=0)
set_source_files_properties("${px_source}/physxcooking/src/Cooking.cpp"
    PROPERTIES COMPILE_DEFINITIONS PX_COOKING)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(BulletPhysXSceneGeometry PRIVATE -fno-strict-aliasing -Wno-invalid-offsetof)
endif()
if(MSVC)
    target_compile_options(BulletPhysXSceneGeometry PRIVATE /U_DEBUG)
    target_compile_definitions(BulletPhysXSceneGeometry PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
endif()
foreach(symbol
    PxAssembleDeformableVolumeMesh PxComputeCollisionData PxComputeHullPolygons
    PxComputeModelsMapping PxComputeSimulationData PxCookBVH PxCookConvexMesh
    PxCookDeformableVolumeMesh PxCookHeightField PxCookTetrahedronMesh PxCookTriangleMesh
    PxCreateBVH PxCreateBVHInternal PxCreateCollection PxCreateConvexMesh
    PxCreateDeformableVolumeMesh PxCreateFoundation PxCreateHeightField
    PxCreateTetrahedronMesh PxCreateTriangleMesh PxCreateTriangleMeshInternal
    PxDecFoundationRefCount PxFindOverlap PxGenerateContacts PxGetAllocatorCallback
    PxGetBroadcastAllocator PxGetBroadcastError PxGetBVHInternalData PxGetErrorCallback
    PxGetFoundation PxGetProfilerCallback PxGetStandaloneInsertionCallback
    PxGetTriangleMeshInternalData PxGetWarnOnceTimeStamp PxIncFoundationRefCount
    PxIsFoundationValid PxResetFoundationInstance PxSetFoundationInstance
    PxSetProfilerCallback PxValidateConvexMesh PxValidateTriangleMesh)
    target_compile_definitions(BulletPhysXSceneGeometry PRIVATE ${symbol}=btNativeGeometry_${symbol})
endforeach()
