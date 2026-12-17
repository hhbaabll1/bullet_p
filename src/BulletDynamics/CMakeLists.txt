INCLUDE_DIRECTORIES( ${BULLET_PHYSICS_SOURCE_DIR}/src  )



SET(BulletDynamics_SRCS
	ConstraintSolver/btDistanceConstraint.cpp
	ConstraintSolver/btPhysXFixedConstraint.cpp
	ConstraintSolver/btPhysXRevoluteConstraint.cpp
        ConstraintSolver/btPhysXPrismaticConstraint.cpp
        ConstraintSolver/btPhysXOrdinaryRigidJoint.cpp
	ConstraintSolver/btPhysXCustomConstraint.cpp
        ConstraintSolver/btPhysXSphericalConstraint.cpp
        ConstraintSolver/btPhysXD6Constraint.cpp
        ConstraintSolver/btPhysXCouplingConstraint.cpp
	Dynamics/btPhysXTgsDynamicsWorld.cpp
	Dynamics/btPhysXConstraintLifecycle.cpp
	Dynamics/btPhysXRuntimeState.cpp
	Dynamics/btPhysXSceneRuntime.cpp
	Dynamics/btPhysXCpuScene.cpp
	Dynamics/btPhysXTgsBody.cpp
	Dynamics/btPhysXContactRouting.cpp
	Dynamics/btPhysXContactScene.cpp
	ConstraintSolver/btConstraintExtension.cpp
	ConstraintSolver/btPhysXContactInput.cpp
	ConstraintSolver/btPhysXHardContactTgs.cpp
	ConstraintSolver/btPhysXExtendedJointTgs.cpp
	ConstraintSolver/btPhysXOrdinaryJointArchive.cpp
	ConstraintSolver/btRowDescriptorConstraint.cpp
	Featherstone/btMultiBodyDistanceConstraint.cpp
	Featherstone/btPhysXMultiBodyFixedConstraint.cpp
	Featherstone/btPhysXMultiBodyRevoluteConstraint.cpp
	Featherstone/btPhysXArticulation.cpp
	Featherstone/btPhysXArticulationCache.cpp
	Featherstone/btPhysXArticulationDynamics.cpp
	Featherstone/btPhysXArticulationCouplings.cpp
	Featherstone/btPhysXArticulationInternal.cpp
	Featherstone/btPhysXArticulationTgs.cpp
	Featherstone/btPhysXArticulationDynamicsWorld.cpp
	Featherstone/btMultiBodyRowDescriptorConstraint.cpp
	Character/btKinematicCharacterController.cpp
	ConstraintSolver/btConeTwistConstraint.cpp
	ConstraintSolver/btContactConstraint.cpp
	ConstraintSolver/btFixedConstraint.cpp
	ConstraintSolver/btGearConstraint.cpp
	ConstraintSolver/btGeneric6DofConstraint.cpp
	ConstraintSolver/btGeneric6DofSpringConstraint.cpp
	ConstraintSolver/btGeneric6DofSpring2Constraint.cpp
	ConstraintSolver/btHinge2Constraint.cpp
	ConstraintSolver/btHingeConstraint.cpp
	ConstraintSolver/btPoint2PointConstraint.cpp
	ConstraintSolver/btSequentialImpulseConstraintSolver.cpp
	ConstraintSolver/btSequentialImpulseConstraintSolverMt.cpp
	ConstraintSolver/btBatchedConstraints.cpp
	ConstraintSolver/btNNCGConstraintSolver.cpp
	ConstraintSolver/btSliderConstraint.cpp
	ConstraintSolver/btSolve2LinearConstraint.cpp
	ConstraintSolver/btTypedConstraint.cpp
	ConstraintSolver/btUniversalConstraint.cpp
	Dynamics/btDiscreteDynamicsWorld.cpp
	Dynamics/btDiscreteDynamicsWorldMt.cpp
	Dynamics/btSimulationIslandManagerMt.cpp
	Dynamics/btRigidBody.cpp
	Dynamics/btSimpleDynamicsWorld.cpp
#	Dynamics/Bullet-C-API.cpp
	Vehicle/btRaycastVehicle.cpp
	Vehicle/btWheelInfo.cpp
	Featherstone/btMultiBody.cpp
	Featherstone/btMultiBodyConstraint.cpp
	Featherstone/btMultiBodyConstraintSolver.cpp
	Featherstone/btMultiBodyDynamicsWorld.cpp
	Featherstone/btMultiBodyFixedConstraint.cpp
	Featherstone/btMultiBodyGearConstraint.cpp
	Featherstone/btMultiBodyJointLimitConstraint.cpp
	Featherstone/btMultiBodyJointMotor.cpp
	Featherstone/btMultiBodyMLCPConstraintSolver.cpp
	Featherstone/btMultiBodyPoint2Point.cpp
	Featherstone/btMultiBodySliderConstraint.cpp
	Featherstone/btMultiBodySphericalJointMotor.cpp
	Featherstone/btMultiBodySphericalJointLimit.cpp
	MLCPSolvers/btDantzigLCP.cpp
	MLCPSolvers/btMLCPSolver.cpp
	MLCPSolvers/btLemkeAlgorithm.cpp
)

SET(Root_HDRS
	../btBulletDynamicsCommon.h
	../btBulletCollisionCommon.h
)
SET(ConstraintSolver_HDRS
	ConstraintSolver/btDistanceConstraint.h
	ConstraintSolver/btPhysXFixedConstraint.h
	ConstraintSolver/btPhysXRevoluteConstraint.h
        ConstraintSolver/btPhysXPrismaticConstraint.h
        ConstraintSolver/btPhysXOrdinaryRigidJoint.h
	ConstraintSolver/btPhysXCustomConstraint.h
        ConstraintSolver/btPhysXSphericalConstraint.h
        ConstraintSolver/btPhysXD6Constraint.h
        ConstraintSolver/btPhysXCouplingConstraint.h
        ConstraintSolver/btPhysXJointGeometry.h
        ConstraintSolver/btPhysXJointPayload.h
	ConstraintSolver/btPhysXTgsJointRows.h
	ConstraintSolver/btConstraintExtension.h
	ConstraintSolver/btPhysXContactInput.h
	ConstraintSolver/btPhysXHardContactTgs.h
	ConstraintSolver/btPhysXJointTgsCommon.h
	ConstraintSolver/btPhysXExtendedJointTgs.h
	ConstraintSolver/btConstraintBinary.h
	ConstraintSolver/btPhysXOrdinaryJointArchive.h
	ConstraintSolver/btRowDescriptorConstraint.h
	ConstraintSolver/btConeTwistConstraint.h
	ConstraintSolver/btConstraintSolver.h
	ConstraintSolver/btContactConstraint.h
	ConstraintSolver/btContactSolverInfo.h
	ConstraintSolver/btFixedConstraint.h
	ConstraintSolver/btGearConstraint.h
	ConstraintSolver/btGeneric6DofConstraint.h
	ConstraintSolver/btGeneric6DofSpringConstraint.h
	ConstraintSolver/btGeneric6DofSpring2Constraint.h
	ConstraintSolver/btHinge2Constraint.h
	ConstraintSolver/btHingeConstraint.h
	ConstraintSolver/btJacobianEntry.h
	ConstraintSolver/btPoint2PointConstraint.h
	ConstraintSolver/btSequentialImpulseConstraintSolver.h
	ConstraintSolver/btSequentialImpulseConstraintSolverMt.h
	ConstraintSolver/btNNCGConstraintSolver.h
	ConstraintSolver/btSliderConstraint.h
	ConstraintSolver/btSolve2LinearConstraint.h
	ConstraintSolver/btSolverBody.h
	ConstraintSolver/btSolverConstraint.h
	ConstraintSolver/btTypedConstraint.h
	ConstraintSolver/btUniversalConstraint.h
)
SET(Dynamics_HDRS
	Dynamics/btActionInterface.h
	Dynamics/btDiscreteDynamicsWorld.h
	Dynamics/btPhysXTgsDynamicsWorld.h
	Dynamics/btPhysXConstraintLifecycle.h
	Dynamics/btPhysXRuntimeState.h
	Dynamics/btPhysXContactRouting.h
	Dynamics/btPhysXCpuScene.h
	Dynamics/btPhysXContactScene.h
	Dynamics/btPhysXSceneGeometry.h
	Dynamics/btPhysXTgsStep.h
	Dynamics/btPhysXTgsBody.h
	Dynamics/btPhysXTgsRigidJointBlock.h
	Dynamics/btDiscreteDynamicsWorldMt.h
	Dynamics/btSimulationIslandManagerMt.h
	Dynamics/btDynamicsWorld.h
	Dynamics/btSimpleDynamicsWorld.h
	Dynamics/btRigidBody.h
)
SET(Vehicle_HDRS
	Vehicle/btRaycastVehicle.h
	Vehicle/btVehicleRaycaster.h
	Vehicle/btWheelInfo.h
)

SET(Featherstone_HDRS
	Featherstone/btMultiBodyDistanceConstraint.h
	Featherstone/btPhysXMultiBodyFixedConstraint.h
	Featherstone/btPhysXMultiBodyRevoluteConstraint.h
	Featherstone/btPhysXArticulation.h
	Featherstone/btPhysXArticulationCache.h
	Featherstone/btPhysXArticulationDynamics.h
	Featherstone/btPhysXArticulationMath.h
	Featherstone/btPhysXArticulationCouplings.h
	Featherstone/btPhysXArticulationTgs.h
	Featherstone/btPhysXArticulationDynamicsWorld.h
	Featherstone/btMultiBodyRowDescriptorConstraint.h
	Featherstone/btMultiBody.h
	Featherstone/btMultiBodyConstraint.h
	Featherstone/btMultiBodyConstraintSolver.h
	Featherstone/btMultiBodyDynamicsWorld.h
	Featherstone/btMultiBodyFixedConstraint.h
	Featherstone/btMultiBodyGearConstraint.h
	Featherstone/btMultiBodyJointLimitConstraint.h
	Featherstone/btMultiBodyJointMotor.h
	Featherstone/btMultiBodyLink.h
	Featherstone/btMultiBodyLinkCollider.h
	Featherstone/btMultiBodyMLCPConstraintSolver.h
	Featherstone/btMultiBodyPoint2Point.h
	Featherstone/btMultiBodySliderConstraint.h
	Featherstone/btMultiBodySolverConstraint.h
  Featherstone/btMultiBodySphericalJointMotor.h
	Featherstone/btMultiBodySphericalJointLimit.h

)

SET(MLCPSolvers_HDRS
	MLCPSolvers/btDantzigLCP.h
	MLCPSolvers/btDantzigSolver.h
	MLCPSolvers/btMLCPSolver.h
	MLCPSolvers/btMLCPSolverInterface.h
	MLCPSolvers/btPATHSolver.h
	MLCPSolvers/btSolveProjectedGaussSeidel.h
	MLCPSolvers/btLemkeSolver.h
	MLCPSolvers/btLemkeAlgorithm.h
)

SET(Character_HDRS
	Character/btCharacterControllerInterface.h
	Character/btKinematicCharacterController.h
)



SET(BulletDynamics_HDRS
	${Root_HDRS}
	${ConstraintSolver_HDRS}
	${Dynamics_HDRS}
	${Vehicle_HDRS}
	${Character_HDRS}
	${Featherstone_HDRS}
	${MLCPSolvers_HDRS}
)


SET(PHYSX_SCENE_GEOMETRY_DEFAULT OFF)
IF(CMAKE_SYSTEM_NAME STREQUAL "Linux")
	SET(PHYSX_SCENE_GEOMETRY_DEFAULT ON)
ENDIF()
OPTION(BUILD_PHYSX_SCENE_GEOMETRY "Build the pinned PhysX CPU scene narrowphase" ${PHYSX_SCENE_GEOMETRY_DEFAULT})
IF(BUILD_PHYSX_SCENE_GEOMETRY)
	ADD_SUBDIRECTORY(PhysXGeometry)
	LIST(APPEND BulletDynamics_SRCS $<TARGET_OBJECTS:BulletPhysXSceneGeometry>)
ELSE()
	LIST(APPEND BulletDynamics_SRCS PhysXGeometry/btPhysXSceneGeometryDisabled.cpp)
ENDIF()

ADD_LIBRARY(BulletDynamics ${BulletDynamics_SRCS} ${BulletDynamics_HDRS})
TARGET_INCLUDE_DIRECTORIES(BulletDynamics PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/PhysXGeometry/upstream/physx/include")
SET_TARGET_PROPERTIES(BulletDynamics PROPERTIES CXX_STANDARD 11 CXX_STANDARD_REQUIRED YES)
SET_TARGET_PROPERTIES(BulletDynamics PROPERTIES VERSION ${BULLET_VERSION})
SET_TARGET_PROPERTIES(BulletDynamics PROPERTIES SOVERSION ${BULLET_VERSION})
IF(BUILD_PHYSX_SCENE_GEOMETRY)
	IF(WIN32)
		TARGET_LINK_LIBRARIES(BulletDynamics ws2_32)
	ELSE()
		FIND_PACKAGE(Threads REQUIRED)
		TARGET_LINK_LIBRARIES(BulletDynamics ${CMAKE_THREAD_LIBS_INIT})
	ENDIF()
ENDIF()

# An opt-in adapter uses the actual PhysX 5.6 CPU joint and PGS/TGS solver.
# Keep the ordinary Bullet build independent of the external PhysX checkout.
OPTION(BUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE "Build native PhysX CPU Revolute bridge" OFF)
SET(PHYSX_SOURCE_ROOT "" CACHE PATH "Path to the PhysX repository root containing physx/include")
IF(BUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE)
    IF(NOT EXISTS "${PHYSX_SOURCE_ROOT}/physx/include/PxPhysicsAPI.h")
        MESSAGE(FATAL_ERROR "PHYSX_SOURCE_ROOT must contain physx/include/PxPhysicsAPI.h")
    ENDIF()
    SET(PHYSX_CPU_LIB_DIR "${PHYSX_SOURCE_ROOT}/physx/bin/linux.x86_64/release")
    FOREACH(PHYSX_COMPONENT PhysXExtensions PhysXCooking PhysX PhysXCommon PhysXPvdSDK PhysXFoundation)
        IF(NOT EXISTS "${PHYSX_CPU_LIB_DIR}/lib${PHYSX_COMPONENT}_static_64.a")
            MESSAGE(FATAL_ERROR "Missing ${PHYSX_COMPONENT} CPU library in ${PHYSX_CPU_LIB_DIR}; build the linux-gcc-cpu-only-release preset")
        ENDIF()
    ENDFOREACH()
    ADD_LIBRARY(BulletPhysXNativeRevolute STATIC ConstraintSolver/btPhysXRevoluteNativeBridge.cpp ConstraintSolver/btPhysXRevoluteNativeBridge.h)
    SET_TARGET_PROPERTIES(BulletPhysXNativeRevolute PROPERTIES CXX_STANDARD 11 CXX_STANDARD_REQUIRED YES POSITION_INDEPENDENT_CODE ON)
    TARGET_INCLUDE_DIRECTORIES(BulletPhysXNativeRevolute PRIVATE "${PHYSX_SOURCE_ROOT}/physx/include")
    TARGET_LINK_LIBRARIES(BulletPhysXNativeRevolute PUBLIC BulletDynamics BulletCollision LinearMath
        -Wl,--start-group
        "${PHYSX_CPU_LIB_DIR}/libPhysXExtensions_static_64.a"
        "${PHYSX_CPU_LIB_DIR}/libPhysXCooking_static_64.a"
        "${PHYSX_CPU_LIB_DIR}/libPhysX_static_64.a"
        "${PHYSX_CPU_LIB_DIR}/libPhysXCommon_static_64.a"
        "${PHYSX_CPU_LIB_DIR}/libPhysXPvdSDK_static_64.a"
        "${PHYSX_CPU_LIB_DIR}/libPhysXFoundation_static_64.a"
        -Wl,--end-group pthread dl)
ENDIF()
IF (BUILD_SHARED_LIBS)
	TARGET_LINK_LIBRARIES(BulletDynamics BulletCollision LinearMath)
ENDIF (BUILD_SHARED_LIBS)

IF (INSTALL_LIBS)
	IF (NOT INTERNAL_CREATE_DISTRIBUTABLE_MSVC_PROJECTFILES)
		IF (${CMAKE_MAJOR_VERSION}.${CMAKE_MINOR_VERSION} GREATER 2.5)
			IF (APPLE AND BUILD_SHARED_LIBS AND FRAMEWORK)
				INSTALL(TARGETS BulletDynamics DESTINATION .)
			ELSE (APPLE AND BUILD_SHARED_LIBS AND FRAMEWORK)
				INSTALL(TARGETS BulletDynamics RUNTIME DESTINATION bin
								LIBRARY DESTINATION lib${LIB_SUFFIX}
								ARCHIVE DESTINATION lib${LIB_SUFFIX})
				INSTALL(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
DESTINATION ${INCLUDE_INSTALL_DIR} FILES_MATCHING PATTERN "*.h"  PATTERN
".svn" EXCLUDE PATTERN "CMakeFiles" EXCLUDE PATTERN "PhysXGeometry" EXCLUDE)
				INSTALL(FILES ../btBulletDynamicsCommon.h
DESTINATION ${INCLUDE_INSTALL_DIR}/BulletDynamics)
			ENDIF (APPLE AND BUILD_SHARED_LIBS AND FRAMEWORK)
		ENDIF (${CMAKE_MAJOR_VERSION}.${CMAKE_MINOR_VERSION} GREATER 2.5)

		IF (APPLE AND BUILD_SHARED_LIBS AND FRAMEWORK)
			SET_TARGET_PROPERTIES(BulletDynamics PROPERTIES FRAMEWORK true)
			SET_TARGET_PROPERTIES(BulletDynamics PROPERTIES PUBLIC_HEADER "${Root_HDRS}")
			# Have to list out sub-directories manually:
			SET_PROPERTY(SOURCE ${ConstraintSolver_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/ConstraintSolver)
			SET_PROPERTY(SOURCE ${Dynamics_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/Dynamics)
			SET_PROPERTY(SOURCE ${Vehicle_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/Vehicle)
			SET_PROPERTY(SOURCE ${Character_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/Character)
			SET_PROPERTY(SOURCE ${Featherstone_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/Featherstone)
			SET_PROPERTY(SOURCE ${MLCPSolvers_HDRS} PROPERTY MACOSX_PACKAGE_LOCATION Headers/MLCPSolvers)
		ENDIF (APPLE AND BUILD_SHARED_LIBS AND FRAMEWORK)
	ENDIF (NOT INTERNAL_CREATE_DISTRIBUTABLE_MSVC_PROJECTFILES)
ENDIF (INSTALL_LIBS)
IF(INSTALL_LIBS AND BUILD_PHYSX_SCENE_GEOMETRY)
	INSTALL(FILES PhysXGeometry/upstream/LICENSE.md DESTINATION share/licenses/BulletDynamics RENAME PhysX-LICENSE.md)
ENDIF()
