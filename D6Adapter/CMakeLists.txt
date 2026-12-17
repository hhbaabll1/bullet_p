cmake_minimum_required(VERSION 3.21)
project(D6Adapter VERSION 1.9.0 LANGUAGES C CXX)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
  message(FATAL_ERROR "Use a separate build directory on Linux")
endif()
include(GNUInstallDirs)
include(cmake/Inputs.cmake)
option(D6_BUILD_PREP "Build libD6Prep.so from the external project" ON)
option(D6_BUILD_ADAPTER "Build the static host adapter" ON)
option(D6_BUILD_EXAMPLES "Build host examples and baseline" ON)
option(D6_BUILD_TESTS "Build boundary tests" ON)
option(D6_SANITIZE "Instrument adapter, wrapper and tests with ASan/UBSan" OFF)
set(D6_ROOT "${PROJECT_SOURCE_DIR}/../D6" CACHE PATH "Pinned D6 project")
set(BULLET_P_ROOT "${PROJECT_SOURCE_DIR}/../bullet_p" CACHE PATH "Pinned bullet_p project")
set(D6_PRECISION float CACHE STRING "Host precision")
set_property(CACHE D6_PRECISION PROPERTY STRINGS float double)
set(BULLET_P_BUILD "${BULLET_P_ROOT}/build/native-complex-20261215/${D6_PRECISION}" CACHE PATH "Existing matching host build")
set(D6_TEST_PLUGIN "" CACHE FILEPATH "Test an existing provider in adapter-only mode")
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_SKIP_RPATH ON)
if(D6_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

set(guard_roots "${D6_ROOT}" "${BULLET_P_ROOT}" "${PROJECT_SOURCE_DIR}/../D6" "${PROJECT_SOURCE_DIR}/../bullet_p")
foreach(root IN LISTS guard_roots)
  reject_nested("${root}")
endforeach()
configure_file(cmake/GuardInstall.cmake.in GuardInstall.cmake @ONLY)
install(SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/GuardInstall.cmake")
add_library(D6Contract INTERFACE)
target_include_directories(D6Contract INTERFACE "${PROJECT_SOURCE_DIR}/include")
install(FILES include/d6adapter/prep.h include/d6adapter/policy.h include/d6adapter/reuse.h include/d6adapter/advanced.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/d6adapter")
if(D6_BUILD_PREP)
  set(bridge "${D6_ROOT}/bullet/PhysX D6")
  set(prep_sources)
  foreach(unit IN ITEMS Joint Hard Limit Linear3 D6Lock D6Limit D6Drive)
    foreach(ext IN ITEMS cpp h)
      check_input(D6 "${bridge}/PhysX${unit}Prep.${ext}")
    endforeach()
    list(APPEND prep_sources "${bridge}/PhysX${unit}Prep.cpp")
  endforeach()
  check_input(D6 "${bridge}/JointMassScale.h")
  check_input(D6 "${D6_ROOT}/physx/include/PxConstraintDesc.h")
  check_input(D6 "${D6_ROOT}/physx/include/extensions/PxD6Joint.h")
  set(policy_sources)
  foreach(unit IN ITEMS Preprocess ZeroRows RowResponse SpringAssembly ImpulseSnapshot ImpulseReuse MixedImpulseBasis PreparedImpulseBasis PreparedImpulseReuse)
    check_input(D6 "${bridge}/PhysX${unit}.cpp")
    if(NOT unit STREQUAL "PreparedImpulseBasis")
      check_input(D6 "${bridge}/PhysX${unit}.h")
    endif()
    list(APPEND policy_sources "${bridge}/PhysX${unit}.cpp")
  endforeach()
  check_input(D6 "${bridge}/PhysXPrepProfile.h")
  check_input(D6 "${bridge}/PhysXImpulseReuseDetail.h")
  add_library(D6Prep SHARED src/prep.cpp src/policy.cpp src/reuse.cpp ${prep_sources} ${policy_sources})
  target_link_libraries(D6Prep PRIVATE D6Contract)
  target_include_directories(D6Prep PRIVATE "${bridge}" "${D6_ROOT}/physx/include")
  target_compile_definitions(D6Prep PRIVATE D6PREP_EXPORTS D6_SOURCE_REVISION="${D6_REV}" NDEBUG)
  target_compile_options(D6Prep PRIVATE -ffp-contract=off $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
  set(map "${PROJECT_SOURCE_DIR}/cmake/exports.map")
  set_target_properties(D6Prep PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES
      VERSION 1.0.0 SOVERSION 1 LINK_DEPENDS "${map}")
  target_link_options(D6Prep PRIVATE "-Wl,--version-script=${map}" -Wl,-z,defs "-Wl,-Map,${CMAKE_BINARY_DIR}/D6Prep.map")
  install(TARGETS D6Prep LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
  install(FILES "${bridge}/NVIDIA-LICENSE.txt" "${bridge}/BULLET-LICENSE.txt"
          DESTINATION "${CMAKE_INSTALL_DATADIR}/D6Adapter/licenses")
  set(D6_TEST_PLUGIN "$<TARGET_FILE:D6Prep>")
endif()

if(D6_BUILD_ADAPTER OR D6_BUILD_EXAMPLES)
  if(NOT D6_PRECISION MATCHES "^(float|double)$")
    message(FATAL_ERROR "D6_PRECISION must be float or double")
  endif()
  if(D6_PRECISION STREQUAL double)
    set(expected ON)
    set(width 8)
  else()
    set(expected OFF)
    set(width 4)
  endif()
  file(STRINGS "${BULLET_P_BUILD}/CMakeCache.txt" precision REGEX "^USE_DOUBLE_PRECISION:BOOL=")
  if(NOT precision STREQUAL "USE_DOUBLE_PRECISION:BOOL=${expected}")
    message(FATAL_ERROR "D6_PRECISION and host CMakeCache disagree")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${BULLET_P_BUILD}/CMakeCache.txt")
  foreach(header IN ITEMS BulletDynamics/ConstraintSolver/btPhysXCustomConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h
                          BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h
                          BulletDynamics/ConstraintSolver/btPhysXOrdinaryRigidJoint.h
                          BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h
                          BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h
                          BulletDynamics/ConstraintSolver/btHingeConstraint.h
                          BulletDynamics/ConstraintSolver/btSliderConstraint.h
                          BulletDynamics/ConstraintSolver/btGeneric6DofConstraint.h
                          BulletDynamics/ConstraintSolver/btFixedConstraint.h
                          BulletDynamics/ConstraintSolver/btSolverBody.h
                          BulletDynamics/ConstraintSolver/btSolverConstraint.h
                          BulletDynamics/ConstraintSolver/btDistanceConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h
                          BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h
                          BulletDynamics/ConstraintSolver/btPhysXContactInput.h
                          BulletDynamics/ConstraintSolver/btTypedConstraint.h
                          BulletDynamics/ConstraintSolver/btConstraintExtension.h
                          BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h
                          BulletDynamics/Featherstone/btPhysXArticulation.h
                          BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h
                          BulletDynamics/Featherstone/btPhysXArticulationTgs.h
                          BulletDynamics/Dynamics/btPhysXRuntimeState.h
                          BulletDynamics/Dynamics/btPhysXContactRouting.h
                          BulletDynamics/Dynamics/btPhysXContactScene.h
                          BulletDynamics/Dynamics/btRigidBody.h
                          BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h
                          BulletDynamics/Dynamics/btPhysXTgsBody.h
                          BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h LinearMath/btScalar.h)
    check_input(Host "${BULLET_P_ROOT}/src/${header}")
  endforeach()
  add_library(BulletHost INTERFACE)
  target_include_directories(BulletHost SYSTEM INTERFACE "${BULLET_P_ROOT}/src")
  target_compile_definitions(BulletHost INTERFACE D6_HOST_BYTES=${width} $<$<STREQUAL:${D6_PRECISION},double>:BT_USE_DOUBLE_PRECISION>)
  foreach(name IN ITEMS BulletDynamics BulletCollision LinearMath)
    set(path "${BULLET_P_BUILD}/src/${name}/lib${name}.a")
    check_input("${D6_PRECISION}" "${path}")
    add_library(Host::${name} STATIC IMPORTED)
    set_target_properties(Host::${name} PROPERTIES IMPORTED_LOCATION "${path}")
    target_link_libraries(BulletHost INTERFACE Host::${name})
  endforeach()
endif()
if(D6_BUILD_ADAPTER)
  find_package(Threads REQUIRED)
  add_library(D6Adapter STATIC src/loader.cpp src/adapter.cpp src/parameters.cpp src/joint.cpp src/world.cpp src/lifecycle.cpp src/checkpoint.cpp src/si.cpp src/advanced.cpp)
  add_library(D6::Adapter ALIAS D6Adapter)
  target_link_libraries(D6Adapter PUBLIC D6Contract BulletHost PRIVATE ${CMAKE_DL_LIBS} Threads::Threads)
  target_compile_definitions(D6Adapter PRIVATE D6_SOURCE_REVISION="${D6_REV}")
  target_compile_options(D6Adapter PRIVATE -Wall -Wextra -Werror)
  set_target_properties(D6Adapter PROPERTIES POSITION_INDEPENDENT_CODE YES)
  install(TARGETS D6Adapter ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}/d6adapter/${D6_PRECISION}")
  install(FILES include/d6adapter/module.hpp include/d6adapter/adapter.hpp include/d6adapter/joint.hpp include/d6adapter/world.hpp include/d6adapter/checkpoint.hpp
          DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/d6adapter")
endif()
function(d6_executable name)
  add_executable(${name} ${ARGN})
  target_link_options(${name} PRIVATE "-Wl,-Map,${CMAKE_BINARY_DIR}/${name}.map")
  if(D6_SANITIZE)
    target_link_options(${name} PRIVATE -no-pie)
  endif()
endfunction()
if(D6_BUILD_EXAMPLES)
  d6_executable(host_only examples/mixed.cpp)
  target_link_libraries(host_only PRIVATE BulletHost)
  if(D6_BUILD_ADAPTER)
    d6_executable(d6_example examples/mixed.cpp)
    target_compile_definitions(d6_example PRIVATE D6_WITH_ADAPTER)
    target_link_libraries(d6_example PRIVATE D6Adapter)
    d6_executable(pgs_example examples/pgs.cpp)
    target_compile_options(pgs_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(pgs_example PRIVATE D6Adapter)
    d6_executable(checkpoint_example examples/checkpoint.cpp)
    target_compile_options(checkpoint_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(checkpoint_example PRIVATE D6Adapter)
    d6_executable(articulation_example examples/articulation.cpp)
    target_compile_options(articulation_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(articulation_example PRIVATE D6Adapter)
    d6_executable(advanced_example examples/advanced.cpp)
    target_compile_options(advanced_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(advanced_example PRIVATE D6Adapter)
    d6_executable(three_example examples/three.cpp)
    target_compile_options(three_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(three_example PRIVATE D6Adapter)
    d6_executable(tgs_example examples/tgs.cpp)
    target_compile_options(tgs_example PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(tgs_example PRIVATE D6Adapter)
  endif()
endif()
if(D6_BUILD_TESTS)
  enable_testing()
  include(tests/Tests.cmake)
endif()

