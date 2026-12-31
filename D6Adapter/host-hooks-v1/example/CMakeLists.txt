cmake_minimum_required(VERSION 3.13)
project(SolverHooksExample LANGUAGES CXX)
set(HOOK_PREFIX "" CACHE PATH "Installed solver hooks and replacement dynamics archive")
set(BULLET_ROOT "" CACHE PATH "Original bullet_p checkout")
set(PRECISION "float" CACHE STRING "Host scalar type")
set_property(CACHE PRECISION PROPERTY STRINGS float double)
if(NOT PRECISION MATCHES "^(float|double)$")
  message(FATAL_ERROR "PRECISION must be float or double")
endif()
if(NOT EXISTS "${HOOK_PREFIX}/include/BulletDynamics/ConstraintSolver/btSolverHooks.h"
   OR NOT EXISTS "${BULLET_ROOT}/src/btBulletDynamicsCommon.h")
  message(FATAL_ERROR "Set HOOK_PREFIX and BULLET_ROOT to the matching installation and host")
endif()
find_package(Threads REQUIRED)
set(HOST_LIBS "${BULLET_ROOT}/build/native-complex-20261215/${PRECISION}/src")
add_executable(hook_example main.cpp)
target_compile_features(hook_example PRIVATE cxx_std_11)
if(PRECISION STREQUAL "double")
  target_compile_definitions(hook_example PRIVATE BT_USE_DOUBLE_PRECISION)
endif()
target_include_directories(hook_example PRIVATE "${HOOK_PREFIX}/include" "${BULLET_ROOT}/src")
target_link_libraries(hook_example PRIVATE
  "${HOOK_PREFIX}/lib/${PRECISION}/libBulletDynamics.a"
  "${HOST_LIBS}/BulletCollision/libBulletCollision.a"
  "${HOST_LIBS}/LinearMath/libLinearMath.a"
  Threads::Threads ${CMAKE_DL_LIBS})
enable_testing()
add_test(NAME native_point COMMAND hook_example)
