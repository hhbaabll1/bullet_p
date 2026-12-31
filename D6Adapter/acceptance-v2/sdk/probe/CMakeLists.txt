cmake_minimum_required(VERSION 3.20)
project(OriginalSwitchProbe LANGUAGES CXX)
enable_testing()
# The upstream standalone entry allows an existing BulletDynamics target.
# Use imported archives only to inspect the entry point and the CTest roster.
set(A "/home/ai/wangky/physics/D6Adapter")
set(P "${A}/../D6/bullet/PhysX D6")
set(BULLET_ROOT "${A}/../D6/bullet/bullet3-master" CACHE PATH "D6 Bullet sources")
foreach(lib BulletDynamics BulletCollision LinearMath)
  add_library(${lib} STATIC IMPORTED)
  set_target_properties(${lib} PROPERTIES IMPORTED_LOCATION
    "${A}/build/step01-20261215-122702-3tByYx/d6/bullet3/src/${lib}/lib${lib}.a")
endforeach()
if(STANDALONE_ENTRY)
  add_subdirectory("${P}/standalone" standalone)
else()
  add_subdirectory("${P}" bridge)
endif()
