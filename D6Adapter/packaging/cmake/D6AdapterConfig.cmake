# Relocatable Linux SDK. Select the Bullet ABI before find_package().
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8 OR
   NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  message(FATAL_ERROR "This binary D6Adapter package requires a Linux x86-64 toolchain")
endif()
if(NOT DEFINED D6_PRECISION OR NOT D6_PRECISION MATCHES "^(float|double)$")
  message(FATAL_ERROR "Set D6_PRECISION to float or double before find_package(D6Adapter)")
endif()

get_filename_component(_d6_root "${CMAKE_CURRENT_LIST_DIR}/.." REALPATH)
set(_d6_lib "${_d6_root}/lib/${D6_PRECISION}")
set(D6Adapter_VERSION "1.9.0")
set(D6Adapter_PLUGIN "${_d6_root}/lib/libD6Prep.so.1.0.0")
if(TARGET D6Adapter::D6Adapter)
  get_target_property(_d6_import D6Adapter::D6Adapter IMPORTED_LOCATION)
  if(NOT _d6_import STREQUAL "${_d6_lib}/libD6Adapter.a")
    message(FATAL_ERROR "Use one D6Adapter package and precision per build")
  endif()
  return()
endif()
foreach(_d6_file IN ITEMS
    "${D6Adapter_PLUGIN}"
    "${_d6_root}/include/d6adapter/joint.hpp"
    "${_d6_root}/host/include/btBulletDynamicsCommon.h"
    "${_d6_lib}/libD6Adapter.a"
    "${_d6_lib}/libBulletDynamics.a"
    "${_d6_lib}/libBulletCollision.a"
    "${_d6_lib}/libLinearMath.a")
  if(NOT EXISTS "${_d6_file}")
    message(FATAL_ERROR "Incomplete D6Adapter SDK: missing ${_d6_file}")
  endif()
endforeach()

include(CMakeFindDependencyMacro)
find_dependency(Threads)
add_library(D6Adapter::Host INTERFACE IMPORTED)
target_include_directories(D6Adapter::Host SYSTEM INTERFACE "${_d6_root}/host/include")
if(D6_PRECISION STREQUAL "double")
  target_compile_definitions(D6Adapter::Host INTERFACE D6_HOST_BYTES=8 BT_USE_DOUBLE_PRECISION)
else()
  target_compile_definitions(D6Adapter::Host INTERFACE D6_HOST_BYTES=4)
endif()
target_link_libraries(D6Adapter::Host INTERFACE
  "${_d6_lib}/libBulletDynamics.a" "${_d6_lib}/libBulletCollision.a"
  "${_d6_lib}/libLinearMath.a" Threads::Threads ${CMAKE_DL_LIBS})

add_library(D6Adapter::D6Adapter STATIC IMPORTED)
set_target_properties(D6Adapter::D6Adapter PROPERTIES
  IMPORTED_LOCATION "${_d6_lib}/libD6Adapter.a"
  INTERFACE_COMPILE_FEATURES cxx_std_11
  INTERFACE_INCLUDE_DIRECTORIES "${_d6_root}/include"
  INTERFACE_LINK_LIBRARIES D6Adapter::Host)
# The provider is loaded at run time by absolute path, never linked into consumers.
