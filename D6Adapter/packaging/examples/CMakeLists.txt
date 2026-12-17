cmake_minimum_required(VERSION 3.21)
project(D6AdapterExamples LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(D6Adapter CONFIG REQUIRED)
enable_testing()

foreach(demo IN ITEMS installed pgs tgs three checkpoint advanced articulation mixed)
  add_executable(${demo} ${demo}.cpp)
  target_link_libraries(${demo} PRIVATE D6Adapter::D6Adapter)
  target_compile_options(${demo} PRIVATE -Wall -Wextra -Werror)
  if(NOT demo STREQUAL "checkpoint")
    add_test(NAME ${demo} COMMAND ${demo} "${D6Adapter_PLUGIN}")
  endif()
endforeach()
target_compile_definitions(installed PRIVATE D6_TEST_REFERENCED)
target_compile_definitions(mixed PRIVATE D6_WITH_ADAPTER)

# Two invocations with independent processes. The fixture also handles ctest -R checkpoint_read.
foreach(op IN ITEMS write read)
  add_test(NAME checkpoint_${op} COMMAND checkpoint "${D6Adapter_PLUGIN}"
    ${op} "${CMAKE_CURRENT_BINARY_DIR}/checkpoint.d6")
endforeach()
set_tests_properties(checkpoint_write PROPERTIES FIXTURES_SETUP state_file)
set_tests_properties(checkpoint_read PROPERTIES FIXTURES_REQUIRED state_file)

add_executable(host_only mixed.cpp)
target_link_libraries(host_only PRIVATE D6Adapter::Host)
add_test(NAME host_only COMMAND host_only)
# Check the provider error code and diagnostic, not just an arbitrary failure.
add_test(NAME missing_plugin COMMAND bash -c [=[
  msg=$("$1" "$2" 2>&1)
  result=$?
  echo "$msg"
  [[ $result == 3 && $msg == "D6 load failed: cannot load provider" ]]
]=] _ "$<TARGET_FILE:mixed>" "${CMAKE_CURRENT_BINARY_DIR}/missing.so")
