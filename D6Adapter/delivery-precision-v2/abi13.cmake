# Keep each host in its own process. Both source files consume installed headers.
foreach(width IN ITEMS float double)
  add_executable(abi13_${width} abi13.c abi13.cpp)
  target_link_libraries(abi13_${width} PRIVATE D6B::Host_${width})
  add_test(NAME abi13_${width} COMMAND abi13_${width} "${plugin}")
endforeach()
