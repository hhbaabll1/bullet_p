if(NOT TARGET D6History::Client)
  get_filename_component(prefix "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
  add_library(D6History::Client SHARED IMPORTED)
  set_target_properties(D6History::Client PROPERTIES IMPORTED_LOCATION "${prefix}/lib/libD6History.so.2"
     INTERFACE_INCLUDE_DIRECTORIES "${prefix}/include")
  set(D6History_PROVIDER "${prefix}/lib/libD6Prep.so.1.0.0")
  unset(prefix)
endif()
