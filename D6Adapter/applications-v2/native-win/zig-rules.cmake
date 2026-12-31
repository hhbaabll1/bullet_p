foreach(lang C CXX)
  # Zig's COFF linker rejects -v. Keep the ABI probe, omit its verbose flag.
  set(CMAKE_${lang}_VERBOSE_FLAG "")
  set(CMAKE_${lang}_VERBOSE_LINK_FLAG "")
  set(CMAKE_${lang}_ARCHIVE_CREATE "<CMAKE_AR> ar rcs <TARGET> <LINK_FLAGS> <OBJECTS>")
  set(CMAKE_${lang}_ARCHIVE_APPEND "<CMAKE_AR> ar r <TARGET> <LINK_FLAGS> <OBJECTS>")
  set(CMAKE_${lang}_ARCHIVE_FINISH "")
  set(CMAKE_${lang}_LINK_EXECUTABLE "<CMAKE_${lang}_COMPILER> <FLAGS> <LINK_FLAGS> <OBJECTS> -o <TARGET> <LINK_LIBRARIES>")
endforeach()
