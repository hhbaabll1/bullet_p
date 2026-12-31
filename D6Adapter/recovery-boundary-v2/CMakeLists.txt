cmake_minimum_required(VERSION 3.21)
project(Recovery LANGUAGES C CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
include(CTest)
option(SAN "Instrument consumer" OFF)
if(NOT EVIDENCE)
  set(EVIDENCE "${CMAKE_BINARY_DIR}/observations")
endif()
file(MAKE_DIRECTORY "${EVIDENCE}")
if(NOT IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
  message(FATAL_ERROR "run assemble.py first to stage the original fixtures")
endif()
set(F "${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
file(READ "${F}/loaded.cpp" loaded)
string(REPLACE "auto status=h.step(f.w,&step,sizeof step);" [=[
    D6SReportV2 rr{};
    auto status=d6s_step(&h,f.w,&step,sizeof step,D6S_ALL,&rr,sizeof rr);
    CHECK(status==D6_OK && rr.substeps==1 && rr.patch_pairs==1 && rr.cold_pairs==1);
    CHECK(rr.slide_patches==unsigned(group==6 && (option==1||option==2)));
    CHECK(rr.roll_rows==unsigned(group==7 && option)*2);
    CHECK(rr.spin_rows==unsigned(group==7 && option));
    CHECK(rr.updates==10*(rr.roll_rows+rr.spin_rows));
    CHECK(rr.gyro_bodies==unsigned(group==8 && option));
    CHECK(rr.rolling_pairs==unsigned(group==7 && option>1));
]=] patched "${loaded}")
if(patched STREQUAL loaded)
    message(FATAL_ERROR "loaded fixture changed")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/enabled.cpp" "#include <d6s/host.h>\n${patched}")
foreach(p float double)
  foreach(case ccd18 islands18 atomic18 feedback recovery rollback coupling platform loaded enabled axes gyro routing friction islands boundary angular guards pairs response)
    if(case STREQUAL atomic18 AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/atomic18.cpp")
      continue()
    endif()
    set(src "${CMAKE_CURRENT_SOURCE_DIR}/${case}.cpp")
    if(case STREQUAL enabled)
      set(src "${CMAKE_CURRENT_BINARY_DIR}/enabled.cpp")
    elseif(EXISTS "${F}/${case}.cpp")
      set(src "${F}/${case}.cpp")
    endif()
    set(t "${case}_${p}")
    add_executable(${t} "${src}")
    target_link_libraries(${t} PRIVATE D6B::Host_${p})
    target_include_directories(${t} PRIVATE "${F}")
    target_compile_features(${t} PRIVATE cxx_std_17)
    target_compile_options(${t} PRIVATE -ffp-contract=off)
    if(SAN)
      target_compile_options(${t} PRIVATE -fno-pie -O1 -g1 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
      target_link_options(${t} PRIVATE -no-pie -fsanitize=address,undefined)
    endif()
    add_test(NAME ${t} COMMAND ${t} "${PROVIDER}" "${EVIDENCE}/${t}.csv")
  endforeach()
endforeach()
