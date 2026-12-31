#!/usr/bin/env bash
set -euo pipefail
tag=$1; flavor=$2; profile=$3
b=$W/$tag; r=$R/$tag
mkdir "$b" "$r"
mode=OFF
if [[ $flavor == sanitized ]];then
 mode=ON
 export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
fi
args=()
if [[ "$flavor" != host ]];then args+=("-DENGINE=$W/$flavor/install");fi
cmake -S "$S" -B "$b" -DCMAKE_BUILD_TYPE=Release -DSAN="$mode" -DPROFILE="$profile" "${args[@]}" >"$r/configure.log" 2>&1
cmake --build "$b" -j5 >"$r/build.log" 2>&1 || { grep -m8 -E 'error:|undefined reference' "$r/build.log";exit 2; }
ctest --test-dir "$b" -j2 --timeout 180 --output-on-failure --no-tests=error --output-junit "$r/results.xml" 2>&1 | tee "$r/test.log"
cp "$b/Testing/Temporary/LastTest.log" "$r/full.log"
cp "$b/compile_commands.json" "$r/"
