set -euo pipefail
p=$1
t="$W/$p"
o="$R/$p/${2:-groups}"
mkdir "$o"
src="$W/$p-src"
grep -q 'group.cmake' "$src/CMakeLists.txt" || echo 'include("${D6_ADAPTER_ROOT}/recovery-boundary-v2/group.cmake")' >>"$src/CMakeLists.txt"
cmake -S "$src" -B "$t" > "$o/configure.log"
cmake --build "$t" --target group_fault lr_group lr_diag --parallel 3 > "$o/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error ' "$o/build.log"|cut -c1-250 |head -10;exit 1; }
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 LD_LIBRARY_PATH="$t/group-only" "$t/lr_group" "$t/install/lib/libD6Prep.so.1.0.0" "$o/test.csv" >"$o/test.log" 2>&1 || { head -10 "$o/test.log"; tail -1 "$o/test.csv";exit 1; }
tail -1 "$o/test.log"
LD_LIBRARY_PATH="$t/install/lib" "$t/lr_diag" "$t/install/lib/libD6Prep.so.1.0.0" "$o/diagnostic.csv" > "$o/diagnostic.log" 2>&1 || { head -8 "$o/diagnostic.log";exit 1; }
tail -1 "$o/diagnostic.log"
