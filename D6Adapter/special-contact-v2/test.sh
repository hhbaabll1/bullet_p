set -euo pipefail
d=$1
i=$2
out=$3
san=${4:-OFF}
mkdir -p "$out"
cmake -S "$d/tests" -B "$d/build" -DCMAKE_PREFIX_PATH="$i" -DCMAKE_BUILD_TYPE=Release -DPROVIDER="$i/lib/libD6Build.so.2" -DEVIDENCE="$out" -DSAN="$san" > "$out/configure.log" 2>&1 || { tail -15 "$out/configure.log";exit 1; }
cmake --build "$d/build" --parallel 4 >"$out/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error ' "$out/build.log" |cut -c1-250|head -12;exit 1; }
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir "$d/build" --output-on-failure -j 2 > "$out/ctest.log" 2>&1 || { grep -A2 -E 'Failed|Exception' "$out/ctest.log"|head -22;exit 1; }
tail -4 "$out/ctest.log"
