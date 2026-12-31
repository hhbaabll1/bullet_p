#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
export PATH=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin:"$PATH"
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONOPTIMIZE
ulimit -c 0
S=$(cd "$(dirname "$0")/.." && pwd -P)
A=/home/ai/wangky/physics/D6Adapter
OUT="$1"; W="$2"; mode="$3"
[[ "$OUT" == "$A/results/"* && "$W" == "$A/build/"* && $(realpath -m "$OUT") == "$OUT" && $(realpath -m "$W") == "$W" ]]
mkdir "$OUT" "$W"
cd "$W"
export TMPDIR=$W
opts=()
if [[ $mode == sanitized ]];then
  export ASAN_OPTIONS=halt_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
  opts+=(-DD6X_SANITIZE=ON)
fi
if [[ $mode == raw ]];then opts+=(-DD6X_BUILD_HOST=OFF);fi
cmake -S "$S" -B "$W" -DD6_ADAPTER_ROOT="$A" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/install" "${opts[@]}" >"$OUT/configure.log"
cmake --build "$W" -j4 >"$OUT/build.log"
ctest --test-dir "$W" --output-on-failure --no-tests=error --output-junit "$OUT/results.xml" |tee "$OUT/test.log"
cmake --install "$W" >"$OUT/install.log"
cp compile_commands.json "$OUT"
nm -D --defined-only libD6External.so > "$OUT/runtime.symbols"
readelf -d libD6External.so > "$OUT/runtime.dynamic"
grep -q ' d6x_query@@D6X_2.0$' "$OUT/runtime.symbols"
if grep -E 'NEEDED.*(Bullet|D6Prep|PhysX)' "$OUT/runtime.dynamic"; then exit 1;fi
if [[ $mode != raw ]];then
  for p in float double;do
    nm -C --defined-only run_"$p" > "$OUT/$p.nm"
    test "$(grep -c ' T btDiscreteDynamicsWorld::stepSimulation(' "$OUT/$p.nm")" = 1
    if grep -E 'TwoPhaseWorld|TwoPhasePGS|physxbridge::prepareD6Drive' "$OUT/$p.nm";then exit 1;fi
    grep -E ' T (btDiscreteDynamicsWorld::stepSimulation|d6x_host_query)' "$OUT/$p.nm" >"$OUT/$p.exports"
    gzip "$OUT/$p.nm"
  done
fi
(cd install; find . -type f -print0|sort -z|xargs -0 sha256sum) >"$OUT/install.sha256"
if [[ $mode != sanitized ]];then
  plugin="$A/build/step13-20261215-094250Z-verified/install/prep/lib/libD6Prep.so.1.0.0"
  cmake -S install/share/d6x/examples -B consumer -DCMAKE_PREFIX_PATH="$W/install" >"$OUT/consumer.log"
  cmake --build consumer -j3 >>"$OUT/consumer.log"
  consumer/raw "$plugin" >>"$OUT/consumer.log"
  if [[ $mode == normal ]];then
    for p in float double;do
      for r in 1 2 3A 3B;do
        echo "$p route $r" >>"$OUT/consumer.log"
        consumer/mixed_"$p" "$plugin" "$r" >>"$OUT/consumer.log"
      done
    done
  fi
fi
echo "D6X TEST PASS $mode"
