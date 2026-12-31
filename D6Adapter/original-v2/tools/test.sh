#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C.UTF-8 PATH=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin:"$PATH"
unset LD_PRELOAD LD_LIBRARY_PATH
ulimit -c 0
umask 077
S=$(cd "$(dirname "$0")/.." && pwd -P)
A=/home/ai/wangky/physics/D6Adapter
R=$1
W=$2
[[ $R == "$A/results/"* && $W == "$A/build/"* && $(realpath -m "$R") == "$R" && $(realpath -m "$W") == "$W" ]]
mkdir "$W" "$R"
cd "$W"
export TMPDIR=$W
opt=OFF
if [[ $3 == sanitized ]];then
  opt=ON
  export ASAN_OPTIONS=halt_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
fi
(cd "$A/external-v2";sha256sum --quiet -c SOURCE.sha256)
cmake -S "$S" -B "$W" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/install" -DD6_ADAPTER_ROOT="$A" -DD6O_SANITIZE="$opt" > "$R/configure.log"
cmake --build "$W" -j4 >"$R/build.log" 2>&1
cp compile_commands.json "$R/"
nm -D --defined-only libD6Original.so.2 > "$R/client.exports"
readelf -d libD6Original.so.2 > "$R/client.dynamic"
nm -C --defined-only libD6Original.so.2 >"$R/client.nm"
nm -C --defined-only d6-original-fp32 >"$R/engine.nm"
grep -q ' d6x_query@@D6X_2.0$' "$R/client.exports"
if grep -E 'btDiscreteDynamicsWorld|TwoPhaseWorld|physxbridge::prepareD6Drive' "$R/client.nm";then exit 1;fi
if grep -E 'bullet_p/|libD6Adapter|libD6Prep' engine.map;then exit 1;fi
for name in TwoPhaseWorld::stepSimulation TwoPhaseContext::capture 'TwoPhaseSolver<physxbridge::TwoPhasePGSBase>' 'physxbridge::prepareD6Drive' btBulletP2PPhaseConstraint btPhysXD6DriveConstraint;do
  grep -F -m1 "$name" "$R/engine.nm" >> "$R/engine.symbols"
done
gzip "$R/"*.nm
gzip -c engine.map >"$R/engine.map.gz"
taskset -c 2 ctest --test-dir "$W" -j1 --timeout 120 --output-on-failure --no-tests=error --test-output-size-passed 65536 --output-junit "$R/results.xml" |tee "$R/test.log"
cp Testing/Temporary/LastTest.log "$R/full.log"
F="$A/build/step01-20261215-122702-3tByYx/d6/bridge"
P="$A/build/step13-20261215-094250Z-verified/install/prep/lib/libD6Prep.so.1.0.0"
for mode in cold warm restart scaled; do
  taskset -c 2 "$F/PhysXBridgePgsExample" --check --steps=240 --mode="$mode" >"$R/$mode.direct"
  taskset -c 2 "$W/example_match" "$P" "$mode" >"$R/$mode.external"
  diff -u "$R/$mode.direct" "$R/$mode.external"
  tail -1 "$R/$mode.external"
  taskset -c 2 "$F/PhysXBridgePgsExample" --check --steps=240 --mode="$mode" --reverse >"$R/$mode.reverse.direct"
  taskset -c 2 "$W/example_match" "$P" "$mode" --reverse >"$R/$mode.reverse.external"
  diff -u "$R/$mode.reverse.direct" "$R/$mode.reverse.external"
  tail -1 "$R/$mode.reverse.external"
done
cmake --install "$W" > "$R/install.log"
(cd install; find . -type f -print0|sort -z|xargs -0 sha256sum) >"$R/install.sha256"
if [[ $3 != sanitized ]];then
  cmake -S install/share/d6original/examples -B app -DCMAKE_PREFIX_PATH="$W/install" >"$R/app.log"
  cmake --build app -j2 >>"$R/app.log" 2>&1
  ldd app/drive >>"$R/app.log"
  taskset -c 2 app/drive "$W/install/lib/libD6Prep.so.1.0.0" |tee -a "$R/app.log"
fi
echo PASS "$3"
