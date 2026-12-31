#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_LIBRARY_PATH LD_PRELOAD
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
R=$1 W=$2 mode=$3
[[ $R == "$A/results/"* && $W == "$A/build/"* && $(realpath -m "$R") == "$R" && $(realpath -m "$W") == "$W" ]]
mkdir "$R" "$W"
export PATH="$HOME/.local/bin:$PATH" TMPDIR="$W"
cd "$W"
exec 4>"$R/commands.log"
BASH_XTRACEFD=4
set -x
san=OFF
if [[ $mode == sanitized ]];then
  san=ON
  export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
fi
for f in "$S" "$A/external-v2" "$A/host-hooks-v1";do (cd "$f" && sha256sum -c --quiet SOURCE.sha256);done
cmake -S "$S" -B "$W" -DSANITIZE="$san" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/install" >"$R/configure.log" 2>&1
cp overlay/binding.patch compile_commands.json "$R"
cmake --build . --parallel 8 >"$R/build.log" 2>&1
plugin="$W/libD6Build.so.2.0.0"
nm -D --defined-only "$plugin" >"$R/provider.symbols"
readelf -d "$plugin" >"$R/provider.dynamic"
if grep 'Bullet' "$R/provider.dynamic"; then exit 22;fi
./setter_oracle "$W/source_rows.bin" "$W/orientations.bin" >"$W/setters.bin" 2>"$R/setter.log"
cp setters.bin source_rows.bin orientations.bin "$R"
for p in float double;do
  nm -C --defined-only driver_$p >"driver-$p.nm"
  grep ' T btDiscreteDynamicsWorld::stepSimulation(' "driver-$p.nm" >"$R/$p.symbols"
  test "$(wc -l <"$R/$p.symbols")" = 1
  if grep -E 'physxbridge::prepareD6Drive|TwoPhaseWorld|__wrap_' "driver-$p.nm";then exit 21;fi
done
ctest -j 4 --output-on-failure --output-junit "$R/results.xml" >"$R/ctest.log" 2>&1
mkdir "$R/rows"
./oracle "$plugin" "$R/rows" float.pairs double.pairs frames4.pairs frames8.pairs >"$R/oracle.log" 2>&1
cmp "$R/rows/original.tsv" "$R/rows/external.tsv"
sha256sum *.pairs >"$R/pairs.sha256"
for f in float double;do
  "./replay_$f" "$plugin" "$R/rows/inputs.bin" >"$R/replay_$f.log"
done
if [[ $mode == normal ]];then
  cmake --install . >"$R/install.log"
  (cd install;find . -type f -print0|sort -z|xargs -0 sha256sum) >"$R/install.sha256"
  cmake -S install/share/d6b/example -B consumer -DCMAKE_PREFIX_PATH="$W/install" >"$R/consumer.log" 2>&1
  cmake --build consumer --parallel 3 >>"$R/consumer.log" 2>&1
  (cd consumer;ctest -V) >>"$R/consumer.log" 2>&1
  base="$A/build/step13-20261215-094250Z-verified"
  python3 -B "$S/tools/relink.py" "$A/host-hooks-v1/tools/regress.py" "$W/relink.py"
  for p in float double;do
    mkdir "$W/compat-$p"
    python3 -B "$W/relink.py" "$base/$p" "$base" "$W/compat-$p" "$R" >"$R/v1-$p.log" 2>&1
    tail -1 "$R/v1-$p.log"
  done
fi
tail -4 "$R/ctest.log"
cat "$R/oracle.log"
echo PASS "$mode"
