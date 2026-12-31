#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_PRELOAD LD_LIBRARY_PATH
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
R=$1 W=$2 mode=$3
[[ $R == "$A/results/"* && $W == "$A/build/"* && $(realpath -m "$R") == "$R" && $(realpath -m "$W") == "$W" ]]
umask 077
ulimit -c 0
mkdir "$R" "$W"
export PATH="$HOME/.local/bin:$PATH" TMPDIR="$W"
exec 4>"$R/commands.log"
BASH_XTRACEFD=4
set -x
for project in "$S" "$A/original-v2" "$A/external-v2" "$A/tree-v2";do (cd "$project";sha256sum --quiet -c SOURCE.sha256);done
san=OFF
if [[ $mode == sanitized ]];then
    san=ON
    export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
fi
cmake -S "$S" -B "$W" -DD6_ADAPTER_ROOT="$A" -DCMAKE_BUILD_TYPE=Release -DD6O_SANITIZE="$san" -DCMAKE_INSTALL_PREFIX="$W/install" >"$R/configure.log" 2>&1
cp "$W/compile_commands.json" "$W/history/history.patch" "$R/"
rc=0
if [[ $mode == sanitized ]];then
    cmake --build "$W" --parallel 8 --target history_example guards history_domain certificate app_WalkingProbe >"$R/build.log" 2>&1
    ctest --test-dir "$W" -j2 --output-on-failure -R '^(HistoryUserScene|HistoryGuards|HistoryReductionDiagnostics|HistoryCertificate|app_walking)$' --output-junit "$R/results.xml" >"$R/ctest.log" 2>&1 || rc=$?
else
    cmake --build "$W" --parallel 10 >"$R/build.log" 2>&1
    ctest --test-dir "$W" -j4 --output-on-failure --output-junit "$R/results.xml" >"$R/ctest.log" 2>&1 || rc=$?
fi
cp -r "$W/evidence" "$R/"
nm -D --defined-only "$W/libD6History.so" >"$R/exports.log"
readelf -d "$W/libD6History.so" >"$R/links.log"
if [[ $mode == normal ]];then
    cmake --install "$W" >"$R/install.log" 2>&1
    (cd "$W/install";find . -type f -print0|sort -z|xargs -0 sha256sum) >"$R/install.sha256"
    "$W/install/bin/history_example" "$W/install/lib/libD6Prep.so.1.0.0" "$R/install.csv" >"$R/installed.log"
    cmp "$R/install.csv" "$R/evidence/user.csv"
    echo "$rc" > "$R/ctest.exit"
    mkdir "$R/benchmark"
    "$W/suites/newton/NewtonBenchmark" --output-directory "$R/benchmark" >"$R/benchmark.log" 2>&1
    grep -q '^failures=0' "$R/benchmark.log"
    old="$A/build/d6-external-v2-step17-20261219-0226/r05"
    for p in float double;do
        "$old/tree_endurance_$p" "$old/mapping/base/libD6Build.so.2.0.0" "$R/routes_$p.csv" >"$R/routes_$p.log"
        cmp "$R/routes_$p.csv" "$A/results/d6-external-v2-step17-20261219-0226/r05/tree_endurance_$p.csv"
    done
fi
echo "CTest result $rc"
exit "$rc"
