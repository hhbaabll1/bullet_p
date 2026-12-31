#!/usr/bin/env bash
set -euo pipefail
umask 077
export PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0
unset LD_LIBRARY_PATH LD_PRELOAD
ulimit -c 0
R=$1 W=$2
A=/home/ai/wangky/physics/D6Adapter
S=$(cd "$(dirname "$0")";pwd -P)
mkdir "$R" "$W"
R=$(realpath "$R")
W=$(realpath "$W")
exec 4>"$R/commands.log"
BASH_XTRACEFD=4
set -x
(cd "$A/history-v2";sha256sum --quiet -c SOURCE.sha256)
cmake -S "$S" -B "$W" -DCMAKE_BUILD_TYPE=Release -DLOCAL_CHECKED="${LOCAL_CHECKED:-}" -DD6_ADAPTER_ROOT="$A" >"$R/configure.log" 2>&1
cp "$W"/{CMakeCache.txt,compile_commands.json} "$R/"
ctest --test-dir "$W" -L '^hist-sdk$' --show-only=json-v1 > "$R/registry.json"
cmake --build "$W" --target sdk145 --parallel "${SDK_JOBS:-8}" -- -k >"$R/build.log" 2>&1 || {
    code=$?
    echo "$code" >"$R/build.exit"
    exit "$code"
}
echo 0 >"$R/build.exit"
ctest --test-dir "$W" -L '^hist-sdk$' --show-only=json-v1 > "$R/commands.json"
rc=0
ctest --test-dir "$W" -L '^hist-sdk$' -j4 --output-junit "$R/results.xml" --output-on-failure >"$R/ctest.log" 2>&1 || rc=$?
echo "$rc" >"$R/ctest.exit"
cp -r "$W/evidence/suites" "$R/raw"
sha256sum --quiet -c "$R/raw/source.sha256"
rc2=0
ctest --test-dir "$W" -L '^sdk-shared$' -j3 --output-junit "$R/shared.xml" --no-tests=error --output-on-failure >"$R/shared.log" 2>&1 || rc2=$?
echo "$rc2" >"$R/shared.exit"
if [[ $rc == 0 ]];then exit "$rc2";fi
exit "$rc"
