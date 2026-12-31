#!/usr/bin/env bash
# One protocol, separate compatibility, opt-in and installed results.
set -euo pipefail
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH CPATH CPLUS_INCLUDE_PATH CMAKE_PREFIX_PATH
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
tag="d6-response-replay-$(date +%Y%m%d-%H%M%S)-$$"
W="$A/build/$tag"
R="$A/results/$tag"
(cd "$S";sha256sum -c --quiet SOURCE.sha256)
mkdir "$R" "$W"
cd "$R"
echo "$R"
run(){
  local key=$1 rc=0
  shift
  "$@" >"$key.log" 2>&1 || rc=$?
  echo "$rc" >"$key.rc"
  if [ "$rc" != 0 ];then tail -30 "$key.log";exit "$rc";fi
}
run before bash "$A/delivery-v2/tools/check.sh" before
run final bash "$S/test.sh" "$R/final" "$W/final" normal
run checked bash "$S/test.sh" "$R/checked" "$W/checked" sanitized
run compat bash "$A/precision-v2/validate.sh" "$R" "$W"
run phase python3 -B "$S/native.py" "$W" "$R"
grid=0
python3 -B "$S/fp5matrix.py" "$W/final/install" "$R/native_matrix" >nativegrid.log 2>&1 || grid=$?
echo "$grid" >native_matrix.rc
test "$grid" -le 1 && test -s native_matrix/summary.json || exit 2
run sdk python3 -B "$S/package5.py" "$W" "$R"
run after bash "$A/delivery-v2/tools/check.sh" after
python3 -B "$S/audit5.py" "$W" "$R"
# Keep a red status when the original strict gates remain red.
test "$(cat native/numeric.rc)" = 0 && test "$grid" = 0
