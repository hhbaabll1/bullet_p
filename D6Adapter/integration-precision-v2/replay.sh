#!/usr/bin/env bash
# One protocol, separate compatibility, opt-in and installed results.
set -euo pipefail
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH CPATH CPLUS_INCLUDE_PATH CMAKE_PREFIX_PATH
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
tag="d6-integration-replay-$(date +%Y%m%d-%H%M%S)-$$"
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
J=$A/row-precision-v2
run phases python3 -B "$S/experiments.py" "$W" "$R" phases
run gridvalid python3 -B "$S/grid.py" "$W" "$R"
run workercheck python3 -B "$S/compare9.py" "$W" "$R"
run routes python3 -B "$S/routes9.py" "$W" "$R"
run loads python3 -B "$S/loads9.py" "$W" "$R"
run evolution python3 -B "$S/evolution9.py" "$W" "$R"
run xyz python3 -B "$J/xyz.py" "$W" "$R"
run dist python3 -B "$S/package9.py" "$W" "$R"
run after bash "$A/delivery-v2/tools/check.sh" after
python3 -B "$S/audit9.py" "$W" "$R"
# Distinguish completed measurements from the strict full-trajectory verdict.
python3 -B -c 'import json,sys;sys.exit(int(not json.load(open("gate.json"))["all_original_tolerances"]))'
