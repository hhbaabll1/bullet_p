#!/usr/bin/env bash
# One protocol, separate compatibility, opt-in and installed results.
set -euo pipefail
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH CPATH CPLUS_INCLUDE_PATH CMAKE_PREFIX_PATH
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
tag="d6-spatial-replay-$(date +%Y%m%d-%H%M%S)-$$"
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
V="$A/integration-precision-v2"
J="$A/row-precision-v2"
prior="$A/results/d6-fp64-step09-20261220-01"
pin(){
  bash "$A/delivery-v2/tools/check.sh" "$1" || return $?
  cmp "$1.git" "$prior/after.git" || return $?
  for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2;do
    (cd "$A/$t" && sha256sum -c --quiet SOURCE.sha256) || return $?
  done
  (cd "$prior" && sha256sum -c --quiet bundle.sha256)
}
run before pin before
run normal bash "$S/test.sh" "$R/final" "$W/final" normal
run checked bash "$S/test.sh" "$R/checked" "$W/checked" sanitized
run compat bash "$A/precision-v2/validate.sh" "$R" "$W"
run phases python3 -B "$V/experiments.py" "$W" "$R" phases
for profile in default relative64 grid32;do run "$profile" python3 -B "$S/grid10.py" "$W" "$R" "$profile";done
run workercheck python3 -B "$V/compare9.py" "$W" "$R"
run routes python3 -B "$V/routes9.py" "$W" "$R"
run relative_routes python3 -B "$S/routes10.py" "$W" "$R"
run loads python3 -B "$V/loads9.py" "$W" "$R"
run evolution python3 -B "$V/evolution9.py" "$W" "$R"
run large python3 -B "$S/large10.py" "$W" "$R"
run reference python3 -B "$S/tests10.py" "$W" "$R" reference
run sanity python3 -B "$S/sanity10.py" "$W" "$R"
run xyz python3 -B "$J/xyz.py" "$W" "$R"
run dist python3 -B "$S/package10.py" "$W" "$R"
run after pin after
python3 -B "$S/audit10.py" "$W" "$R"
# Keep the broad historical verdict explicit. No implicit FP32 requirement on the FP64 geometry mode.
if [[ "${1:-}" == "--all-original" ]];then
  python3 -B -c 'import json,sys;sys.exit(int(not json.load(open("gate.json"))["all_original_tolerances"]))'
fi
