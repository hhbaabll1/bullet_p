#!/usr/bin/env bash
# Rebuild on the frozen 4090 workspace, always in a NEW pair of directories.
set -euo pipefail
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
export PATH="$HOME/.local/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0
unset LD_PRELOAD LD_LIBRARY_PATH CMAKE_PREFIX_PATH CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH LIBRARY_PATH PYTHONOPTIMIZE
tag=d6-step21-replay-$(date +%Y%m%d-%H%M%S)-$$
R=$A/results/$tag
W=$A/build/$tag
U="$W/pack1 new location"
mkdir "$R" "$W"
echo "$R"
cd "$R"
run(){
  local key=$1 rc=0
  shift
  "$@" >"$R/$key.log" 2>&1 || rc=$?
  echo "$rc" >"$R/$key.rc"
  echo "$key $rc"
  return "$rc"
}
package(){
  python3 -B "$S/tools/package.py" "$W" "$R/pack1" || return 1
  ln pack1/D6Adapter-Linux-x86_64.tar.gz . || return 1
  mkdir "$U" || return 1
  tar -xzf D6Adapter-Linux-x86_64.tar.gz -C "$U" || return 1
  bash "$U/sdk/verify.sh" "$U/clients"
}
run before bash "$S/tools/check.sh" before
run rebuild bash "$S/tools/rebuild.sh" "$R" "$W"
run after bash "$S/tools/check.sh" after
run examples python3 -B "$S/tools/upstream.py" "$R/examples" "$W/examples"
run pack1 package
run shipped bash "$S/tools/shipped.sh" "$U" "$R/shipped"
run history bash "$S/tools/history.sh" "$W" "$R/history"
run origins python3 -B "$S/tools/origins.py" "$W" "$U" "$W/origins" "$R/origins"
run baseline python3 -B "$S/tools/off.py" "$W" "$U" "$R/baseline"
run final bash "$S/tools/check.sh" final
rc=0
run review python3 -B "$S/tools/gate.py" "$R" "$R/review" || rc=$?
if [[ $rc == 3 || $rc == 0 ]];then
  python3 -B "$S/tools/bundle.py" "$R"
fi
exit "$rc"
