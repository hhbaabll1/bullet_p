#!/usr/bin/env bash
set -euo pipefail
umask 077
export PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8 OMP_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH
ulimit -c 0
A=/home/ai/wangky/physics/D6Adapter
S=$(cd "$(dirname "$0")";pwd -P)
R=$1 W=$2
cd "$A/.."
mkdir "$R/evidence" "$R/paths"
for v in confirmed replay;do
  python3 -B "$S/$v.py" >"$W/$v.zip"
  python3 -B -m zipfile -e "$W/$v.zip" "$R/evidence/$v"
  cat "$R/evidence/$v/summary.json"
done
cd bullet_p
for p in float double; do
 B=$A/build/step01-20261215-122702-3tByYx/host-$p
 mkdir "$R/paths/$p"
 for group in base complex;do
   if [[ "$group" == base ]];then args=(three_path_report.py --uniform);else args=(complex_path_report.py);fi
   out="$R/paths/$p/$group"
   rc=0
   python3 -B test/PhysXArticulationState/"${args[@]}" --build "$B" --output "$out" >"$out.log" 2>&1 || rc=$?
   echo "$rc" >"$out.rc"
   echo "$p $group $rc"
   [[ "$rc" == 0 || "$rc" == 3 ]] || exit "$rc"
 done
done
