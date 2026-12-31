#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH="$W/py" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
# Same controller, original candidate. Stop at the first guard, never reset or stitch traces.
failure=0
for p in scalar simd win64;do
  if [[ $p == win64 ]];then
    source "$S/wine.sh"
    dir="$W/pe-launchers"
    "$WINESERVER" -p120 </dev/null >"$W/long-wine.log" 2>&1 || true
  else dir="$T19/$p/install/libexec/d6-history-apps";fi
  for b in bullet d6;do
    mode=reference
    if [[ $b == bullet ]];then mode=mjcf-dantzig;fi
    out="$R/long/$p/$b-$mode"
    mkdir -p "$(dirname "$out")"
    test ! -e "$out"
    rc=0
    timeout 180 python3 -B "$W/rollout/policy_probe.py" walk --backend "$b" --model-dir "$R/portable/model" --robot "$W/data/robot" --output "$out" --runtime "$dir/MicroDuckWalkingCandidate" --ticks 750 --foot-data "$R/bench/contact" --armature "$R/portable/armature.csv" --profile "$mode" >"$out.log" 2>&1 || rc=$?
    echo "$p $mode rc=$rc"
    tail -c 240 "$out.log"
    if [[ $rc != 0 && $rc != 2 ]];then failure=1;fi
  done
done
exit "$failure"
