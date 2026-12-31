#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for p in scalar simd;do
  dir="$T19/$p/install/libexec/d6-history-apps"
  target="$R/closed20/$p"
  mkdir -p "$target"
  for b in bullet d6;do
    prof=reference
    if [[ $b = bullet ]];then prof=mjcf-dantzig;fi
    for mode in fixed pgs "$prof";do
      out="$target/$b-$mode"
      args=(--backend "$b" --model-dir "$R/portable/model" --robot "$W/data/robot" --output "$out")
      if [[ $mode == fixed ]];then args+=(fixed --runtime "$dir/FullHd1910Runtime" --ticks 30)
      else args+=(walk --runtime "$dir/MicroDuckWalkingCandidate" --ticks 50 --foot-data "$R/bench/contact" --armature "$R/portable/armature.csv" --profile "$mode");fi
      rc=0
      timeout 120 python3 -B "$W/rollout/policy_probe.py" "${args[@]}" > "$out.log" 2>&1 || rc=$?
      echo "$p $b $mode rc=$rc";tail -c 155 "$out.log"
      if [[ $rc != 0 ]];then tail -c 190 "$out/stderr.log" || true;fi
    done
  done
done
