#!/usr/bin/env bash
set -euo pipefail
source "$S/wine.sh"
export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$W/pe-launchers"
for f in FullHd1910Runtime MicroDuckWalkingCandidate;do
  launcher="$W/pe-launchers/$f"
  cat >"$launcher" <<'PY'
#!/usr/bin/env python3
import os,sys
from pathlib import Path
prog=Path(os.environ['W'])/'win64/bin'/(Path(sys.argv[0]).name+'.exe')
wine=os.environ['WINELOADER']
os.execv(wine,[wine,str(prog),*[('Z:'+a.replace('/','\\')) if a.startswith('/') else a for a in sys.argv[1:]]])
PY
  chmod 700 "$launcher"
done
  target="$R/win-rollout";dir="$W/pe-launchers";p=win64-wine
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
