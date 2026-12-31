#!/bin/bash
set -euo pipefail
source "$Z/paths.sh"
cd "$A"
case "${1?}" in
edge)
  mkdir -p "$R/cross2" "$W/cross2"
  cd "$W/cross2"
  W=$W/cross2 R=$R/cross2 bash "$Z/edge/run.sh"
  for p in d6 linux_all; do
   testexe="$A/build/step01-20261215-122702-3tByYx/$p/bridge/TestPhysXPGSStepRollback"
   sha256sum "$testexe" >> "$R/cross2/rollback.sha256"
   "$testexe" >"$R/cross2/$p.log" 2>&1
   tail -2 "$R/cross2/$p.log"
  done;;
relink)
  python3 -B "$Z/relink.py" "$Q/final" "$J/release" "$W/relink" "$R/relink";;
numeric)
  mkdir -p "$W/final"
  if ! test -e "$W/deps";then ln -s "$J/deps" "$W/deps";fi
  if ! test -e "$W/final/install";then ln -s "$I" "$W/final/install";fi
  mkdir -p "$W/final/mapping/base"
  cp "$Q/final/mapping/base/libD6Build.so.2.0.0" "$W/final/mapping/base/"
  mkdir -p "$R/precision3" "$W/precision3"
  export R="$R/precision3" W="$W/precision3"
  if [ ! -e "$W/final" ];then ln -s "$W/../final" "$W/final";fi
  ln -s "$J/deps" "$W/deps"
  ret=0;bash acceptance-v2/numeric/run.sh "$R/numeric" "$W/numeric" "$W/final" >"$R/numeric.log" 2>&1 || ret=$?
  echo "$ret" >"$R/numeric.rc"
  test "$ret" -eq 1
  cp "$P/baseline.sha256" "$R/baseline.sha256"
  (cd "$R";sha256sum --quiet -c baseline.sha256)
  python3 -B integration-precision-v2/experiments.py "$W" "$R" phases >"$R/phases.log" 2>&1
  for n in native source32 mixed64 host64;do for f in double.csv double.phase.csv summary.json;do cmp "$R/$n/$f" "$P/$n/$f"; done;done
  echo 'PHASE MATCH';;
grids)
  export R="$R/precision3" W="$W/precision3"
  for n in default relative64 grid32;do python3 -B spatial-precision-v2/grid10.py "$W" "$R" "$n" >"$R/grid-$n.log" 2>&1;done
  echo 'GRIDS DONE';;
esac
