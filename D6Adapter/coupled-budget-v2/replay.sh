#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
export PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD PYTHONPATH
export S=$(cd "$(dirname "$0")";pwd -P)
cd "$S/.."
export A=$PWD
export Z22=$A/gap-audit-v2 Z=$A/gap-audit-v2
export Q=$A/build/d6-fp64-step13-20261221-01 P=$A/results/d6-fp64-step13-20261221-01
export T=$Q/final C=$Q/final/mapping/base/overlay
export L=$A/build/d6-recovery-step18-20261221-01
export J=$A/build/d6-host-cost-step21-pgs-20261222-01/final OLD=$A/results/d6-host-cost-step21-pgs-20261222-01/final
export R22=$A/results/d6-gap-audit-step22-20261222-01
export N=$R22/precision3
export S1=$A/rhs-precision-v2 G=$A/spatial-precision-v2
export W1=$A/build/d6-rhs-step22-1-20261222-01 R1=$A/results/d6-rhs-step22-1-20261222-01
export S2=$A/island-precision-v2
export BASE=$A/build/d6-island-step22-2-20261222-01/accepted
export R2=$A/results/d6-island-step22-2-20261222-01
for d in "$S" "$S2" "$S1" "$Z22";do (cd "$d";sha256sum --quiet -c SOURCE.sha256);done
for d in "$R2" "$R22";do (cd "$d";sha256sum --quiet -c SHA256SUMS);done
for kind in release san;do
 test -s "$J/$kind/btPhysXTgsDynamicsWorld.cpp"
 for width in float double;do
    test -s "$BASE/$kind/install/host/lib/$width/libBulletDynamics.a"
    test -s "$OLD/build-$kind/$width-btPhysXTgsDynamicsWorld.cpp.o.cmd"
 done
done
test -d "$J/deps"
test -d "$L/release/tests"
test -s "$P/four/frames.csv"
test -s "$R22/loaded/budget/mixed.csv"
if [[ "${1:-}" == --check ]];then echo "Inputs OK";exit 0;fi
tag=d6-coupled-step22-3-$(date -u +%Y%m%dT%H%M%S)-$$
export W=$A/build/$tag R=$A/results/$tag
mkdir "$W" "$R" "$W/final" "$R/final" "$W/final/tmp"
export W=$W/final R=$R/final
export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
echo "$R"
bash verify-current.sh --quick >"$R/../before.log" 2>&1
for kind in release san;do
    python3 "$S/build.py" "$kind" >"$R/build-$kind.log" 2>&1
    python3 "$S/fixture.py" "$kind" >"$R/fixture-$kind.log" 2>&1
    python3 "$S/gate.py" "$kind"
done
for f in off.csv on.csv stress.csv summary.json;do cmp "$R/budget-release/$f" "$R/budget-san/$f";done
bash "$S/regress.sh" >"$R/regress.log" 2>&1
bash "$S/companions.sh" >"$R/companions.log" 2>&1
bash "$S/package.sh" >"$R/package.log" 2>&1
python3 "$S/cost.py"
bash verify-current.sh --quick >"$R/../after.log" 2>&1
(cd "$R/..";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS;sha256sum --quiet -c SHA256SUMS)
echo "22.3 PASS $R"
