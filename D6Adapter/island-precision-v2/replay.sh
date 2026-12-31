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
export BASE=$W1/accepted
for d in "$S" "$G" "$S1" "$Z22";do (cd "$d";sha256sum --quiet -c SOURCE.sha256);done
for d in "$R1" "$R22";do (cd "$d";sha256sum --quiet -c SHA256SUMS);done
for kind in release san;do
 test -d "$BASE/$kind/v1/src"
 test -d "$BASE/$kind/v2/src"
 test -f "$BASE/$kind/install/lib/libD6BuildHost_double.a"
 test -s "$R1/accepted/build-$kind/host.cpp.cmd"
done
test -d "$J/deps"
test -s "$L/release/host.cpp"
test -f "$A/build/d6-external-v2-step20-20261219-0346/release/pressure/bin/new/matrix_direct"
if [[ "${1:-}" == --check ]];then echo "Inputs OK";exit 0;fi
tag=d6-island-step22-2-$(date -u +%Y%m%dT%H%M%S)-$$
export W=$A/build/$tag R=$A/results/$tag
mkdir "$W" "$R" "$W/tmp" "$W/accepted" "$R/accepted" "$W/accepted/tmp" "$R/accepted/raw"
export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
echo "$W" "$R"
bash verify-current.sh --quick >"$R/before.log" 2>&1
(
 export W=$W/accepted R=$R/accepted
 export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
 python3 -B "$S/build.py" release >"$R/build-ok.log" 2>&1
 D6_SAVE="$R/raw" python3 -B "$S/grid.py" island32 >"$R/island.log" 2>&1
 python3 -B "$S/large.py" >"$R/extended.log" 2>&1
 python3 -B "$S/orientation.py" >"$R/rotation.log" 2>&1
 python3 -B "$S/long.py" >"$R/long.log" 2>&1
)
bash "$S/legacy.sh" >"$R/legacy.log" 2>&1
bash "$S/regress.sh" >"$R/retest.log" 2>&1
bash "$S/example.sh"
bash "$S/package.sh" >"$R/package.log" 2>&1
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
