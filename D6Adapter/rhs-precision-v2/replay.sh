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
ref=$A/results/d6-fp64-audit-01-03-20261219-1319/trace/source.ops.csv
test -s "$ref"
test -s "$L/release/host.cpp"
test -d "$J/deps"
test -d "$N"
(cd "$S";sha256sum --quiet -c SOURCE.sha256)
(cd "$Z22";sha256sum --quiet -c SOURCE.sha256)
(cd "$R22";sha256sum --quiet -c SHA256SUMS)
if [[ "${1:-}" == --check ]];then echo "Inputs OK";exit 0;fi
tag=d6-rhs-step22-1-$(date -u +%Y%m%dT%H%M%S)-$$
export W=$A/build/$tag R=$A/results/$tag
mkdir "$W" "$R" "$W/tmp" "$W/accepted" "$R/accepted" "$W/accepted/tmp"
export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
echo "$W" "$R"
cp "$ref" "$R/reference.ops.csv"
bash verify-current.sh --quick >"$R/before.log" 2>&1
(
 export W=$W/accepted R=$R/accepted
 for k in release san;do
   S="$S/angular" python3 -B "$S/angular/build.py" "$k" >"$R/$k.log" 2>&1
   bash "$S/tests.sh" "$k" "tests-$k" free peer paired >"$R/tests-$k.log" 2>&1
   bash "$S/tests.sh" "$k" "tests-$k" spin >"$R/spin-$k.log" 2>&1
 done
 python3 -B "$S/bench.py" suite full >"$R/suite.log" 2>&1
 python3 -B "$Z22/relink.py" "$T" "$W/release" "$W/relink" "$R/relink" >"$R/relink.log" 2>&1
 J=$W I=$W/release/install bash "$Z22/host.sh" params cache four release san >"$R/regression.log" 2>&1
)
bash "$S/package.sh" >"$R/package.log" 2>&1
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
python3 -B "$S/rational.py" "$R" --verify "$S/rational.csv"
python3 -B "$S/negative.py" "$R"
