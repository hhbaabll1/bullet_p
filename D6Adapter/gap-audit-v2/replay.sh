#!/usr/bin/env bash
# Linux only. Preserve the immutable evidence and always allocate fresh destinations.
set -euo pipefail
umask 077
ulimit -c 0
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONPATH
export Z=$(cd "$(dirname "$0")"; pwd -P)
cd "$Z/.."
export A=$PWD S=$Z
export J=$A/build/d6-host-cost-step21-pgs-20261222-01/final OLD=$A/results/d6-host-cost-step21-pgs-20261222-01/final V21=$A/build/d6-host-cost-step21-20261222-01/final R21=$A/results/d6-host-cost-step21-20261222-01/final
export I=$J/release/install O=$OLD
export F=$A/results/d6-external-v2-step21-20261219-0428 APP=$A/results/d6-applications-step20-20261222-01 
export APP=$APP/accepted

export T19=$A/build/d6-history-step19-20261222-01 R19=$A/results/d6-history-step19-20261222-01 L=$A/build/d6-recovery-step18-20261221-01 K=$A/build/d6-cache-step17-20261221-01 V=$A/build/d6-contact-step16-20261221-01 M=$A/build/d6-motion-step15-20261221-01 B=$A/../bullet_p Q=$A/build/d6-fp64-step13-20261221-01 P=$A/results/d6-fp64-step13-20261221-01 D="$A/../D6/bullet/PhysX D6" H=$A/results/d6-external-v2-step19-20261219-0319 U=$A/build/d6-param-step14-20261221-01/qualification/normal/install
if [[ -f "$Z/SOURCE.sha256" ]]; then (cd "$Z";sha256sum --quiet -c SOURCE.sha256);fi
for f in "$J"/{release,san}/install/lib/libD6Build.so.2 "$Q/final/CTestTestfile.cmake" "$L"/{scalar,simd}/oc_paired "$A"/build/step01-20261215-122702-3tByYx/{d6,linux_all}/bridge/CMakeFiles/PhysXPrepBridge.dir/flags.make "$P/review/acceptance.csv" "$APP/Applications20-linux-x86_64.tar.gz" "$R19/D6History19-linux-x86_64.tar.gz" "$OLD/residual.csv";do
 test -s "$f" || { echo "Missing $f"; exit 1; }
done
if [[ ${1:-} == --check ]];then echo 'Step 22 inputs available'; exit 0; fi
tag=d6-gap-audit-step22-$(date -u +%Y%m%dT%H%M%S)-$$
export W=$A/build/$tag R=$A/results/$tag
mkdir "$W" "$R" "$W/tmp"
echo "build $W results $R"
source "$Z/paths.sh"
bash verify-current.sh --quick >"$R/before.log" 2>&1
bash "$Z/prior.sh" >"$R/verified.log" 2>&1
bash "$Z/host.sh" >"$R/host.log" 2>&1
bash "$Z/routes.sh" >"$R/routes.log" 2>&1
for t in relink numeric grids edge;do
 bash "$Z/core.sh" "$t" >"$R/core-$t.log" 2>&1
done
for t in rows mixed loads;do
 W=$W/cross2 R=$R/cross2 bash "$Z/edge/$t.sh" >"$R/cross2-$t.log" 2>&1
done
for t in run run_extra;do
 W=$W/worker22 R=$R/worker22 bash "$Z/orig/$t.sh" >"$R/worker22-$t.log" 2>&1
done
python3 -B "$Z/ipc.py" >"$R/ipc2.log" 2>&1
bash "$Z/domain.sh" >"$R/domain.log" 2>&1
bash "$Z/budget/run.sh" >"$R/budget.log" 2>&1
W=$W/loaded R=$R/loaded bash "$Z/budget/mixed.sh" >"$R/loaded.log" 2>&1
bash "$Z/profile/run.sh" >"$R/profile.log" 2>&1
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$Z/matrix.py" "$R" --emit
(cd "$R"; find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
python3 -B "$Z/matrix.py" "$R"
echo "For strict parity run python3 -B $Z/matrix.py $R --strict"
