#!/usr/bin/env bash
# Use the frozen 4090 dependencies. Never build in either upstream tree.
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_LIBRARY_PATH LD_PRELOAD
ulimit -c 0
export Z=$(cd "$(dirname "$0")";pwd -P)
export A=$(dirname "$Z")
cd "$A"
export L="$A/build/d6-recovery-step18-20261221-01"
export Q="$A/build/d6-fp64-step13-20261221-01"
export B="$A/../bullet_p"
tag=$(mktemp -d "$A/build/d6-host-cost-step21-replay.XXXXXXXX")
export J=$tag/current O="$A/results/$(basename "$tag")/current"
mkdir -p "$J/tmp" "$O"
export TMPDIR="$J/tmp"
echo "Outputs $O"
cp -a "$L/deps" "$J/deps"
sha256sum performance-v2/routes/{build.sh,run.py,fixture.cpp} "$L/release/"*.cpp "$Q/final"/overlay/src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp >"$O/inputs.sha256"
(cd "$L/release/install";find . -type f -print0|LC_ALL=C sort -z|xargs -0 sha256sum) >"$O/baseline.sha256"
cmp "$Z/fixture.cpp" performance-v2/routes/fixture.cpp
cmp "$Z/run.py" performance-v2/routes/run.py
bash verify-current.sh --quick >"$O/before.log" 2>&1
bash "$Z/transition.sh" old >"$O/test-old.log" 2>&1
bash "$Z/build-routes.sh" "$J/baseline" "$L/release" "$L/release"
taskset -c 2 python3 -B "$Z/run.py" "$O/baseline" "$J/baseline" >"$O/baseline.log" 2>&1
python3 -B "$Z/build.py" release >"$O/compile.log" 2>&1
bash "$Z/build-routes.sh" "$J/official" "$J/release" "$L/release"
taskset -c 2 python3 -B "$Z/run.py" "$O/smoke" "$J/official" --smoke >"$O/smoke.log" 2>&1
for trial in official confirm;do
    taskset -c 2 python3 -B "$Z/run.py" "$O/$trial" "$J/official" >"$O/$trial.log" 2>&1
    tail -1 "$O/$trial.log"
done
python3 -B "$Z/pgs.py" >"$O/pgs.log" 2>&1
bash "$Z/functional.sh"
(cd "$L/release/install";sha256sum --quiet -c "$O/baseline.sha256")
sha256sum --quiet -c "$O/inputs.sha256"
bash verify-current.sh --quick >"$O/after.log" 2>&1
python3 -B "$Z/gate.py" "$O" --emit
(cd "$O";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$Z/gate.py" "$O"
