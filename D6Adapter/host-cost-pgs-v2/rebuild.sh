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
export V21="$A/build/d6-host-cost-step21-20261222-01/final"
export R21="$A/results/d6-host-cost-step21-20261222-01/final"
(cd "$A/host-cost-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$R21";sha256sum --quiet -c SHA256SUMS)
tag=$(mktemp -d "$A/build/d6-host-cost-step21-pgs-replay.XXXXXXXX")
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
python3 -B "$Z/build.py" release >"$O/compile.log" 2>&1
python3 -B "$Z/profile_si.py" >"$O/profile.log" 2>&1
python3 -B "$Z/world_split.py" >"$O/world.log" 2>&1
export TMPDIR="$J/tmp"; unset LD_PRELOAD LD_LIBRARY_PATH; for p in float double;do cmp "$V21/release/$p/btPhysXTgsDynamicsWorld.cpp.o" "$J/release/$p/btPhysXTgsDynamicsWorld.cpp.o";done
bash "$Z/build-routes.sh" "$J/official" "$J/release" "$V21/release"
taskset -c 2 python3 -B "$Z/run.py" "$O/smoke" "$J/official" --smoke >"$O/smoke.log" 2>&1 
python3 -B "$Z/pgs.py" >"$O/pgs.log" 2>&1
grep -E 'D_all|D_install|D_external' "$O/pgs-extra/comparisons.csv"
export TMPDIR="$J/tmp"; unset LD_PRELOAD LD_LIBRARY_PATH;
for trial in baseline official confirm;do
  exe="$J/official"
  if [ "$trial" = baseline ];then exe="$V21/official";fi
  taskset -c 2 python3 -B "$Z/run.py" "$O/$trial" "$exe" >"$O/$trial.log" 2>&1
  tail -1 "$O/$trial.log"
done
taskset -c 2 python3 -B "$J/pgs_long.py" "$O/pgs-recheck" "$J/official" >"$O/pgs-recheck.log" 2>&1
tail -1 "$O/pgs-recheck.log"
python3 -B "$Z/measure.py" "$O" |tail -8
bash "$Z/functional.sh"
bash "$Z/guard.sh" >"$O/guard.log" 2>&1
(cd "$L/release/install";sha256sum --quiet -c "$O/baseline.sha256")
sha256sum --quiet -c "$O/inputs.sha256"
bash verify-current.sh --quick >"$O/after.log" 2>&1
python3 -B "$Z/gate.py" "$O" --emit
(cd "$O";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$Z/gate.py" "$O"
