#!/usr/bin/env bash
# Reproduce against the immutable builds on the 4090. Use package replay for standalone Linux.
set -euo pipefail
umask 077
export S=$(cd "$(dirname "$0")" && pwd -P)
export A=$(dirname "$S")
cd "$A"
base=d6-applications-step20-20261222-01
old="$A/build/$base"
export H="$A/results/$base/accepted"
export D="$A/../D6/bullet/PhysX D6"
export T19="$A/build/d6-history-step19-20261222-01"
export R=$(mktemp -d "$A/results/d6-applications-step20-recheck.XXXXXXXX")
export W="$A/build/$(basename "$R")"
echo "results $R"
mkdir "$W"
for sub in tools win64 py data rollout;do
  test -d "$old/$sub"
  ln -s "$old/$sub" "$W/$sub"
done
cp -r "$H"/{inputs,portable,bench,registry191.csv} "$R/"
export PYTHONPATH="$W/py" PYTHONDONTWRITEBYTECODE=1
bash "$S/wine-init.sh"
bash "$S/apps.sh" >"$R/run.log" 2>&1
bash "$S/closed.sh" >"$R/closed.log" 2>&1
bash "$S/windows-policy.sh" >"$R/win-rollout.log" 2>&1
python3 -B "$S/recheck.py"
if [[ ${1:-} == --sdk ]];then
  bash "$S/sdk.sh" release checked
  python3 -B "$S/recheck.py" --sdk
fi
