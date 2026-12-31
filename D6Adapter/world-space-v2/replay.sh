#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
export PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD PYTHONPATH
export S=$(cd "$(dirname "$0")";pwd -P)
cd "$S/.."
export A=$PWD
export F4=$A/route-validation-v2 Z22=$A/gap-audit-v2 S3=$A/coupled-budget-v2
export R22=$A/results/d6-gap-audit-step22-20261222-01
export J=$A/build/d6-host-cost-step21-pgs-20261222-01/final
export BASE=$A/build/d6-coupled-step22-3-20261223-01/final
export R3=$A/results/d6-coupled-step22-3-20261223-01/final
for d in "$S" "$S3" "$F4" "$Z22";do (cd "$d";sha256sum --quiet -c SOURCE.sha256);done
for d in "$R3/.." "$R22";do (cd "$d";sha256sum --quiet -c SHA256SUMS);done
for k in release san;do
  for p in float double;do
    test -s "$BASE/$k/install/host/lib/$p/libBulletDynamics.a"
    test -s "$BASE/$k/install/lib/libD6BuildHost_$p.a"
  done
done
test -d "$J/deps"
test -d "$BASE/deps"
if [[ "${1:-}" == --check ]];then echo 'Inputs OK';exit 0;fi
tag=d6-space-step22-4-$(date -u +%Y%m%dT%H%M%S)-$$
export W=$A/build/$tag R=$A/results/$tag
mkdir "$W" "$R" "$W/tmp"
export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
echo "$R"
bash verify-current.sh --quick >"$R/before.log" 2>&1
bash "$S/setup.sh"
python3 "$S/generate.py"
for k in four four_tree four_checked;do bash "$S/run.sh" "$k";done
python3 "$S/combined.py" >"$R/combined.log" 2>&1
bash "$S/motion.sh" >"$R/motion.log" 2>&1
bash "$S/package.sh" >"$R/package.log" 2>&1
python3 "$S/audit.py"
bash verify-current.sh --quick >"$R/after.log" 2>&1
for k in release san;do (cd "$W/$k/install";sha256sum --quiet -c "$R/$k-base.sha256");done
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS;sha256sum --quiet -c SHA256SUMS)
echo "22.4 PASS $R"
