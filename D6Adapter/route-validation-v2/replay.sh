#!/usr/bin/env bash
# Run on 4090 using the frozen Step 10 dependencies. Always create new roots.
set -euo pipefail
umask 077
ulimit -c 0
unset LD_PRELOAD LD_LIBRARY_PATH
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
L=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
B=$A/spatial-precision-v2
N=$A/precision-v2
H9=$A/integration-precision-v2
R10=$A/results/d6-fp64-step10-20261220-01
Z=$A/build/d6-fp64-step10-20261220-01/final
key=d6-fp64-step11-$(date -u +%Y%m%d-%H%M%S)-$$
R=$A/results/$key
W=$A/build/$key
export R W A B L Z N H9 R10
(cd "$L";sha256sum --quiet -c SOURCE.sha256)
mkdir "$W" "$R"
cd "$R"
echo "$R"
run() {
  local job=$1
  echo "$job"
  (set -eu;trap 'echo $? > "$R/$job.rc"' EXIT;"job_$job") > "$job.log" 2>&1
}
job_before() {
  bash "$A/delivery-v2/tools/check.sh" before;
  cmp before.git "$R10/after.git";
  for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2;
  do (cd "$A/$t";
  sha256sum -c --quiet SOURCE.sha256);
  done;
   (cd "$R10";
  sha256sum -c --quiet bundle.sha256);
   (cd "$Z/install";
  sha256sum -c --quiet "$R10/final/install.sha256");
  sha256sum "$R10/D6Adapter-Spatial-Linux-x86_64.tar.gz"
}
run before

job_normal() {
  bash "$B/test.sh" "$R/final" "$W/final" normal
}
run normal

job_checked() {
  bash "$B/test.sh" "$R/checked" "$W/checked" sanitized
}
run checked

job_sdk() {
  mkdir "$W/original";
  tar xzf "$R10/D6Adapter-Spatial-Linux-x86_64.tar.gz" -C "$W/original";
  bash "$W/original/sdk/verify.sh" "$W/installed";
  mkdir sdk;
  cp "$W/installed/"*.{xml,tests.log,configure.log,build.log} sdk/
}
run sdk

job_numeric() {
  rc=0;
   bash "$A/acceptance-v2/numeric/run.sh" "$R/numeric" "$W/numeric" "$W/final" || rc=$?;
  echo $rc > original_numeric.status;
  test $rc = 1;
  cmp "$R/numeric/comparisons.csv" "$R10/numeric/comparisons.csv"
}
run numeric

job_legacy() {
  python3 -B "$N/matrix41.py" "$W/final/install" "$R/matrix"
}
run legacy

job_workers() {
  python3 -B "$H9/compare9.py" "$W" "$R"
}
run workers

job_phases() {
  cp "$R10/baseline.sha256" .;
  sha256sum --quiet -c baseline.sha256;
  python3 -B "$H9/experiments.py" "$W" "$R" phases;
  for p in native source32 mixed64 host64;
  do for f in summary.json double.csv double.phase.csv;
  do cmp "$p/$f" "$R10/$p/$f";
  done;
  done
}
run phases

job_fixtures() {
  python3 -B "$L/fixtures11.py" "$W" "$R"
}
run fixtures

job_boundary() {
  python3 -B "$A/acceptance-v2/boundary/probe.py" "$R" "$W/final"
}
run boundary

job_four() {
  bash "$L/four.sh" "$W" "$R" four "$W/final/install"
}
run four

job_four_checked() {
  python3 -B "$L/asan11.py" "$W" "$R"
}
run four_checked

job_four_tree() {
  bash "$L/four.sh" "$W" "$R" four_tree "$W/original/sdk/tree/install"
}
run four_tree

job_four_public2() {
  bash "$L/four.sh" "$W" "$R" four_public2 "$W/original/sdk/public2/install"
}
run four_public2

job_controls() {
  python3 -B "$L/controls11.py" "$W" "$R"
}
run controls

job_analysis() {
  python3 -B "$L/analyze11.py" "$R"
}
run analysis

job_after() {
  bash "$A/delivery-v2/tools/check.sh" after;
  cmp after.git "$R10/after.git";
  for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2;
  do (cd "$A/$t";
  sha256sum -c --quiet SOURCE.sha256);
  done;
   (cd "$R10";
  sha256sum -c --quiet bundle.sha256);
   (cd "$Z/install";
  sha256sum -c --quiet "$R10/final/install.sha256");
  sha256sum "$R10/D6Adapter-Spatial-Linux-x86_64.tar.gz";
  cmp before.git after.git
}
run after

python3 -B "$L/audit11.py" "$R"
