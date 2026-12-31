#!/usr/bin/env bash
# Sequential replay on the frozen 4090 workspace. No output directory may already exist.
set -euo pipefail
cd /home/ai/wangky/physics
A=$PWD/D6Adapter;
D="$PWD/D6/bullet/PhysX D6";
U=$PWD/bullet_p;
H=$A/phase-precision-v2;
Z=$A/build/d6-fp64-step08-20261220-0002/final;
R8=$A/results/d6-fp64-step08-20261220-0002;
V=$Z/mapping/base/overlay;
Q=$Z/overlay/src/BulletDynamics/ConstraintSolver;
Y=$Q/../Dynamics;
N=$A/precision-v2;
J=$A/row-precision-v2;
E=$A/response-v2;
G=$A/cache-precision-v2;
I=$Z/install/include;
OLD=$A/results/d6-fp64-audit-01-03-20261219-1319;
W=$A/build/d6-fp64-step09-20261220-01;
R=$A/results/d6-fp64-step09-20261220-01;
export A D U H Z R8 V Q Y N J E G I OLD W R;
 export PATH=$HOME/.local/bin:$PATH;
umask 077;
ulimit -c 0;
unset LD_PRELOAD LD_LIBRARY_PATH;
R9=$R;
W9=$W;
H9=$A/integration-precision-v2;
Z=$W9/final;
I=$Z/install/include;
V=$Z/mapping/base/overlay;
Q=$Z/overlay/src/BulletDynamics/ConstraintSolver;
Y=$Q/../Dynamics;
M=$A/build/d6-external-v2-step20-20261219-0346/release/pressure/source;
export R9 W9 H9 M;
W=$A/build/d6-fp64-step10-20261220-01;
R=$A/results/d6-fp64-step10-20261220-01;
B=$A/spatial-precision-v2;
export W R B;
R10=$R;
W10=$W;
Z=$W10/final;
I=$Z/install/include;
V=$Z/mapping/base/overlay;
Q=$Z/overlay/src/BulletDynamics/ConstraintSolver;
Y=$Q/../Dynamics;
export R10 W10;
W=$A/build/d6-fp64-step11-20261220-01;
R=$A/results/d6-fp64-step11-20261220-01;
L=$A/route-validation-v2;
export W R L GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8;
R11=$R;
W11=$W;
L11=$L;
P=$A/performance-v2;
P20=$A/results/d6-external-v2-step20-20261219-0346;
W20=$A/build/d6-external-v2-step20-20261219-0346;
W=$A/build/d6-fp64-step12-20261221-01;
R=$A/results/d6-fp64-step12-20261221-01;
L=$A/performance-precision-v2;
export R11 W11 L11 P P20 W20;
R12=$R;
W12=$W;
L12=$L;
F=$A/delivery-v2;
R21=$A/results/d6-external-v2-step21-20261219-0428;
W21=$A/build/d6-external-v2-step21-20261219-0428;
K=$A/acceptance-v2;
tag=d6-fp64-step13-$(date -u +%Y%m%d-%H%M%S)-$;
R=$A/results/$tag;
W=$A/build/$tag;
L=$A/delivery-precision-v2;
export R12 W12 L12 F R21 W21 K tag;

(cd "$L";sha256sum --quiet -c SOURCE.sha256)
mkdir "$W" "$R"
cd "$R"
date -Is > start.time
echo "$R"
run(){
  local n=$1 rc
  echo "Running $n"
  set +e
  (set -eu; "run_$n") >"$R/$n.log" 2>&1
  rc=$?
  set -e
  echo "$rc" >"$R/$n.rc"
  if ((rc));then tail -12 "$R/$n.log";exit "$rc";fi
}
run_before(){
  bash "$A/delivery-v2/tools/check.sh" before;
  cmp before.git "$R12/after.git";
  for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2 route-validation-v2 performance-v2 performance-precision-v2;
  do (cd "$A/$t";
  sha256sum -c --quiet SOURCE.sha256);
  done;
   (cd "$R10";
  sha256sum -c --quiet bundle.sha256);
   (cd "$Z/install";
  sha256sum -c --quiet "$R10/final/install.sha256");
  sha256sum "$R10/D6Adapter-Spatial-Linux-x86_64.tar.gz";
   (cd "$R11";
  sha256sum -c --quiet bundle.sha256);
  (cd "$W11/final/install";
  sha256sum -c --quiet "$R11/final/install.sha256");
  (cd "$W20/release/tree/install";
  sha256sum -c --quiet "$P20/host/install.sha256");
  echo "BASELINES OK";
   (cd "$R12";
  sha256sum --quiet -c bundle.sha256);
  cmp "$R12/after.git" "$R21/final.git";
  df -h .;
  date -Is
}
run before
run_freeze(){
  python3 -B "$F/matrix/run.py" "$F/evidence" "$R21/review/current.json" "$R/frozen";
  for n in acceptance.csv integration.csv additional.csv summary.json current.csv;
  do cmp frozen/"$n" "$R21/review/matrix/$n";
  done;
  cp "$R21/review/current.json" frozen/;
  mkdir perf12;
  cp -a "$R12"/{precision,confirmation,routes,fixed,cost,frozen,protected,gate.json,REPORT.md,HANDOFF.md,dashboard.html,performance-precision-v2} perf12/;
  python3 -B "$L12/offline12.py" "$R12";
  date
}
run freeze
run_normal(){
  bash "$B/test.sh" "$R/final" "$W/final" normal
}
run normal
run_checked(){
  bash "$B/test.sh" "$R/checked" "$W/checked" sanitized
}
run checked
run_batch(){
  bash "$P/ipc/build.sh" "$R/batch" "$W/batch" normal;
  bash "$P/ipctest/run.sh" "$R/loads" "$W/loads" "$W/batch/install"
}
run batch
run_batchsan(){
  bash "$P/ipc/build.sh" "$R/batch-san" "$W/batch-san" sanitized;
  bash "$P/ipctest/run.sh" "$R/loads-san" "$W/loads-san" "$W/batch-san/install" sanitized
}
run batchsan
run_examples(){
  python3 -B "$F/tools/upstream.py" "$R/examples" "$W/examples"
}
run examples
run_history(){
  bash "$F/tools/history.sh" "$W" "$R/history"
}
run history
run_compat(){
  bash "$N/validate.sh" "$R" "$W"
}
run compat
run_relink(){
  sed 's/148/184/g' "$P/transfer/functional.py" > "$W/functional13.py";
  python3 -B "$W/functional13.py" "$W/final" "$W/public2" "$W/relink" "$R/relink"
}
run relink
run_phases(){
  python3 -B "$H9/experiments.py" "$W" "$R" phases;
  for p in native source32 mixed64 host64;
  do for f in summary.json double.csv double.phase.csv;
  do cmp "$p/$f" "$R10/$p/$f";
  done;
  done
}
run phases
run_workers(){
  python3 -B "$H9/compare9.py" "$W" "$R"
}
run workers
run_fixtures(){
  python3 -B "$L11/fixtures11.py" "$W" "$R"
}
run fixtures
run_boundary(){
  python3 -B "$A/acceptance-v2/boundary/probe.py" "$R" "$W/final"
}
run boundary
run_controls(){
  python3 -B "$L11/controls11.py" "$W" "$R"
}
run controls
run_four(){
  bash "$L11/four.sh" "$W" "$R" four "$W/final/install"
}
run four
run_four_checked(){
  python3 -B "$L11/asan11.py" "$W" "$R"
}
run four_checked
run_axes(){
  mkdir "$W/axes" "$R/axes";
  for d in final public2;
  do ln -s "$W/$d" "$W/axes/$d";
  done;
  python3 -B "$J/xyz.py" "$W/axes" "$R/axes"
}
run axes
run_sdklib(){
  python3 -B "$B/package10.py" "$W" "$R"
}
run sdklib
run_safe(){
  python3 -B "$B/sanity10.py" "$W" "$R"
}
run safe
run_motion(){
  python3 -B "$H9/evolution9.py" "$W" "$R"
}
run motion
run_crosswidth(){
  python3 -B "$H9/loads9.py" "$W" "$R" crosswidth
}
run crosswidth
run_paired(){
  python3 -B "$H9/routes9.py" "$W" "$R"
}
run paired
run_linked(){
  python3 -B "$B/routes10.py" "$W" "$R"
}
run linked
run_large(){
  python3 -B "$B/large10.py" "$W" "$R"
}
run large
run_reference(){
  python3 -B "$B/tests10.py" "$W" "$R" reference
}
run reference
run_grids(){
  for f in default relative64 grid32;
   do python3 -B "$B/grid10.py" "$W" "$R" "$f";
  done
}
run grids
run_four_tree(){
  bash "$L11/four.sh" "$W" "$R" four_tree "$W/row-sdk/sdk/tree/install"
}
run four_tree
run_four_public2(){
  bash "$L11/four.sh" "$W" "$R" four_public2 "$W/row-sdk/sdk/public2/install"
}
run four_public2
run_analysis(){
  python3 -B "$L11/analyze11.py" "$R"
}
run analysis
run_probe(){
  python3 -B "$L/probe13.py" "$W" "$R"
}
run probe
run_measure(){
  python3 -B "$L/measure13.py" "$W" "$R"
}
run measure
run_release(){
  python3 -B "$L/sdk13.py" "$W" "$R"
}
run release
run_unpack(){
  T="$W/final qualification";
  mkdir "$T";
  tar -xzf D6Adapter-FP64-SDK-Linux-x86_64.tar.gz -C "$T";
  bash "$T/sdk/verify.sh" "$T/clients";
  for p in tree public2;
  do for q in frames events;
  do cmp "four/$q.csv" "$T/clients/$p/$q.csv";
  done;
  done
}
run unpack
run_clean(){
  T="$W/final qualification";
  bash "$F/tools/shipped.sh" "$T" "$R/installed";
  python3 -B "$F/tools/off.py" "$W" "$T" "$R/clean";
  python3 -B "$F/tools/origins.py" "$W" "$T" "$W/alternate" "$R/alternate";
  cp -a clean baseline;
  cp -a alternate origins
}
run clean
run_review(){
  python3 -B "$L/matrix13.py" "$R"
}
run review
run_after(){
  bash "$A/delivery-v2/tools/check.sh" after;
  cmp after.git "$R12/after.git";
  for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2 route-validation-v2 performance-v2 performance-precision-v2;
  do (cd "$A/$t";
  sha256sum -c --quiet SOURCE.sha256);
  done;
   (cd "$R10";
  sha256sum -c --quiet bundle.sha256);
   (cd "$Z/install";
  sha256sum -c --quiet "$R10/final/install.sha256");
  sha256sum "$R10/D6Adapter-Spatial-Linux-x86_64.tar.gz";
   (cd "$R11";
  sha256sum -c --quiet bundle.sha256);
  (cd "$W11/final/install";
  sha256sum -c --quiet "$R11/final/install.sha256");
  (cd "$W20/release/tree/install";
  sha256sum -c --quiet "$P20/host/install.sha256");
  echo "BASELINES OK";
   (cd "$R12";
  sha256sum --quiet -c bundle.sha256);
  cmp "$R12/after.git" "$R21/final.git";
  df -h .;
  date -Is;
  cmp before.git after.git
}
run after
python3 -B "$L/assemble13.py" "$W" "$R"
python3 -B "$L/offline13.py" "$R" --strict
