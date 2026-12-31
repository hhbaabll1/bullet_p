#!/usr/bin/env bash
# Sequential replay with independent output roots. Run on the original Linux host.
set -euo pipefail
umask 077
ulimit -c 0
export PATH="$HOME/.local/bin:$PATH" GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH
L=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
P=$A/performance-v2
P20=$A/results/d6-external-v2-step20-20261219-0346
W20=$A/build/d6-external-v2-step20-20261219-0346
R10=$A/results/d6-fp64-step10-20261220-01
Z=$A/build/d6-fp64-step10-20261220-01/final
R11=$A/results/d6-fp64-step11-20261220-01
W11=$A/build/d6-fp64-step11-20261220-01
key=d6-fp64-step12-$(date -u +%Y%m%d-%H%M%S)-$$
R=$A/results/$key
W=$A/build/$key
export R W L A P P20 W20 R10 Z R11 W11
(cd "$L";sha256sum --quiet -c SOURCE.sha256)
mkdir "$W" "$R"
cd "$R"
echo "$R"
date -Is > start.time
run(){
    local job=$1
    echo "$job"
    (set -eu;trap 'echo $? > "$R/$job.rc"' EXIT;"job_$job") >"$job.log" 2>&1
}
job_before() {
    bash "$A/delivery-v2/tools/check.sh" before;
    cmp before.git "$R11/after.git";
    for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2 route-validation-v2 performance-v2;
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
    echo "BASELINES OK"
}
run before

job_build() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    mkdir "$W/old";
     ln -s "$W20/release/tree/install" "$W/old/install";
     ln -s "$A/build/d6-external-v2-step19-20261219-0319/original" "$W/original";
    bash "$P/cost/build.sh" "$W/cost" "$W11/final" "$W/old";
    bash "$P/routes/build.sh" "$W/routes" "$W11/final" "$W/old";
    date
}
run build

job_original() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    bash "$P/tools/frozen.sh" "$R";
    date -Is;
    for t in cost routes;
    do rc=0;
    taskset -c 2 python3 -B "$P/$t/run.py" "$R/$t" "$W/$t" > "$t.log" 2>&1 || rc=$?;
    echo $rc > "$t.rc";
    test $rc = 0 || test $rc = 3;
    date -Is;
    done;
    rc=0;
    python3 -B "$P/cost/audit.py" "$R/cost" >cost-audit.log 2>&1 || rc=$?;
    echo $rc >cost-audit.rc;
    test $rc = 0 || test $rc = 3;
    rc=0;
    taskset -c 2 python3 -B "$P/cost/protect.py" "$R" "$W/cost" >protect.log 2>&1 || rc=$?;
    echo $rc > protect.rc;
    test $rc = 0 || test $rc = 3;
    date -Is;
    cat /proc/loadavg
}
run original

job_bind() {
    python3 -B "$L/build12.py" "$W" "$R" "$W11/final/install"
}
run bind

job_fxbuild() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    python3 -B "$L/fixed12.py" build "$W" "$R" "$W11/final/install";
    taskset -c 2 python3 -B "$L/fixed12.py" smoke "$W" "$R" "$W11/final/install"
}
run fxbuild

job_smoke() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    taskset -c 2 python3 -B "$L/measure12.py" smoke "$W" "$R" "$W11/final/install"
}
run smoke

job_extra() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    taskset -c 2 python3 -B "$L/measure12.py" run "$W" "$R" "$W11/final/install"
}
run extra

job_fixed() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    taskset -c 2 python3 -B "$L/fixed12.py" run "$W" "$R" "$W11/final/install"
}
run fixed

job_confirmation() {
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1;
    exec 8>"$R/timing.lock";
    flock -n 8;
     test "$(taskset -c 2 python3 -c 'print(list(__import__("os").sched_getaffinity(0)))')" = "[2]";
     date -Is;
    cat /proc/loadavg;
    taskset -c 2 python3 -B "$L/confirm12.py" "$W" "$R"
}
run confirmation

job_after() {
    bash "$A/delivery-v2/tools/check.sh" after;
    cmp after.git "$R11/after.git";
    for t in delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2 route-validation-v2 performance-v2;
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
    cmp before.git after.git;
    sha256sum --quiet -c precision-build/inputs.sha256;
    sha256sum --quiet -c "$W/fixed/inputs.sha256";
    (cd "$W/cost";
    sha256sum --quiet -c inputs.sha256;
    sha256sum --quiet -c bins.sha256);
    date -Is
}
run after

python3 -B "$L/package12.py" "$R" "$W"
