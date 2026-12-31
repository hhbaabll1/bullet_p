#!/usr/bin/env bash
# Full 4090 replay. This deliberately propagates the original source comparison failures.
set -euo pipefail
umask 077
ulimit -c 0
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
tag=${1:-d6-step20-replay-$(date +%Y%m%d-%H%M%S)}
[[ $tag =~ ^d6-[A-Za-z0-9_-]+$ ]]
R=$A/results/$tag
W=$A/build/$tag/release
test ! -e "$R" && test ! -e "$A/build/$tag" || exit 2
mkdir "$R" "$A/build/$tag"
mkdir "$W"
cd "$R"
exec 4>commands.log
BASH_XTRACEFD=4
set -x
export PATH="$HOME/.local/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
B="$A/build/d6-external-v2-step19-20261219-0319/tree"
export LC_ALL=C.UTF-8 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH

(cd "$S";sha256sum -c --quiet SOURCE.sha256)
run(){
    local name=$1 rc=0
    shift
    "$@" >"$R/$name.log" 2>&1 || rc=$?
    echo "$rc" >"$R/$name.rc"
    if [[ $rc != 0 ]];then echo "$name failed ($rc)" >&2;fi
    return "$rc"
}
run before bash "$S/tools/check.sh" "$R"
run frozen bash "$S/tools/frozen.sh" "$R"
run host bash "$S/tools/test.sh" "$R/host" "$W/tree" normal
run batch bash "$S/ipc/build.sh" "$R/batch" "$W/batch" normal
run ipctest bash "$S/ipctest/run.sh" "$R/ipctest" "$W/ipctest" "$W/batch/install"
run host-san bash "$S/tools/test.sh" "$R/host-san" "$W/tree-san" sanitized
run batch-san bash "$S/ipc/build.sh" "$R/batch-san" "$W/batch-san" sanitized
run ipctest-san bash "$S/ipctest/run.sh" "$R/ipctest-san" "$W/ipctest-san" "$W/batch-san/install" sanitized
run num bash "$A/acceptance-v2/numeric/run.sh" "$R/numeric" "$W/numeric" "$W/tree" || test -f "$R/numeric/summary.json"
export D6Q_PREFIX="$W/batch/install"
for n in measure routes cost allocation pressure events fixed;do
 dir=$n
 if [[ $n == fixed ]];then dir=final;fi
 run "$n-build" bash "$S/$n/build.sh" "$W/$dir" "$W/tree" "$B"
done
run performance bash "$S/tools/bench.sh" "$R" "$W"
for n in measure routes cost;do test "$(cat "$n.rc")" = 0;done
test -f fixed/summary.json
# Separate pass with no compilation and the same environment for both consumers.
(
mkdir "$R/clean"
exec 8>"$R/timing.lock"
flock 8
for n in events pressure measure routes allocation;do
 date -Is;cat /proc/loadavg;echo RUN "$n"
 rc=0
 if [[ $n == routes || $n == measure ]];then
  taskset -c 2 python3 -B "$S/$n/run.py" "$R/clean/$n" "$W/$n" >"clean/$n.log" 2>&1 || rc=$?
 else
  taskset -c 2 bash "$S/$n/run.sh" "$R/clean/$n" "$W/$n" >"clean/$n.log" 2>&1 || rc=$?
 fi
 echo "$rc" > "clean/$n.rc"
 echo "$n" "$rc"
done
date -Is
flock -u 8
)
for n in measure routes events allocation;do test "$(cat "clean/$n.rc")" = 0;done
run control taskset -c 2 python3 -B "$S/measure/same.py" "$R/clean/same" "$W/measure"
run protected taskset -c 2 python3 -B "$S/cost/protect.py" "$R" "$W/cost" || test -e "$R/protected/paired.csv"
run public2 bash "$S/transfer/public.sh" "$R" "$W" public2 -mstringop-strategy=libcall
bash "$S/transfer/check.sh" "$R" "$W" "$W/public2" >public2/identity.log 2>&1
run confirm taskset -c 2 python3 -B "$S/measure/same.py" "$R/confirm" "$W/public2"
run relink python3 -B "$S/transfer/functional.py" "$W/tree" "$W/public2" "$W/relink" "$R/relink"
run after bash "$S/tools/check.sh" "$R"
run identity bash "$S/tools/identity.sh" "$R" "$W" "$B"
run assessment python3 -B "$S/tools/analyze.py" "$R" "$R/assessment"
for rc in *.rc clean/*.rc;do test "$(cat "$rc")" = 0;done
