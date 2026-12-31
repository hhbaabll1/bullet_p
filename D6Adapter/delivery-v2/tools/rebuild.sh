#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
R=$1 W=$2 P="$A/performance-v2"
export PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8
ulimit -c 0
umask 077
unset LD_LIBRARY_PATH LD_PRELOAD
exec 4>"$R/rebuild-commands.log"
BASH_XTRACEFD=4
set -x
run(){
 local name=$1 code=0
 shift
 "$@" >"$R/$name.log" 2>&1 || code=$?
 echo "$code" >"$R/$name.rc"
 echo "$name $code"
 return "$code"
}
for mode in normal sanitized;do
 x=""; if [[ $mode == sanitized ]];then x=-san;fi
 run "original$x" bash "$P/ipc/build.sh" "$R/batch$x" "$W/batch$x" "$mode" &
 pid=$!
 run "host$x" bash "$P/tools/test.sh" "$R/host$x" "$W/tree$x" "$mode"
 wait "$pid"
 if [[ $mode == normal ]];then
   run loads bash "$P/ipctest/run.sh" "$R/loads" "$W/loads" "$W/batch/install"
   run numeric bash "$A/acceptance-v2/numeric/run.sh" "$R/numeric" "$W/numeric" "$W/tree" || test -f "$R/numeric/summary.json"
   for f in summary.json rows.csv comparisons.csv phase-deltas.csv {double,float}.{rows,csv,phase.csv,legacy.csv} source.{csv,phase.csv} sdk.{rows,csv};do
     cmp "$A/results/d6-external-v2-step20-20261219-0346/numeric/$f" "$R/numeric/$f"
     echo "$f MATCH"
   done
   run measure-build bash "$P/measure/build.sh" "$W/measure" "$W/tree" "$A/build/d6-external-v2-step19-20261219-0319/tree"
   run public2 bash "$P/transfer/public.sh" "$R" "$W" public2 -mstringop-strategy=libcall
   run public2-validation bash "$P/transfer/check.sh" "$R" "$W" "$W/public2"
   run relink python3 -B "$P/transfer/functional.py" "$W/tree" "$W/public2" "$W/relink" "$R/relink"
   echo ready >"$R/ready"
 else
   run loads-san bash "$P/ipctest/run.sh" "$R/loads-san" "$W/loads-san" "$W/batch-san/install" sanitized
 fi
done
