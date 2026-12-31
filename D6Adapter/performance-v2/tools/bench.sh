#!/usr/bin/env bash
set -eu
R=$1 W=$2
S=$(cd "$(dirname "$0")/..";pwd -P)
exec 8>"$R/timing.lock"
flock -n 8
cd "$R"
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH
for n in measure routes fixed cost;do
 dir=$n;if [[ $n == fixed ]];then dir=final;fi
 date -Is;cat /proc/loadavg
 echo RUN "$n"
 rc=0
 taskset -c 2 python3 -B "$S/$n/run.py" "$R/$n" "$W/$dir" > "$n.log" 2>&1 || rc=$?
 echo "$rc" > "$n.rc"
 echo "$n" "$rc"
done
date -Is
taskset -c 2 bash "$S/allocation/run.sh" "$R/allocation" "$W/allocation" >allocation.log 2>&1
python3 -B "$S/cost/audit.py" "$R/cost" >audit.log
date -Is
