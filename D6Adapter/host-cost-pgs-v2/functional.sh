#!/usr/bin/env bash
set -euo pipefail
cd "$A"
export TMPDIR="$J/tmp"
exec >"$O/functional.log" 2>&1
run() { local name=$1;shift; "$@" >"$O/$name.log" 2>&1 || { tail -18 "$O/$name.log";return 1; }; tail -2 "$O/$name.log"; }
run test-release bash "$Z/test.sh" release & a=$!
run four bash route-validation-v2/four.sh "$J" "$O" four "$J/release/install" & b=$!
(run trace-build python3 -B "$Z/build.py" trace && run test-trace bash "$Z/test.sh" trace) & c=$!
(run san-build python3 -B "$Z/build.py" san && run test-san bash "$Z/test.sh" san) & d=$!
run native python3 -B "$Z/native.py" & e=$!

rc=0
for pid in "$a" "$b" "$c" "$d" "$e";do wait "$pid" || rc=1;done
if [[ $rc != 0 ]];then exit 1;fi
run pack-log bash "$Z/package.sh"
run archive python3 -B "$Z/archive.py"
echo 'FUNCTIONAL MATCH'
