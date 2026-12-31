#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")/..";pwd -P)
R=$1 W=$2 n=$3;shift 3
mkdir "$R/$n"
python3 -B "$S/transfer/public.py" "$W/tree" "$W/measure" "$W/$n" "$@" >"$R/$n/build.log" 2>&1
taskset -c 2 python3 -B "$S/measure/same.py" "$R/$n/compare" "$W/$n"
