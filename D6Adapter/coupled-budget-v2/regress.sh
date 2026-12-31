#!/bin/bash
set -euo pipefail
mkdir -p "$W/examples/tests"
cp "$S1/tests/"*.cpp "$W/examples/tests/"
cp "$S2/island.cpp" "$W/examples/tests/"
for k in release san;do
    S=$W/examples bash "$S1/tests.sh" "$k" "tests-$k" free peer paired spin island >"$R/tests-$k.log" 2>&1
    for f in "$R/tests-$k"/*.csv; do
        ref=$R2/accepted/tests-$k
        if [[ $f == */island_double.csv ]];then ref=$R2/accepted/example-$k;fi
        cmp "$f" "$ref/$(basename "$f")"
    done
    echo "$k 22.1 + 22.2 examples MATCH"
done
J=$W I=$W/release/install Z=$Z22 bash "$Z22/host.sh" params cache four release san >"$R/regression.log" 2>&1
echo 'Four routes, parameters, cache, release and sanitizers MATCH'
