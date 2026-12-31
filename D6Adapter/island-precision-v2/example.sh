#!/bin/bash
set -euo pipefail
export W=$W/accepted R=$R/accepted;mkdir -p "$W/examples/tests";cp "$S1/tests/"*.cpp "$W/examples/tests/";cp "$S/island.cpp" "$W/examples/tests/";for k in release san;do S=$W/examples bash "$S1/tests.sh" "$k" "example-$k" island >"$R/example-$k.log" 2>&1 || { head -8 "$R/example-$k.log";exit 1; };tail -1 "$R/example-$k.log";done;cmp "$R/example-release/island_double.csv" "$R/example-san/island_double.csv"
