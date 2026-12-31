#!/usr/bin/env bash
set -euo pipefail
export D6J_SRC=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
E=$A/response-v2
(cd "$A/integration-precision-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$A/phase-precision-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$A/cache-precision-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$A/row-precision-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$E";sha256sum --quiet -c SOURCE.sha256)
(cd "$A/results/d6-fp64-audit-01-03-20261219-1319/trace"
 echo '6dc7b454fa8387e026161a455e9532ee23ff1a0b7d8e44364fa7f36016db88d3  source.ops.csv'|sha256sum -c
 echo 'fbf7b7c39a645521a0947516d57e0d81efd15c26bf996ec7de533aeca27e1518  source.inputs.csv'|sha256sum -c)
sed 's@^export D6E_SRC=.*@export D6E_SRC="$D6J_SRC"@' "$E/test.sh" | bash -s -- "$@"
mkdir "$1/ordered"
cp "$2"/ordered.patch "$2"/precision/include/d6j/host.h "$2"/fp6-*.csv "$1/ordered/"
"$2/vector_reference" >"$1/ordered/reference.csv"
cmp "$A/build/d6-fp64-step05-20261219-2123/final/vector_reference.csv" "$1/ordered/reference.csv"
grep -E 'FP6|REPLAY PASS' "$2/Testing/Temporary/LastTest.log" >"$1/ordered/observed.log"
echo "PASS ordered $3"
mkdir "$1/warm"
cp "$2"/warm.patch "$2"/precision/include/d6w/host.h "$2"/fp7*.csv "$1/warm/"
grep -E 'FP7 ' "$2/Testing/Temporary/LastTest.log" >"$1/warm/observed.log"
echo "PASS cache $3"

mkdir "$1/paired"
cp "$2"/paired.patch "$2"/precision/include/d6h/host.h "$2"/fp8*.csv "$1/paired/"
grep -E 'FP8' "$2/Testing/Temporary/LastTest.log" >"$1/paired/observed.log"
echo "PASS paired $3"

mkdir "$1/continuous"
cp "$2"/continuous.patch "$2"/precision/include/d6v/host.h "$2"/fp9*.csv "$1/continuous/"
grep -E 'FP9 ' "$2/Testing/Temporary/LastTest.log" >"$1/continuous/observed.log"
echo "PASS continuous $3"

mkdir "$1/spatial"
cp "$2"/spatial.patch "$2"/precision/include/d6z/host.h "$1/spatial/"
echo "PASS spatial $3"
