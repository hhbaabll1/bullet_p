#!/usr/bin/env bash
set -eu -o pipefail
cd "$(dirname "$0")"
sha256sum --quiet -c SDK.sha256
t=$(mktemp -d "$PWD/replay.XXXXXXXX")
for p in "${@:-scalar17}";do
  [[ $p == scalar17 || $p == simd ]]
  cmake -S consumer -B "$t/$p" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/$p"
  cmake --build "$t/$p" --parallel 3
  ctest --test-dir "$t/$p" --output-on-failure
  for f in basis normal;do cmp "$t/$p/$f.csv" "reference/$p/$f.csv";done
  echo "$p MATCH"
done
echo "$t"
