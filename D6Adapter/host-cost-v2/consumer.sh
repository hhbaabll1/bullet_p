#!/usr/bin/env bash
set -euo pipefail
X=$(cd "$(dirname "$0")" && pwd -P)
cd "$X"
sha256sum --quiet -c FILES.sha256
I="$X/release/install"
d=$(mktemp -d "${TMPDIR:-/tmp}/d6-hc-client.XXXXXXXX")
echo "output $d"
cmake -S "$X/client" -B "$d" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$I" >"$d/configure.log"
cmake --build "$d" --parallel 3 >"$d/compile.log" 2>&1 || { tail -12 "$d/compile.log";exit 1; }
ctest --test-dir "$d" --output-on-failure
cd "$d"
for p in float double;do
   ./transition_$p "$I/lib/libD6Build.so.2" >"transition-$p.csv"
   cmp "$X/expected/$p-transition.csv" "transition-$p.csv"
done
./four "$I/lib/libD6Build.so.2" frames.csv events.csv
sha256sum -c "$X/expected/four.sha256"
echo "OFFLINE PASS"
