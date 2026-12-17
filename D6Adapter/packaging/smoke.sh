#!/usr/bin/env bash
# bash /path/to/sdk/smoke.sh [/new/output/directory]
set -euo pipefail
umask 077
if (( $# > 1 )); then
    echo 'Usage: bash smoke.sh [new-output-directory]' >&2
    exit 2
fi
root=$(cd -- "$(dirname -- "$0")" && pwd -P)
if (( $# )); then
    mkdir -- "$1"
    out=$(cd -- "$1" && pwd -P)
else
    out=$(mktemp -d "${TMPDIR:-/tmp}/d6-consumer.XXXXXXXX")
    out=$(cd -- "$out" && pwd -P)
fi
echo "output=$out"
cd -- "$out"
export TMPDIR="$out"
for precision in float double; do
    build="$out/$precision"
    cmake -S "$root/examples" -B "$build" -DCMAKE_BUILD_TYPE=Release \
          -DD6Adapter_DIR="$root/cmake" -DD6_PRECISION="$precision"
    cmake --build "$build" --config Release --parallel 4
    ctest --test-dir "$build" -C Release -V --no-tests=error --output-on-failure \
          --output-junit "$build/results.xml"
done
