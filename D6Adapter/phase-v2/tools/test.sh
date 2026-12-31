#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
for project in cache-v2 row-v2;do
 (cd "$A/$project";sha256sum --quiet -c SOURCE.sha256)
done
export D6T_SOURCE="$S"
sed -e 's@^S=$(cd .*@S="$D6T_SOURCE"@' \
    -e 's@row-source.patch host-inputs@row-source.patch cache.patch phase.patch host-inputs@' \
    -e 's@echo PASS "$mode"@grep -E "TRANSITION|FEEDBACK|PHASE|CACHE|BASIS|WORKER" "$R/results.xml" | tail -22 || true; echo PASS "$mode"@' \
    "$A/row-v2/tools/test.sh" | bash -s -- "$@"
