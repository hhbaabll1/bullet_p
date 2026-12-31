#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")/..";pwd -P)
Q=/home/ai/wangky/physics/D6Adapter/row-v2
(cd "$Q";sha256sum --quiet -c SOURCE.sha256)
export D6C_SOURCE="$S"
# Retain the original test order, install layout, sanitizers and V1 re-link.
sed -e 's@^S=$(cd .*@S="$D6C_SOURCE"@' \
    -e 's@row-source.patch host-inputs@row-source.patch cache.patch host-inputs@' \
    -e 's@echo PASS "$mode"@grep -E "CACHE|BASIS|WORKER|ROUTES|LIFECYCLE" "$R/results.xml" | tail -12 || true; echo PASS "$mode"@' \
    "$Q/tools/test.sh" | bash -s -- "$@"
