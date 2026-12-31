#!/usr/bin/env bash
set -euo pipefail
export D6N_SOURCE=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
(cd "$A/performance-v2";sha256sum --quiet -c SOURCE.sha256)
sed -e 's@^S=$(cd .*@S="$D6N_SOURCE"@' "$A/performance-v2/tools/test.sh" | bash -s -- "$@"
cp "$2"/precision.patch "$2"/precision/{Joint,Batch}.fields "$2"/precision/include/d6n/host.h "$1/"
grep -E 'CONTRACT PASS|NUMERIC PASS' "$1/results.xml" || true
