#!/usr/bin/env bash
set -euo pipefail
export D6E_SRC=$(cd "$(dirname "$0")";pwd -P)
N=/home/ai/wangky/physics/D6Adapter/precision-v2
(cd "$N";sha256sum --quiet -c SOURCE.sha256)
sed 's@^export D6N_SOURCE=.*@export D6N_SOURCE="$D6E_SRC"@' "$N/test.sh"|bash -s -- "$@"
mkdir "$1/effective"
cp "$2"/effective.patch "$2"/precision/include/d6e/host.h "$1/effective/"
grep -E 'FP5 ROUTES PASS|EVALUATE PASS' "$1/results.xml"
