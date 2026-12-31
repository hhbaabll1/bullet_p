#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
unset LD_PRELOAD LD_LIBRARY_PATH
S=$(cd "$(dirname "$0")"; pwd -P)
W=$(realpath "$2")
mkdir "$1"
R=$(realpath "$1")
cp "$W/bin/inputs.sha256" "$R"
sha256sum --quiet -c "$R/inputs.sha256"
python3 -B "$S/check.py" "$R" "$W"
sha256sum --quiet -c "$R/inputs.sha256"
