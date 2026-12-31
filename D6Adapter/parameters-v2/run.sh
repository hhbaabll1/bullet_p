#!/usr/bin/env bash
# Reproduce on the pinned 4090 checkout. All results are append-only per run.
set -euo pipefail
umask 077
ulimit -c 0
export S=$(cd "$(dirname "$0")" && pwd -P)
export A=$(dirname "$S")
cd "$A"
export PATH="$HOME/.local/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONOPTIMIZE
tag=${1:-$(date +%Y%m%d-%H%M%S)}
[[ "$tag" =~ ^[a-zA-Z0-9_-]+$ ]]
export W="$A/build/d6-param-step14-$tag" R="$A/results/d6-param-step14-$tag"
[[ ! -e "$W" && ! -e "$R" ]]
(cd "$S";sha256sum -c --quiet SOURCE.sha256)
mkdir "$W" "$R" "$W/tmp" "$W/qualification" "$R/qualification"
export TMPDIR=$W/tmp
echo "$R"
bash verify-current.sh --full >"$R/before.log" 2>&1
bash "$A/acceptance-v2/checked/build.sh" "$R/checked" "$W/checked" >"$R/checked-build.log" 2>&1
python3 -B "$S/sdk_controls.py" controls03 >"$R/controls03.log" 2>&1
(
    export W=$W/qualification R=$R/qualification
    for mode in normal sanitized;do
        bash "$S/engine.sh" "$mode" >"$R/$mode.log" 2>&1
    done
    bash "$S/test14.sh" tree02 normal tree >"$R/tree02.log" 2>&1
    bash "$S/test14.sh" fresh02 normal public2 >"$R/fresh02.log" 2>&1
    bash "$S/test14.sh" san02 sanitized tree >"$R/san02.log" 2>&1
)
bash "$S/package.sh" >"$R/package.log" 2>&1
bash verify-current.sh --four >"$R/four.log" 2>&1
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$S/gate.py" "$R" --emit
(cd "$R"; find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS)
python3 -B "$S/gate.py" "$R"
