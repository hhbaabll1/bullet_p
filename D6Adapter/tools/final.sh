#!/usr/bin/env bash
# End-to-end release on the pinned 4090 checkout. Use a new run name.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
cd "$A"
I=${D6_RUN:-step13-$(date -u +%Y%m%d-%H%M%SZ)-$$}
[[ $I =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
R="$A/results/$I"
W="$A/build/$I"
[[ ! -e "$R" && ! -e "$W" ]] || exit 2
export GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD PYTHONOPTIMIZE
D6_RUN="$I" bash tools/accept.sh
bash tools/installed.sh "$I" | tee "$R/consumer.log"
cmp "$A/results/step12-20261215-090441Z-verified/rows/external.tsv" "$R/rows/external.tsv"
bash tools/performance.sh "$I" 2>&1 | tee "$R/performance.log"
python3 -B tools/report_performance.py "$I"
bash tools/numeric.sh "$I" >"$R/numeric.log" 2>&1 || { tail -20 "$R/numeric.log";exit 1; }
bash tools/sdk.sh "$I"
python3 -B tools/originals.py "$I"
sha256sum --quiet -c "$R/numeric/inputs.sha256"
sha256sum --quiet -c "$R/numeric/executables.sha256"
bash "$A/results/step01-20261215-122702-3tByYx/runner/verify.sh" --quick |tee "$R/final-guard.log"
python3 -B tools/release.py "$I"
bash tools/verify_release.sh "$I"
