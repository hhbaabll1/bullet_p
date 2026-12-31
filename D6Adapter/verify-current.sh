#!/usr/bin/env bash
set -euo pipefail
umask 077
A=/home/ai/wangky/physics/D6Adapter
cd "$A"
N="$A/results/build-retirement-20261221-01"
C="$N/current"
export TMPDIR="$N/checks" TEMP="$N/checks" TMP="$N/checks" GIT_OPTIONAL_LOCKS=0 GIT_TERMINAL_PROMPT=0 PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8
unset PYTHONPATH PYTHONOPTIMIZE GIT_TRACE GIT_TRACE2 GIT_TRACE2_EVENT GIT_TRACE2_PERF
ulimit -c 0
printf '%s  %s\n' 'e88886ce7668e9155fc80e86a5a7f20e12dfbb533097ef9f6661a478e27668e0' "$N/current.sha256" | sha256sum --quiet -c -
sha256sum --quiet -c "$N/current.sha256"
case "${1:---full}" in
    --quick)
        bash "$N/runner/verify.sh" --quick
        python3 -B "$C/adapter.py" --quick
        ;;
    --full)
        out=$(mktemp -d "$N/checks/paired.XXXXXXXX")
        (cd "$out" && bash "$C/check.sh" before && cmp before.git "$C/paired.git")
        echo 'PAIRED MATCH'
        python3 -B "$C/adapter.py" --full
        ;;
    --four) bash "$C/four.sh" ;;
    --replay13) bash "$C/replay13.sh" ;;
    *) echo 'Use --quick | --full | --four | --replay13' >&2; exit 2 ;;
esac
