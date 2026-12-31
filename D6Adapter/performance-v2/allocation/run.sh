#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH
S=$(cd "$(dirname "$0")";pwd -P)
exec python3 -B "$S/report.py" "$@"
