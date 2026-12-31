#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
unset LD_LIBRARY_PATH LD_PRELOAD
: "${A:?}" "${J:?}" "${OLD:?}" "${W:?}" "${R:?}" "${Z:?}" "${I:?}"
export A J OLD W R Z I
mkdir -p "$W/profile" "$R/profile"
cd "$W/profile"
export TMPDIR=$PWD
python3 -B "$Z/profile/observe.py"
