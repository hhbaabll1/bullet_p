#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
unset LD_PRELOAD LD_LIBRARY_PATH
S=$(cd "$(dirname "$0")"; pwd -P)
R=$1 W=$2 I=$3
mkdir "$R" "$W"
export TMPDIR=$W
flags=(-std=c++17 -O2 -Wall -Wextra -ffp-contract=off)
case ${4:-release} in
  release) ;;
  sanitized)
    flags+=(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -no-pie)
    export ASAN_OPTIONS=halt_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 ;;
  *) exit 2 ;;
esac
c++ "${flags[@]}" -I"$I/include" "$S/loads.cpp" -L"$I/lib" -Wl,-rpath,"$I/lib" -lD6Original -pthread -o "$W/probe" > "$R/build.log" 2>&1
ldd "$W/probe" > "$R/linked.log"
"$W/probe" "$I/lib/libD6Prep.so.1.0.0" 2>&1 | tee "$R/test.log"
