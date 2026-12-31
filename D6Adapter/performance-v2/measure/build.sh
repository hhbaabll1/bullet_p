#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")";pwd -P)
mkdir "$1"
for v in new base;do
 t=$2
 if [[ $v == base ]];then t=$3;fi
 cmake -S "$S" -B "$1/$v" -DCMAKE_PREFIX_PATH="$t/install" -DCMAKE_BUILD_TYPE=Release >"$1/$v.log" 2>&1
 cmake --build "$1/$v" -j2 >>"$1/$v.log" 2>&1
 realpath "$t/install/lib/libD6Build.so.2" >"$1/$v.provider"
done
