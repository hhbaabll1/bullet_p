#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD
S=$(cd "$(dirname "$0")";pwd -P)
W=$1
if [[ ${4:-} != --batch ]];then mkdir "$W";fi
W=$(realpath "$W")
for v in new base;do
  prefix=
  if [[ $v == new ]];then T=$2;prefix=$(realpath -m "${D6Q_PREFIX:-$2/../original/install}");else T=$3;fi
  if [[ ${4:-} == --batch && $v == base ]];then continue;fi
  cmake -S "$S" -B "$W/$v" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$T/install" -DBATCH_PREFIX="$prefix" >"$W/$v.configure.log" 2>&1
  targets=(matrix_float matrix_double)
  if [[ $v == new ]];then
    targets+=(matrix_direct)
    if [[ -f "$prefix/include/d6q/loads.h" ]];then
      targets+=(matrix_batch)
      realpath "$prefix/lib/libD6Original.so.2" > "$W/batch.client"
      realpath "$prefix/lib/libD6Prep.so.1.0.0" > "$W/batch.provider"
    fi
  fi
  cmake --build "$W/$v" --target "${targets[@]}" -j4 >"$W/$v.build.log" 2>&1
  realpath "$T/install/lib/libD6Build.so.2" >"$W/$v.provider"
done
realpath "$3/../original/install/lib/libD6Original.so.2" >"$W/ipc.client"
realpath "$3/../original/install/lib/libD6Prep.so.1.0.0" >"$W/ipc.provider"
sha256sum "$W"/{base,new}/matrix_{float,double} "$W/new/matrix_direct" "$(cat "$W/base.provider")" "$(cat "$W/new.provider")" "$(cat "$W/ipc.provider")" "$(cat "$W/ipc.client")" >"$W/inputs.sha256"
if [[ -f "$W/batch.client" ]];then
  sha256sum "$W/new/matrix_batch" "$(cat "$W/batch.provider")" "$(cat "$W/batch.client")" >>"$W/inputs.sha256"
fi
