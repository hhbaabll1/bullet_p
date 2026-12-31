#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")";pwd -P)
R=$1 W=$2
mkdir "$R" "$W"
for v in base new;do
    if [[ $v == base ]];then T=$4;else T=$3;fi
    cmake -S "$S" -B "$W/$v" -DCMAKE_PREFIX_PATH="$T/install" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_FLAGS="-ffunction-sections -fdata-sections -falign-functions=64 -falign-loops=32" \
        -DCMAKE_EXE_LINKER_FLAGS="-Wl,--gc-sections" >"$R/$v.log" 2>&1
    cmake --build "$W/$v" -j2 >>"$R/$v.log" 2>&1
    realpath "$T/install/lib/libD6Build.so.2" >"$W/$v.provider"
done
sha256sum "$W"/{base,new}/prep_{float,double} >"$R/executables.sha256"
taskset -c 2 python3 -B "$S/same.py" "$R/paired" "$W"
