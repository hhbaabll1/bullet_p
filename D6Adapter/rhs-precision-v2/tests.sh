#!/bin/bash
set -euo pipefail
kind=$1
suite=$2
shift 2
i="$W/$kind/install"
b="$W/$suite"
o="$R/$suite"
mkdir -p "$b" "$o"
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
for name in "$@";do
  for p in double float;do
    if [[ $p == float && $name != free ]]; then continue;fi
    flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -pthread)
    if [[ $kind == san ]];then flags+=(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -no-pie -O1 -g1);fi
    if [[ $p == double ]];then flags+=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);else flags+=(-DD6_HOST_BYTES=4);fi
    libs=("$i/lib/libD6BuildHost_$p.a" "$i/host/lib/$p/libBulletDynamics.a" "$i/host/lib/$p/libBulletCollision.a" "$W/deps/build/native-complex-20261215/$p/src/LinearMath/libLinearMath.a")
    c++ "${flags[@]}" -isystem "$i/include" -isystem "$i/host/include" -isystem "$W/deps/src" "$S/tests/$name.cpp" "${libs[@]}" -ldl -o "$b/${name}_$p"
    "$b/${name}_$p" "$i/lib/libD6Build.so.2" "$o/${name}_$p.csv"
  done
done
