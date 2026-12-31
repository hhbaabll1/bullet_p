#!/bin/bash
set -euo pipefail
for k in release san;do
    i="$W/$k/install"
    opts=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -pthread -DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8)
    if [[ $k == san ]];then opts+=(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -O1 -g1 -no-pie);fi
    c++ "${opts[@]}" -I"$W/consumer" -isystem "$i/include" -isystem "$i/host/include" -isystem "$W/deps/src" "$S/motion.cpp" "$i/lib/libD6BuildHost_double.a" "$i/host/lib/double/libBulletDynamics.a" "$i/host/lib/double/libBulletCollision.a" "$W/deps/build/native-complex-20261215/double/src/LinearMath/libLinearMath.a" -ldl -o "$W/$k/motion"
    "$W/$k/motion" "$i/lib/libD6Build.so.2" >"$R/motion-$k.csv"
done
cmp "$R/motion-release.csv" "$R/motion-san.csv"
wc -l "$R/motion-release.csv"
