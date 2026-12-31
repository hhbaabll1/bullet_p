#!/usr/bin/env bash
set -eu -o pipefail
for p in scalar simd;do
  f=d6;args=()
  if [[ $p = simd ]];then f=linux_all;args=(-includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma);fi
  l="$A/build/step01-20261215-122702-3tByYx/$f/bullet3/src"
  c++ -O3 -std=c++17 -ffp-contract=off "${args[@]}" -I"$A/../D6/bullet/bullet3-master/src" "$S/cross.cpp" "$l"/{BulletDynamics/libBulletDynamics,BulletCollision/libBulletCollision,LinearMath/libLinearMath}.a -o "$W/$p/cross"
  "$W/$p/cross" "$R"/{scalar,simd}/evidence/domain/direct.log > "$R/$p/cross.csv"
done
cmp "$R"/{scalar,simd}/cross.csv
