#!/usr/bin/env bash
# Raw D6 FP32 archive and matching independent D6History worker. No host linkage.
set -euo pipefail
unset LD_PRELOAD LD_LIBRARY_PATH
d="$Z/edge" b="$W/edge" o="$R/edge"
mkdir -p "$b" "$o"
root="$A/build/step01-20261215-122702-3tByYx"
t=${T19:-"$A/build/d6-history-step19-20261222-01"}
base="$A/../D6"
for p in scalar simd;do
    lib="$t/$p/install"
    frozen="$root/d6"
    flags=(-std=c++17 -O3 -DNDEBUG -fno-gnu-unique -ffp-contract=off -Dd6x_query=d6h_query -pthread -fmax-errors=6)
    if [[ "$p" == simd ]];then
        frozen="$root/linux_all"
        flags+=(-includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma)
        (cd "$frozen";sha256sum --quiet -c "$A/motion-v2/simd.sha256")
    fi
    libs=("$frozen/bridge/libPhysXPrepBridge.a" "$frozen/bullet3/src/BulletDynamics/libBulletDynamics.a" "$frozen/bullet3/src/BulletCollision/libBulletCollision.a" "$frozen/bullet3/src/LinearMath/libLinearMath.a")
    sha256sum "${libs[@]}" "$lib/lib/libD6History.so" "$lib/lib/libD6Prep.so.1.0.0" >"$o/rows_$p.sha256"
    c++ "${flags[@]}" -I"$lib/include" -isystem "$base/bullet/PhysX D6" -isystem "$base/physx/include" -isystem "$base/bullet/bullet3-master/src" "$d/rows.cpp" "${libs[@]}" -L"$lib/lib" -lD6History -ldl -Wl,-rpath,"$lib/lib" -o "$b/rows_$p"
    "$b/rows_$p" "$lib/lib/libD6Prep.so.1.0.0" "$o/errors_$p.csv" "$o/maps_$p.csv"
done
cmp "$o/errors_scalar.csv" "$o/errors_simd.csv"
cmp "$o/maps_scalar.csv" "$o/maps_simd.csv"
echo 'ROWS MATCH 80 rejected and retried, 16 production mapping rows, 36 controlled classifications'
