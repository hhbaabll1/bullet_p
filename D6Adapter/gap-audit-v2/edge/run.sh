#!/usr/bin/env bash
set -euo pipefail
unset LD_LIBRARY_PATH LD_PRELOAD
export GIT_OPTIONAL_LOCKS=0
d="$Z/edge"
b="$W/edge"
o="$R/edge"
mkdir -p "$b" "$o"
i=${I:-"$J/release/install"}
t=${T19:-"$A/build/d6-history-step19-20261222-01"}
for p in float double;do
    flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -pthread)
    if [[ $p == double ]];then flags+=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);else flags+=(-DD6_HOST_BYTES=4);fi
    libs=("$i/lib/libD6BuildHost_$p.a" "$i/host/lib/$p/libBulletDynamics.a" "$i/host/lib/$p/libBulletCollision.a" "$J/deps/build/native-complex-20261215/$p/src/LinearMath/libLinearMath.a")
    c++ "${flags[@]}" -isystem "$i/include" -isystem "$i/host/include" -isystem "$J/deps/src" -I"$L/release/tests" -I"$L/release/tests/fixtures" "$d/contact.cpp" "${libs[@]}" -ldl -o "$b/contact_$p"
    "$b/contact_$p" "$i/lib/libD6Build.so.2" "$o/contact_$p.csv"
done
for p in scalar simd;do
    lib="$t/$p/install"
    c++ -std=c++17 -O2 -ffp-contract=off -Dd6x_query=d6h_query -I"$A/cache-boundary-v2" -I"$lib/include" "$d/admission.cpp" -L"$lib/lib" -lD6History -ldl -Wl,-rpath,"$lib/lib" -o "$b/worker_$p"
    "$b/worker_$p" "$lib/lib/libD6Prep.so.1.0.0" "$o/views_$p.csv" "$o/masks_$p.csv" "$o/rollback_$p.csv"
done
cmp "$o/masks_scalar.csv" "$o/masks_simd.csv"
cmp "$o/rollback_scalar.csv" "$o/rollback_simd.csv"
echo 'EDGE MATCH 32 rollback trials 128 retries 192 original frames 12 role probes'
