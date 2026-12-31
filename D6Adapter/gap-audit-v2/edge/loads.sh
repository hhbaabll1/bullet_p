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
    c++ "${flags[@]}" -isystem "$i/include" -isystem "$i/host/include" -isystem "$J/deps/src" "$d/loads.cpp" "${libs[@]}" -ldl -o "$b/loads_$p"
    "$b/loads_$p" "$i/lib/libD6Build.so.2" "$o/loads_rows_$p.csv" "$o/loads_state_$p.csv"
done
for p in scalar simd;do
    lib="$t/$p/install"
    c++ -std=c++17 -O2 -ffp-contract=off -Dd6x_query=d6h_query -DORIGINAL22 -I"$lib/include" "$d/loads.cpp" -L"$lib/lib" -lD6History -ldl -Wl,-rpath,"$lib/lib" -o "$b/loads_$p"
    "$b/loads_$p" "$lib/lib/libD6Prep.so.1.0.0" "$o/loads_rows_$p.csv" "$o/loads_state_$p.csv"
done
python3 "$d/loads.py" "$o"
