#!/bin/bash
set -euo pipefail
cd "$W"
mkdir -p "$R/domain"
for p in float double;do
 flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Werror=format -pthread)
 if test "$p" = double;then flags+=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);else flags+=(-DD6_HOST_BYTES=4);fi
 c++ "${flags[@]}" -isystem "$I/include" -isystem "$I/host/include" -isystem "$J/deps/src" -I"$L/release/tests/fixtures" "$Z/domain.cpp" "$I/lib/libD6BuildHost_$p.a" "$I/host/lib/$p/libBulletDynamics.a" "$I/host/lib/$p/libBulletCollision.a" "$J/deps/build/native-complex-20261215/$p/src/LinearMath/libLinearMath.a" -ldl -o "$W/domain_$p"
 "$W/domain_$p" "$I/lib/libD6Build.so.2" "$R/domain/$p.csv"
done
