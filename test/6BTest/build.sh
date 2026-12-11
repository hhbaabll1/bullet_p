#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build_bullet"
CMAKE="${CMAKE_EXECUTABLE:-/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake}"
"$CMAKE" -S "$REPO" -B "$BUILD" -DUSE_DOUBLE_PRECISION=ON -DBUILD_SHARED_LIBS=ON -DBUILD_EXTRAS=ON -DBUILD_PYBULLET=OFF -DBUILD_UNIT_TESTS=OFF -DBUILD_BULLET2_DEMOS=OFF > "$HERE/configure.log"
"$CMAKE" --build "$BUILD" --target BulletRobotics -j 8 > "$HERE/build.log" 2>&1
g++ -std=c++17 -O2 -DBT_USE_DOUBLE_PRECISION -I"$REPO/src" -I"$REPO/examples" -I"$REPO/examples/SharedMemory" "$HERE/test_kinova.cpp" -L"$BUILD/Extras/BulletRobotics" -L"$BUILD/src/LinearMath" -Wl,-rpath,"$BUILD/Extras/BulletRobotics" -Wl,-rpath,"$BUILD/src/LinearMath" -lBulletRobotics -lLinearMath -o "$HERE/test_kinova"
