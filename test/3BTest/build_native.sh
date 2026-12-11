#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
BUILD="${BULLET_BUILD_DIR:-$HERE/build_bullet_cpp}"

# Build this repository's native C++ Bullet Robotics API, with PyBullet disabled.
cmake -S "$REPO" -B "$BUILD" \
  -DBUILD_SHARED_LIBS=ON \
  -DBUILD_EXTRAS=ON \
  -DBUILD_PYBULLET=OFF \
  -DBUILD_UNIT_TESTS=OFF \
  -DBUILD_BULLET2_DEMOS=OFF
cmake --build "$BUILD" --target BulletRobotics -j "$(nproc)"

g++ -std=c++17 -O2 \
  -I"$REPO/src" -I"$REPO/examples" -I"$REPO/examples/SharedMemory" \
  "$HERE/test_bullet_native.cpp" \
  -L"$BUILD/Extras/BulletRobotics" -L"$BUILD/src/LinearMath" \
  -Wl,-rpath,"$BUILD/Extras/BulletRobotics" \
  -Wl,-rpath,"$BUILD/src/LinearMath" \
  -lBulletRobotics -lLinearMath -o "$HERE/test_bullet_native"
echo "Built $HERE/test_bullet_native"
