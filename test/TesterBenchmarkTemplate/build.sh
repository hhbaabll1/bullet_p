#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
CMAKE="${CMAKE_EXECUTABLE:-/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake}"
BUILD="$HERE/build_bullet"
PHYSX_ROOT="${PHYSX_SOURCE_ROOT:-/home/ai/wangky/physics/PhysX}/physx"
PHYSX_LIB="$PHYSX_ROOT/bin/linux.x86_64/release"

echo "[1/3] Configuring & building bullet_p core static libraries (Double + Scene PCM)..."
"$CMAKE" -S "$REPO" -B "$BUILD" \
  -DCMAKE_BUILD_TYPE=Release \
  -DUSE_DOUBLE_PRECISION=ON \
  -DBUILD_PHYSX_SCENE_GEOMETRY=ON \
  -DBUILD_UNIT_TESTS=OFF \
  -DBUILD_BULLET3=OFF \
  -DBUILD_EXTRAS=OFF \
  -DBUILD_PYBULLET=OFF \
  -DBUILD_BULLET2_DEMOS=OFF \
  -DBUILD_OPENGL3_DEMOS=OFF \
  -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF > "$HERE/configure.log"

"$CMAKE" --build "$BUILD" --target BulletDynamics BulletCollision LinearMath -j8 2>&1 | tee "$HERE/build.log"

echo "[2/3] Compiling bench_abcd_bullet_p (runs Group 1 Bullet PGS / Group 6 Full TGS / Group 7 Hybrid)..."
g++ -std=c++11 -O3 -DNDEBUG -DBT_USE_DOUBLE_PRECISION \
  -I"$HERE" -I"$REPO/src" \
  "$HERE/bench_abcd_bullet_p.cpp" \
  "$BUILD/src/BulletDynamics/libBulletDynamics.a" \
  "$BUILD/src/BulletCollision/libBulletCollision.a" \
  "$BUILD/src/LinearMath/libLinearMath.a" \
  -o "$HERE/bench_abcd_bullet_p"

if [[ -f "$PHYSX_LIB/libPhysX_static_64.a" ]]; then
  echo "[3/3] Compiling bench_abcd_physx_native (runs Group 2 PhysX PGS / Group 3 PhysX TGS)..."
  g++ -std=c++17 -O3 -DNDEBUG \
    -I"$PHYSX_ROOT/include" \
    "$HERE/bench_abcd_physx_native.cpp" \
    "$PHYSX_LIB/libPhysXExtensions_static_64.a" \
    "$PHYSX_LIB/libPhysXCooking_static_64.a" \
    "$PHYSX_LIB/libPhysX_static_64.a" \
    "$PHYSX_LIB/libPhysXCommon_static_64.a" \
    "$PHYSX_LIB/libPhysXPvdSDK_static_64.a" \
    "$PHYSX_LIB/libPhysXFoundation_static_64.a" \
    -lpthread -ldl \
    -o "$HERE/bench_abcd_physx_native"
else
  echo "[3/3] Skipping bench_abcd_physx_native (PhysX static libs not found at $PHYSX_LIB)."
fi

echo "Build complete. Run ./run_example.sh to generate CSV trajectories."
