#!/usr/bin/env bash
set -euo pipefail
umask 077
R="$1"
W="$2"
A=/home/ai/wangky/physics
mkdir "$R" "$W"
src=$W/input/physx
mkdir "$W/input"
repo=$A/PhysX
test "$(git -C "$repo" rev-parse HEAD)" = 7845321d31fa3619917ebe127ab5e08e73de0bdb
git -C "$repo" archive HEAD physx/{source,include,compiler/public,version.txt,pvdruntime,buildtools} | tar -xf - -C "$W/input"
(cd "$src";find include source compiler/public -type f -print0|sort -z|xargs -0 sha256sum) > "$R/sources.sha256"
(cd "$repo/physx";sha256sum --quiet -c "$R/sources.sha256")
cmake -S "$src/compiler/public" -B "$W/cmake" -DCMAKE_BUILD_TYPE=checked -DTARGET_BUILD_PLATFORM=linux -DPX_OUTPUT_ARCH=x86 -DPX_GENERATE_STATIC_LIBRARIES=ON -DPX_BUILDPVDRUNTIME=OFF -DPX_BUILDSNIPPETS=OFF -DPHYSX_ROOT_DIR="$src" -DPX_OUTPUT_BIN_DIR="$src" -DPX_OUTPUT_LIB_DIR="$src" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON > "$R/configure.log" 2>&1
cp "$W/cmake/CMakeCache.txt" "$W/cmake/compile_commands.json" "$R/"
cmake --build "$W/cmake" --parallel 12 --target PhysXExtensions PhysXCooking PhysXPvdSDK PhysX PhysXCommon PhysXFoundation > "$R/build.log" 2>&1
(cd "$src";sha256sum --quiet -c "$R/sources.sha256";sha256sum bin/linux.x86_64/checked/*.a) >"$R/built.sha256"
cat "$R/built.sha256"
