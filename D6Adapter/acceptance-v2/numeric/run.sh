#!/usr/bin/env bash
set -euo pipefail
umask 077
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
unset LD_LIBRARY_PATH LD_PRELOAD
ulimit -c 0
src=$(cd "$(dirname "$0")"; pwd -P)
R=$1 W=$2 T=$3
P=/home/ai/wangky/physics
A="$P/D6Adapter"
D="$P/D6"
S="$P/PhysX/physx"
t="$A/tests"
F="$A/build/step01-20261215-122702-3tByYx/d6"
N="$A/results/step13-20261215-094250Z-verified/numeric"
I="$T/install"
plugin="$I/lib/libD6Build.so.2"
[[ $R == "$A/results/"* && $W == "$A/build/"* && $T == "$A/build/"* ]]
mkdir "$R" "$W"
cd "$R"
export TMPDIR="$W"
exec 4>commands.log
BASH_XTRACEFD=4
set -x
cmp "$plugin" "$T/mapping/base/libD6Build.so.2.0.0"
git -C "$S" rev-parse HEAD >sdk.commit
cp "$S/version.txt" sdk.version
grep -qx 7845321d31fa3619917ebe127ab5e08e73de0bdb sdk.commit
grep -qx 5.6.1.51c1f783 sdk.version
flags=(-std=c++11 -DNDEBUG -Wall -Wextra -Werror -O3 -ffp-contract=off)
sdk=("$S"/bin/linux.x86_64/release/libPhysX{Extensions,,Common,PvdSDK,Foundation,Cooking}_static_64.a)
defs=(-DDISABLE_CUDA_PHYSX -DPX_PHYSX_STATIC_LIB -DPX_PUBLIC_RELEASE=1 -DPX_SUPPORT_OMNI_PVD=0 -DPX_SUPPORT_PVD=0 -fno-rtti)
for d in include source/{common/include,common/src,geomutils/include,geomutils/src,physxextensions/src,physx/src,pvd/include};do defs+=(-isystem "$S/$d");done
libs=("$F/bridge/libPhysXPrepBridge.a" "$F/bullet3/src/BulletDynamics/libBulletDynamics.a" "$F/bullet3/src/BulletCollision/libBulletCollision.a" "$F/bullet3/src/LinearMath/libLinearMath.a")
sha256sum "${sdk[@]}" "$S/source/physxextensions/src/ExtD6Joint.cpp" "${libs[@]}" "$plugin" "$t"/final_* "$I/lib"/libD6BuildHost_{float,double}.a "$I/host/lib/"{float,double}/libBulletDynamics.a "$N"/{sdk.csv,sdk.rows,source.csv} >inputs.sha256
python3 -B "$src/direct.py" "$t/final_source.cpp" "$W/direct.cpp"
cmake -S "$src" -B "$W" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$I" >configure.log 2>&1
cp "$W"/{direct.cpp,public.cpp,compile_commands.json} .
(
  c++ "${flags[@]}" -std=c++14 "${defs[@]}" "$t/final_sdk.cpp" -Wl,--start-group "${sdk[@]}" -Wl,--end-group -pthread -ldl -o "$W/sdk"
  c++ "${flags[@]}" -Wno-error=maybe-uninitialized -I"$t" -isystem "$D/bullet/PhysX D6" -isystem "$D/physx/include" -isystem "$D/bullet/bullet3-master/src" "$W/direct.cpp" "${libs[@]}" -pthread -o "$W/direct"
  cmake --build "$W" --parallel 5
) >build.log 2>&1
"$W/sdk" >sdk.csv 2>sdk.log
"$W/sdk" raw >sdk.rows 2>sdk.raw.log
"$W/direct" >source.csv 2>source.phase.csv
for f in sdk.csv sdk.rows source.csv; do cmp "$f" "$N/$f"; done
for p in float double;do
    "$W/raw_$p" "$plugin" >"$p.rows" 2>"$p.raw.log"
    "$W/legacy_$p" "$plugin" >"$p.legacy.csv" 2>"$p.legacy.log"
    "$W/live_$p" "$plugin" "$p.phase.csv" >"$p.csv" 2>"$p.log"
done
sha256sum --quiet -c inputs.sha256
sha256sum "$W"/{sdk,direct,{raw,legacy,live}_{float,double}} >executables.sha256
python3 -B "$src/compare.py" "$R" 2>&1 | tee check.log
