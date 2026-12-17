#!/usr/bin/env bash
# Independent processes avoid all C++ layout and symbol collisions.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
I=$1
[[ $I =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
P=$(dirname "$A");D="$P/D6";B="$P/bullet_p";S="$P/PhysX/physx"
F="$A/build/step01-20261215-122702-3tByYx/d6"
W="$A/build/$I"; R="$A/results/$I"
[[ $(realpath "$W") == "$W" && $(realpath "$R") == "$R" ]] || exit 2
out="$R/numeric";bin="$W/numeric";mkdir "$out" "$bin"
cd "$out"
export LC_ALL=C TMPDIR="$out" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_PRELOAD LD_LIBRARY_PATH
exec 4>commands.txt
BASH_XTRACEFD=4
set -x
t="$A/tests"
so="$W/install/prep/lib/libD6Prep.so.1.0.0"
flags=(-std=c++11 -DNDEBUG -Wall -Wextra -Werror -O3 -ffp-contract=off)
sdk=("$S"/bin/linux.x86_64/release/libPhysX{Extensions,,Common,PvdSDK,Foundation,Cooking}_static_64.a)
defs=(-DDISABLE_CUDA_PHYSX -DPX_PHYSX_STATIC_LIB -DPX_PUBLIC_RELEASE=1 -DPX_SUPPORT_OMNI_PVD=0 -DPX_SUPPORT_PVD=0 -fno-rtti)
for d in include source/{common/include,common/src,geomutils/include,geomutils/src,physxextensions/src,physx/src,pvd/include};do defs+=(-isystem "$S/$d");done
git -C "$S" rev-parse HEAD >sdk.commit
cp "$S/version.txt" sdk.version
grep -qx 7845321d31fa3619917ebe127ab5e08e73de0bdb sdk.commit
grep -qx 5.6.1.51c1f783 sdk.version
sha256sum "${sdk[@]}" "$S/source/physxextensions/src/ExtD6Joint.cpp" "$F/bridge/libPhysXPrepBridge.a" "$so" "$t"/final_* >inputs.sha256
c++ "${flags[@]}" -std=c++14 "${defs[@]}" "$t/final_sdk.cpp" -Wl,--start-group "${sdk[@]}" -Wl,--end-group -pthread -ldl -Wl,-Map,sdk.map -o "$bin/sdk"
libs=()
bullet(){
    libs=("$1/BulletDynamics/libBulletDynamics.a" "$1/BulletCollision/libBulletCollision.a" "$1/LinearMath/libLinearMath.a")
    sha256sum "${libs[@]}" >>inputs.sha256
}
bullet "$F/bullet3/src"
c++ "${flags[@]}" -Wno-error=maybe-uninitialized -isystem "$D/bullet/PhysX D6" -isystem "$D/physx/include" -isystem "$D/bullet/bullet3-master/src" "$t/final_source.cpp" "$F/bridge/libPhysXPrepBridge.a" "${libs[@]}" -pthread -Wl,-Map,source.map -o "$bin/source"
for m in float double;do
    bullet "$B/build/native-complex-20261215/$m/src"
    opts=(-DD6_HOST_BYTES=4)
    if [[ $m == double ]];then opts=(-DD6_HOST_BYTES=8 -DBT_USE_DOUBLE_PRECISION);fi
    lib="$W/install/$m/lib/d6adapter/$m/libD6Adapter.a"
    sha256sum "$lib" >>inputs.sha256
    c++ "${flags[@]}" "${opts[@]}" -I"$W/install/$m/include" -isystem "$B/src" "$t/final_host.cpp" "$lib" "${libs[@]}" -ldl -pthread -Wl,-Map,"$m.map" -o "$bin/$m"
    c++ "${flags[@]}" "${opts[@]}" -I"$W/install/$m/include" -isystem "$B/src" "$t/final_provider.cpp" "$lib" "${libs[@]}" -ldl -pthread -Wl,-Map,"$m-rows.map" -o "$bin/$m-rows"
done
"$bin/sdk" >sdk.csv
"$bin/sdk" raw >sdk.rows
for m in float double; do "$bin/$m-rows" "$so" >"$m.rows";done
"$bin/source" >source.csv
for m in float double; do "$bin/$m" "$so" >"$m.csv";done
sha256sum -c --quiet inputs.sha256
sha256sum "$bin"/* >executables.sha256
python3 -B "$A/tools/score_numeric.py" "$out"
