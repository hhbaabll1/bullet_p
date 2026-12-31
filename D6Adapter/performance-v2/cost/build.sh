#!/usr/bin/env bash
set -euo pipefail
umask 077
export PATH="$HOME/.local/bin:$PATH" LC_ALL=C
unset LD_LIBRARY_PATH LD_PRELOAD
S=$(cd "$(dirname "$0")";pwd -P)
W=$1
mkdir "$W"
W=$(realpath "$W")
T=$(realpath "$2/install")
B=$(realpath "$3/install")
O=$(realpath "$3/../original/install")
P=/home/ai/wangky/physics
A=$P/D6Adapter
D=$P/D6
F=$A/build/step01-20261215-122702-3tByYx/d6
cd "$W"
exec >"$W/build.log" 2>&1
set -x
printf '%s\n%s\n%s\n' "$O" "$B" "$T" > inputs.txt
arcs=("$F"/{bridge/libPhysXPrepBridge.a,bullet3/src/BulletDynamics/libBulletDynamics.a,bullet3/src/BulletCollision/libBulletCollision.a,bullet3/src/LinearMath/libLinearMath.a})
sha256sum "${arcs[@]}" "$A"/tests/{cost_common.hpp,source_cost.cpp} "$O"/lib/{libD6Original.so.2,libD6Prep.so.1.0.0,d6-original-fp32} "$B"/lib/{libD6Build.so.2,libD6BuildHost_float.a,libD6BuildHost_double.a} "$T"/lib/{libD6Build.so.2,libD6BuildHost_float.a,libD6BuildHost_double.a} >inputs.sha256
opts=(-DNDEBUG -O3 -ffp-contract=off)
c++ -std=c++11 "${opts[@]}" -I"$A/tests" -isystem "$D/bullet/PhysX D6" -isystem "$D/physx/include" -isystem "$D/bullet/bullet3-master/src" "$S/source.cpp" "${arcs[@]}" -pthread -o source
c++ -std=c++17 "${opts[@]}" -I"$O/include" "$S/ipc.cpp" -L"$O/lib" -Wl,-rpath,"$O/lib" -lD6Original -o ipc
for v in before after;do
    i=$B
    if [[ $v == after ]];then i=$T;fi
    cmake -S "$S" -B "$W/$v" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$i"
    cmake --build "$W/$v" --parallel 2
done
sha256sum source ipc {before,after}/cost_{float,double} >bins.sha256
sha256sum -c --quiet inputs.sha256
