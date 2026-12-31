#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
D=/home/ai/wangky/physics/D6
F=/home/ai/wangky/physics/D6Adapter/build/step01-20261215-122702-3tByYx/d6
S=$(cd "$(dirname "$0")";pwd -P)
R=$1 W=$2
mkdir -p "$R/features" "$W"
libs=("$F/bridge/libPhysXPrepBridge.a" "$F/bullet3/src/BulletDynamics/libBulletDynamics.a" "$F/bullet3/src/BulletCollision/libBulletCollision.a" "$F/bullet3/src/LinearMath/libLinearMath.a")
exec >"$R/features/probe-build.log" 2>&1
set -x
sha256sum "${libs[@]}" "$S/probe.cpp" "$D/bullet/PhysX D6/btPhysXD6DriveConstraint.h" >"$R/features/probe.sha256"
c++ -std=c++14 -DNDEBUG -O2 -ffp-contract=off -fno-access-control -isystem "$D/bullet/PhysX D6" -isystem "$D/physx/include" -isystem "$D/bullet/bullet3-master/src" "$S/probe.cpp" -Wl,--start-group "${libs[@]}" -Wl,--end-group -pthread -ldl -o "$W/feature-probe"
"$W/feature-probe" >"$R/features/probe.log"
sha256sum -c "$R/features/probe.sha256"
