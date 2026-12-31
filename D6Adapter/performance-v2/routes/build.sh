#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD
S=$(cd "$(dirname "$0")"; pwd -P)
W=$1
A=/home/ai/wangky/physics/D6Adapter
P="$A/../bullet_p"
mkdir "$W"
exec 4>"$W/commands.log"
BASH_XTRACEFD=4
set -x
cd "$W"
exec >build.log 2>&1
for which in base next;do
  if [[ $which == base ]];then T=$3;else T=$2;fi
  I="$(realpath "$T/install")"
  printf '%s\n' "$I/lib/libD6Build.so.2" >"$which.plugin"
  sha256sum "$I/lib/libD6Build.so.2" >>inputs.sha256
  for p in float double;do
    defs=(-DD6_HOST_BYTES=4)
    if [[ $p == double ]];then defs=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);fi
    flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off "${defs[@]}" -pthread)
    B=$P/build/native-complex-20261215/$p/src
    includes=(-isystem "$I/include" -isystem "$I/host/include" -isystem "$P/src")
    libs=("$I/host/lib/$p/libBulletDynamics.a" "$B/BulletCollision/libBulletCollision.a" "$B/LinearMath/libLinearMath.a")
    sha256sum "$I/lib/libD6BuildHost_$p.a" "${libs[@]}" >>inputs.sha256
    c++ "${flags[@]}" "${includes[@]}" -DCLIENT "$S/fixture.cpp" "$I/lib/libD6BuildHost_$p.a" "${libs[@]}" -ldl -o "$which-$p"
    c++ "${flags[@]}" "${includes[@]}" "$S/fixture.cpp" "${libs[@]}" -ldl -o "closed-$which-$p"
    if [[ $which == base ]];then
      O="$A/build/step01-20261215-122702-3tByYx/host-$p/src"
      stock=("$O/BulletDynamics/libBulletDynamics.a" "$O/BulletCollision/libBulletCollision.a" "$O/LinearMath/libLinearMath.a")
      sha256sum "${stock[@]}" >>inputs.sha256
      c++ "${flags[@]}" -isystem "$P/src" "$S/fixture.cpp" "${stock[@]}" -ldl -o "stock-$p"
    fi
  done
done
for f in closed-* stock-*;do
  nm -C --defined-only "$f" >"$f.sym"
  if grep -Eq 'd6x_host_query|D6BuildHost|d6x::|d6::' "$f.sym";then exit 1;fi
  grep -m1 -F 'btPhysXTgsDynamicsWorld::solveConstraints(' "$f.sym" >>closed.txt || grep -m1 'btPhysXTgsDynamicsWorld::' "$f.sym" >>closed.txt
done
sha256sum "$S/fixture.cpp" >driver.sha256
sha256sum -- *-float *-double >executables.sha256
sha256sum --quiet -c inputs.sha256
