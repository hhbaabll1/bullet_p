#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD
S=$(cd "$(dirname "$0")";pwd -P)
W=$1
P=/home/ai/wangky/physics/bullet_p
mkdir "$W"
exec 4>"$W/commands.log"
BASH_XTRACEFD=4
set -x
cd "$W"
exec >build.log 2>&1
src=$(realpath "$S/../routes/fixture.cpp")
sha256sum "$src" "$S/events.inc" "$S/build.sh" >driver.sha256
python3 -B - "$src" "$S/events.inc" <<'PY'
from pathlib import Path
import sys
s=Path(sys.argv[1]).read_text()
for old,new in [
    (', tgs=route==2||route==4;', '; bool tgs=route==2||route==4;'),
    ('        const auto start=Clock::now();',Path(sys.argv[2]).read_text()+'\n        const auto start=Clock::now();'),
    ('        if(result)throw', '''        if(frame>=Warm)std::fprintf(stderr,"EVENT,%d,%d,%d,%d,%lld,%lld\\n",sample,frame,event,int(tgs),eventNs,ns[frame]);
        if(result)throw''')]:
    if s.count(old)!=1:raise ValueError(old)
    s=s.replace(old,new)
Path('events.cpp').write_text(s)
PY
sha256sum events.cpp >>driver.sha256
for which in base next;do
  if [[ $which == base ]];then T=$3;else T=$2;fi
  I="$(realpath "$T/install")"
  printf '%s\n' "$I/lib/libD6Build.so.2" >"$which.plugin"
  sha256sum "$I/lib/libD6Build.so.2" >>inputs.sha256
  for p in float double;do
    defs=(-DD6_HOST_BYTES=4)
    if [[ $p == double ]];then defs=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);fi
    B=$P/build/native-complex-20261215/$p/src
    libs=("$I/lib/libD6BuildHost_$p.a" "$I/host/lib/$p/libBulletDynamics.a" "$B/BulletCollision/libBulletCollision.a" "$B/LinearMath/libLinearMath.a")
    sha256sum "${libs[@]}" >>inputs.sha256
    c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off "${defs[@]}" -pthread \
      -isystem "$I/include" -isystem "$I/host/include" -isystem "$P/src" -DCLIENT events.cpp \
      "${libs[@]}" -ldl -o "$which-$p"
  done
done
sha256sum -- *-float *-double *.plugin >executables.sha256
sha256sum --quiet -c inputs.sha256
