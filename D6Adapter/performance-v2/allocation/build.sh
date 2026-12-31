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
sha256sum "$src" "$S/count.cpp" "$S/build.sh" >driver.sha256
python3 -B - "$src" <<'PY'
from pathlib import Path
import sys
text=Path(sys.argv[1]).read_text()
before='        int result=0;'
after='        ns[frame]=std::chrono::'
if text.count(before)!=1 or text.count(after)!=1:
    raise ValueError('step anchors changed')
step=text.split(before)[1].split(after)[0]
if not all(step.count(s)==1 for s in ('host.step(', 'phases.step(', 'w.stepSimulation(')):
    raise ValueError('step scope changed')
text=text.replace(before,before+'\n        alloc_begin();')
text=text.replace(after,'        alloc_end(sample,frame);\n'+after)
Path('instrumented.cpp').write_text('void alloc_begin(); void alloc_end(int,int);\n'+text)
PY
sha256sum instrumented.cpp >>driver.sha256
c++ -std=c++17 -O3 -DNDEBUG -c "$S/count.cpp" -o count.o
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
      -isystem "$I/include" -isystem "$I/host/include" -isystem "$P/src" -DCLIENT instrumented.cpp count.o \
      '-Wl,--export-dynamic-symbol=_Zn*' '-Wl,--export-dynamic-symbol=_Zd*' "${libs[@]}" -ldl -o "$which-$p"
    nm -D --defined-only "$which-$p" >"$which-$p.nm"
    grep -E ' T _Znwm$' "$which-$p.nm"
    grep -E ' T _Znam$' "$which-$p.nm"
  done
done
sha256sum -- *-float *-double *.plugin >executables.sha256
sha256sum --quiet -c inputs.sha256
