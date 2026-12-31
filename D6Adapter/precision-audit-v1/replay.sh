#!/usr/bin/env bash
# Fresh evidence directory. No production install, no source-tree mutation.
set -euo pipefail
Z=$(cd "$(dirname "$(realpath "$0")")";pwd -P)
cd /home/ai/wangky/physics
A=$PWD/D6Adapter;S=$A/results/d6-external-v2-step21-20261219-0428;T=$A/build/d6-external-v2-step21-20261219-0428;P=$A/performance-v2;M=$A/results/d6-external-v2-step20-20261219-0346;B=$A/build/d6-external-v2-step20-20261219-0346/release;F=$A/build/step01-20261215-122702-3tByYx;D="$PWD/D6/bullet/PhysX D6";export PATH=$HOME/.local/bin:$PATH;
export GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH CPATH CPLUS_INCLUDE_PATH C_INCLUDE_PATH D6_ANALYTIC_FROZEN PYTHONOPTIMIZE
umask 077
ulimit -c 0
tag=d6-fp64-audit-01-03-rerun-$(date +%Y%m%d-%H%M%S)-$$
R=$A/results/$tag
W=$A/build/$tag
mkdir "$R" "$W"
cd "$R"
echo "$R"
(cd "$Z";sha256sum --quiet -c SOURCE.sha256)
step(){
 local id=$1 rc=0
 shift
 "$@" >"$R/$id.log" 2>&1 || rc=$?
 echo "$rc" >"$R/$id.rc"
 echo "$id $rc"
 return "$rc"
}
step before bash "$A/delivery-v2/tools/check.sh" before
(
 set -eu
 cmp before.git "$S/final.git";grep -q '^MATCH bullet_p' before.log;grep -q '^MATCH D6' before.log
(cd "$A/delivery-v2" && sha256sum --quiet -c SOURCE.sha256)
(cd "$S" && sha256sum --quiet -c delivery.sha256 && sha256sum --quiet -c review/numerics.sha256)
for p in "$B/fixed" "$B/pressure/bin";do sed "s|$B/original/install/lib/|$T/batch/install/lib/|g" "$p/inputs.sha256" |sha256sum --quiet -c -;done
sha256sum --quiet -c "$S/numeric/executables.sha256";echo 'ALL HASHES MATCH INCLUDING MOVED LIBS'
) >pinned.log 2>&1
echo 0 >pinned.rc
step freeze1 python3 -B "$Z/freeze.py" "$W" "$R"
step analytic python3 -B "$Z/analytic.py" "$W" "$R"
step tr1 python3 -B "$Z/trace.py" "$W" "$R"
step stage1 python3 -B "$Z/stage.py" "$W" "$R"
step micro3 python3 -B "$Z/micro.py" "$W" "$R"
step large1 python3 -B "$Z/large.py" "$W" "$R"
step early1 python3 -B "$Z/early.py" "$W" "$R"
(
 set -eu
 bash "$A/delivery-v2/tools/check.sh" after
cmp after.git "$S/final.git"
sha256sum --quiet -c "$R/freeze/pinned.sha256"
for manifest in "$R"/freeze/*resolved.sha256 "$R"/freeze/numeric-*.sha256; do sha256sum --quiet -c "$manifest"; done
(cd "$A/delivery-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$S";sha256sum --quiet -c delivery.sha256 && sha256sum --quiet -c review/numerics.sha256)
echo 'AFTER SOURCE AND BINARY HASHES OK'
) >after.log 2>&1
echo 0 >after.rc
step audit python3 -B "$Z/audit.py" "$R" "$R/audit"
python3 -B "$Z/bundle.py" "$R"
