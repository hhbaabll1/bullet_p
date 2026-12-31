#!/usr/bin/env bash
set -euo pipefail
R=$1 W=$2 L=$3
n=$(basename "$L")
A=/home/ai/wangky/physics/D6Adapter
test ! -e "$L/install"
mkdir "$L/install" "$L/mapping" "$L/mapping/base"
cp -a "$W/tree/install/." "$L/install/"
cp "$W/tree/mapping/base/libD6Build.so.2.0.0" "$L/mapping/base/"
for p in float double;do
    cp "$L/$p/libD6BuildHost_$p.a" "$L/install/lib/"
done
(cd "$L/install";find . -type f -print0|sort -z|xargs -0 sha256sum) > "$R/$n/install.sha256"
rc=0
bash "$A/acceptance-v2/numeric/run.sh" "$R/$n/numeric" "$L/numeric" "$L" >"$R/$n/numeric.log" 2>&1 || rc=$?
echo "$rc" >"$R/$n/numeric.rc"
for f in summary.json rows.csv comparisons.csv phase-deltas.csv {double,float}.{rows,csv,phase.csv,legacy.csv} source.{csv,phase.csv} sdk.{rows,csv};do
  cmp "$R/numeric/$f" "$R/$n/numeric/$f"
  echo "$f exact"
done
(cd "$L/install";sha256sum -c --quiet "$R/$n/install.sha256")
