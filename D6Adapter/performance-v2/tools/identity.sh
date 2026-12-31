#!/usr/bin/env bash
set -euo pipefail
R=$1 W=$2 B=$3
N=/home/ai/wangky/physics/D6Adapter/results/d6-external-v2-step19-20261219-0319/numeric
for t in float double;do
  cmp "$B/install/host/lib/$t/libBulletDynamics.a" "$W/tree/install/host/lib/$t/libBulletDynamics.a"
  cmp "$W/routes/closed-base-$t" "$W/routes/closed-next-$t"
  echo "$t identical BulletDynamics + closed control"
done
cmp "$B/install/lib/libD6Build.so.2" "$W/tree/install/lib/libD6Build.so.2"
echo "provider identical"
for f in summary.json rows.csv comparisons.csv phase-deltas.csv {double,float}.{rows,csv,phase.csv,legacy.csv} source.{csv,phase.csv} sdk.{rows,csv};do
  cmp "$N/$f" "$R/numeric/$f"
  echo "$f exact"
done
for v in host host-san;do grep -F '100% tests passed out of 148' "$R/$v/ctest.log";done
for v in batch batch-san;do grep -F '100% tests passed out of 6' "$R/$v/test.log";done
for v in ipctest ipctest-san;do grep -F 'PASS checks=16682' "$R/$v/test.log";done
(cd "$W/tree/install";sha256sum -c --quiet "$R/host/install.sha256")
(cd "$W/batch/install";sha256sum -c --quiet "$R/batch/install.sha256")
sha256sum "$W"/routes/closed-*{float,double} "$W"/tree/install/{host/lib/*/libBulletDynamics.a,lib/libD6Build*.a,lib/libD6Build.so.2} "$W"/batch/install/lib/{libD6Original.so.2,d6-original-fp32}
