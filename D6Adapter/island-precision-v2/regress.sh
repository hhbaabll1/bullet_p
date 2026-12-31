#!/bin/bash
set -euo pipefail
export W=$W/accepted R=$R/accepted
export TMPDIR=$W/tmp TEMP=$W/tmp TMP=$W/tmp
test -f "$R/build-release/changes.json"
python3 -B "$S/build.py" san >"$R/build-san.log" 2>&1
echo "san built"
for k in release san;do
 S="$S1" bash "$S1/tests.sh" "$k" "tests-$k" free peer paired spin >"$R/tests-$k.log" 2>&1
 for f in "$R/tests-$k/"*.csv;do cmp "$f" "$R1/accepted/tests-$k/$(basename "$f")";done
 echo "$k 22.1 unchanged"
done
python3 -B "$S1/bench.py" suite full >"$R/suite.log" 2>&1
for v in native source32 host64 mixed64 rhs32;do
 for f in double.csv double.phase.csv summary.json;do cmp "$R/suite/$v/$f" "$R1/accepted/suite/$v/$f";done
done
echo "22.1 phase results identical"
python3 -B "$Z22/relink.py" "$T" "$W/release" "$W/relink" "$R/relink" >"$R/relink.log" 2>&1
echo "legacy relink done"
J=$W I=$W/release/install Z=$Z22 bash "$Z22/host.sh" params cache four release san >"$R/regression.log" 2>&1
echo "existing clients and four routes passed"
