#!/bin/bash
set -euo pipefail
cd "$A"
source "$Z/paths.sh"
mkdir -p "$R/verified" "$R/frozen"
cd "$R/verified"
test ! -e checks.tsv
for n in 13 14 15 16 17 18 19 20 21 21pgs; do
 case $n in
  13) s=delivery-precision-v2/offline13.py;d=$P;;
  14) s=parameters-v2/gate.py;d=$P14;;
  15) s=motion-v2/gate.py;d=$P15;;
  16) s=special-contact-v2/gate.py;d=$P16;;
  17) s=cache-boundary-v2/gate.py;d=$P17;;
  18) s=recovery-boundary-v2/gate.py;d=$P18;;
  19) s=history-boundary-v2/gate.py;d=$R19;;
  20) export PYTHONPATH="$A/build/d6-applications-step20-20261222-01/py";s=applications-v2/gate.py;d=$APP;;
  21) unset PYTHONPATH;s=host-cost-v2/gate.py;d=$R21;;
  21pgs) s=host-cost-pgs-v2/gate.py;d=$OLD;;
 esac
 expected=0;flag=()
 case $n in 13|14|15) expected=3;flag=(--strict);;20) expected=2;flag=(--strict);;esac
 code=0
 python3 -B "$A/$s" "$d" "${flag[@]}" >"$n.log" 2>&1 || code=$?
 printf '%s\t%s\t%s\t%s\t%s\n' "$n" "$s" "$d" "$expected" "$code" | tee -a checks.tsv
 tail -3 "$n.log"
 sha256sum "$A/$s" >>inputs.sha256
 case $n in
 13) for f in "$P"/review/{*.csv,summary.json};do if test -e "$R/frozen/$(basename "$f")";then cmp "$f" "$R/frozen/$(basename "$f")";else cp "$f" "$R/frozen/";fi;done;;
 14) cp "$d/C02.csv" "$n.csv";;
 15|16|17|18|19|20) cp "$d/matrix.csv" "$n.csv";;
 21|21pgs) cp "$d/summary.json" "$n.json";cp "$d/performance.csv" "$n.csv";;
 esac
done
cp "$OLD/residual.csv" .
cp "$APP/coverage191.csv" .
cp "$R19/summary.json" 19.json
cp "$APP/summary.json" 20.json
cp "$P/measurement.json" 13.json
sha256sum --quiet -c inputs.sha256
awk -F'\t' '$4!=$5{rc=1}END{exit rc}' checks.tsv
