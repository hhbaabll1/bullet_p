#!/bin/bash
set -euo pipefail
source "$Z/paths.sh"
cd "$A"
r="$W/checkroutes"
mkdir -p "$r"
for k in four_tree four_public2 four_checked;do
 ln -s "$P/$k" "$r/$k"
 cp "$P/$k.log" "$P/$k.rc" "$r/"
done
ln -s "$R/four" "$r/four"
cp "$R/retests/four.log" "$r/four.log"
cmp "$R/four/frames.csv" "$P/four/frames.csv"
cmp "$R/four/events.csv" "$P/four/events.csv"
echo 0 >"$r/four.rc"
python3 -B route-validation-v2/analyze11.py "$r"
cp -a "$r/analysis" "$R/analysis"
for f in "$R"/analysis/*.csv;do cmp "$f" "$P/analysis/$(basename "$f")";done
echo 'FOUR ANALYSIS MATCH'
cp -a "$Q/fixtures" "$W/fixtures"
python3 -B route-validation-v2/controls11.py "$W" "$R" >"$R/controls.log" 2>&1
cmp "$P/controls/orders.csv" "$R/controls/orders.csv"
echo 'ORDER MATCH'
