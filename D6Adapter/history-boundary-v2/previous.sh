#!/usr/bin/env bash
set -eu -o pipefail
p=$1
t="$W/$p"
lib="$t/install"
o="$R/$p"
c++ -std=c++17 -ffp-contract=off -Dd6x_query=d6h_query -I"$A/cache-boundary-v2" -I"$lib/include" "$A/recovery-boundary-v2/original18.cpp" -L"$lib/lib" -lD6History -ldl -Wl,-rpath,"$lib/lib" -o "$t/original18"
tmp=$(mktemp -d "$t/lifecycle.XXXXXX")
"$t/original18" "$lib/lib/libD6Prep.so.1.0.0" "$tmp/normal.csv" normal >"$o/original18.log"
if [[ -e "$o/original18.csv" ]];then cmp "$tmp/normal.csv" "$o/original18.csv";else cp "$tmp/normal.csv" "$o/original18.csv";fi
cmp "$A/results/d6-recovery-step18-20261221-01/accepted/$p/final/normal.csv" "$o/original18.csv"
tail -2 "$o/original18.log"
