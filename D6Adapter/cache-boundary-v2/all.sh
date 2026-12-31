#!/usr/bin/env bash
set -eu -o pipefail
p=$1
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
bash "$S/build.sh" "$p"
o="$R/$p"
t="$W/$p"
"$t/oc_rect" "$t/cert-only/d6-original-fp32" "$o/rect.csv" 2>&1 |tee "$o/rect.log"
bash "$S/pair.sh" "$p" 2>&1 |tee "$o/paired.log"
bash "$S/public.sh" "$p" 2>&1|tee "$o/public.log"
