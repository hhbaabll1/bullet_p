#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
o=$R/evidence/$1
m=$D/examples/microduck
cp "$R"/bench/oracle/{mujoco-*,replay-mujoco.csv} "$o/bench/"
cp "$R"/bench/full/mujoco-full.csv "$o/full/"
cp "$R"/bench/contact/mujoco-*.csv "$o/contact/"
: >"$o/compare.tsv"
function compare_application {
    local name=$1
    shift
    local rc=0
    python3 -B "$@" >"$o/$name.log" 2>&1 || rc=$?
    printf '%s\t%s\n' "$name" "$rc" >>"$o/compare.tsv"
    if [[ $rc != 0 ]];then tail -3 "$o/$name.log"|cut -c1-195;fi
}
for mode in passive replay servo;do
    compare_application bench-$mode "$m/CompareHd1910Bench.py" --mode "$mode" --directory "$o/bench"
done
compare_application full-compare "$m/CompareFullHd1910.py" --directory "$o/full"
for stage in hinge foot stand;do
    compare_application contact-$stage "$m/CompareContactStages.py" --stage "$stage" --directory "$o/contact"
done
cat "$o/compare.tsv"
