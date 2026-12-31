#!/usr/bin/env bash
set -eu -o pipefail
p=$1
t=$W/$p
dst=$R/$p/checks
mkdir -p "$dst"
profile=scalar
if [[ $p = simd ]];then profile=simd;fi
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
provider="$A/build/step13-20261215-094250Z-verified/install/prep/lib/libD6Prep.so.1.0.0"
rc=0
for test in edge59 fault59 check59 native59 group59;do
    args=()
    if [[ $test = check59 ]];then args+=("$profile");fi
    lib=$t
    if [[ $test = fault59 ]];then lib=$t/fault;fi
    LD_LIBRARY_PATH="$lib" "$t/$test" "$provider" "$dst/$test.csv" "${args[@]}" > "$dst/$test.log" 2>&1 || { rc=1; tail -1 "$dst/$test.csv"; }
    head -5 "$dst/$test.log"
done
exit $rc
