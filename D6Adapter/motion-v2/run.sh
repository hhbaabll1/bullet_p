#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
export S=$(cd "$(dirname "$0")" && pwd -P)
export A=$(dirname "$S")
cd "$A"
export H="$A/results/d6-external-v2-step19-20261219-0319" U="$A/build/d6-param-step14-20261221-01/qualification/normal/install"
export LC_ALL=C.UTF-8 PATH="$HOME/.local/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_LIBRARY_PATH LD_PRELOAD PYTHONOPTIMIZE
tag=${1:-$(date +%Y%m%d-%H%M%S)}
[[ $tag =~ ^[a-zA-Z0-9_-]+$ ]]
export W="$A/build/d6-motion-step15-$tag" R="$A/results/d6-motion-step15-$tag"
[[ ! -e $W && ! -e $R ]]
(cd "$S"; sha256sum --quiet -c SOURCE.sha256)
mkdir "$W" "$R" "$W/tmp"
export TMPDIR=$W/tmp TMP=$W/tmp TEMP=$W/tmp
echo "$R"
python3 -B parameters-v2/gate.py "$A/results/d6-param-step14-20261221-01" >"$R/prev.log"
bash verify-current.sh --full >"$R/before.log" 2>&1
bash "$S/simd.sh" >"$R/simd.log" 2>&1
for t in scalar03 simd02;do
 (
    if [[ $t == simd02 ]];then export U=$W/simd/install;fi
    python3 -B "$S/build.py" "$t" nearoriginal native55
    for a in nearoriginal native55;do
        "$W/$t/$a" "$U/lib/libD6Prep.so.1.0.0" >"$R/$t/$a.log" 2>&1
    done
 )
done
bash "$S/extra.sh"
python3 -B "$S/build.py" control01 control >"$R/control01.log" 2>&1
for f in "$W"/control01/{sdk,checked-sdk}-*trajectory;do
    k=$(basename "$f")
    flag=--early
    if [[ "$f" == *Immediate* ]];then flag=--states;fi
    "$f" "$flag" >"$R/control01/$k$flag.out" 2>"$R/control01/$k$flag.err"
done
bash "$S/oracle.sh"
export ASAN_OPTIONS=halt_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
for t in qual01 san03;do
    python3 -B "$S/build.py" "$t" lib replay continuous nearstrict
    "$W/$t/replay" "$H/sdk/prepared-failures.csv" >"$R/$t/replay.log" 2>&1
    "$W/$t/nearstrict" >"$R/$t/nearstrict.log" 2>&1
    "$W/$t/continuous" >"$R/$t/continuous.log" 2>&1
done
bash "$S/package.sh" >"$R/package.log" 2>&1
bash verify-current.sh --four >"$R/four.log" 2>&1
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
