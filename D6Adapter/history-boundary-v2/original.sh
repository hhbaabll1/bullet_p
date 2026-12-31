#!/usr/bin/env bash
set -eu -o pipefail
p=$1
d=$W/$p
o=$R/$p
args=()
if [[ $p == checked ]];then
  export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
  args+=(-R '^(HistoryUserScene|HistoryGuards|HistoryReductionDiagnostics|HistoryCertificate)$')
fi
rc=0
ctest --test-dir "$d" -j3 --output-on-failure "${args[@]}" --output-junit "$o/results.xml" >"$o/ctest.log" 2>&1 || rc=$?
echo "$rc" >"$o/ctest.exit"
tail -10 "$o/ctest.log"
cp -r "$d/evidence" "$o/"
nm -D --defined-only "$d/libD6History.so" >"$o/exports.log"
readelf -d "$d/libD6History.so" >"$o/links.log"
if [[ $p != checked ]];then
    mkdir -p "$o/benchmark"
    "$d/suites/newton/NewtonBenchmark" --output-directory "$o/benchmark" >"$o/benchmark.log" 2>&1
    grep '^failures=' "$o/benchmark.log"
    grep -q '^failures=0' "$o/benchmark.log"
    grep -E '^(status|fallback),' "$o/evidence/domain/direct.log"
fi
# Keep the upstream assertion and raw CTest status. gate.py checks its exact identity and inputs.
