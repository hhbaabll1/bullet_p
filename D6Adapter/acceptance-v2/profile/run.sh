#!/usr/bin/env bash
set -eu
ulimit -c 0
umask 077
R=$1 W=$2
S=$(cd "$(dirname "$0")";pwd -P)
mkdir "$R" "$W"
cmake -S "$S" -B "$W" -DCMAKE_BUILD_TYPE=Release >"$R/configure.log" 2>&1
cmake --build "$W" --target history_domain direct_domain --parallel 5 >"$R/build.log" 2>&1
cp "$W"/{compile_commands.json,worker/history/history.patch} "$R"
rc=0
ctest --test-dir "$W" --output-junit "$R/results.xml" -V -R '^HistoryDomainComparison$' --no-tests=error > "$R/ctest.log" 2>&1 || rc=$?
echo "$rc" > "$R/ctest.exit"
cp -r "$W/evidence/domain" "$R"
grep -E '^(status|fallback),' "$R/domain/external.csv"
exit "$rc"
