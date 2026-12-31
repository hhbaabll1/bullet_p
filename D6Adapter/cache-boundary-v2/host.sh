#!/usr/bin/env bash
set -eu -o pipefail
o="$R/${1:-host}" b="$W/host"
mkdir "$o"
i="$V/release/install"
cmake -S "$S" -B "$b" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$i" -DFIXTURES="$V/release/tests/fixtures" >"$o/configure.log" 2>&1
cmake --build "$b" --parallel 4 >"$o/build.log" 2>&1 || { grep 'error:' "$o/build.log"|head -8;exit 1; }
for p in float double;do
 for f in fp7routes fp7phase host17;do
    "$b/${f}_$p" "$i/lib/libD6Build.so.2" "$o/${f}_$p.csv" 2>&1 |tee "$o/${f}_$p.log"
 done
done
