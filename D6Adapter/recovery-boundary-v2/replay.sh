#!/usr/bin/env bash
# Extract the distribution first. Use a new output directory on every call.
set -eu -o pipefail
D=$(cd "$(dirname "$0")";pwd -P)
(cd "$D";sha256sum --quiet -c SDK.sha256)
mkdir "$1";dest=$(cd "$1";pwd -P)
i="$D/release/install"
cmake -S "$D/tests" -B "$dest/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$i" -DEVIDENCE="$dest/observed" -DPROVIDER="$i/lib/libD6Build.so.2" > "$dest/configure.log" 2>&1 || { tail -12 "$dest/configure.log";exit 1; }
cmake --build "$dest/build" -j4 >"$dest/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error ' "$dest/build.log"|head -10;exit 1; }
ctest --test-dir "$dest/build" --output-on-failure -j2 >"$dest/ctest.log" 2>&1 || { grep -A2 -E 'Failed|Exception' "$dest/ctest.log"|head -17;exit 1; }
tail -4 "$dest/ctest.log"
for bytes in 4 8; do
  echo '#include <d6lr/host.h>' | cc -std=c11 -Werror -Wall -x c -DD6_HOST_BYTES=$bytes -I"$i/include" -fsyntax-only -
done
for f in "$D"/expected/*.csv;do cmp "$f" "$dest/observed/$(basename "$f")";done
for p in scalar simd;do
  if [[ $p == simd && ${D6LR_SCALAR_ONLY:-0} == 1 ]]; then continue; fi
  lib="$D/$p/lib"
  c++ -std=c++17 -O2 -ffp-contract=off "$D/worker/original18.cpp" -I"$D/$p/include" -L"$lib" -lD6Original -ldl -Wl,-rpath,"$lib" -o "$dest/original_$p"
  LD_LIBRARY_PATH="$lib" "$dest/original_$p" "$lib/libD6Prep.so.1.0.0" "$dest/$p.csv" normal
  cmp "$D/worker/$p.csv" "$dest/$p.csv"
done
echo 'SDK PASS host=40 ABI=4,8 exact-replay=6'
