#!/usr/bin/env bash
# The installed client locates its paired private worker beside the shared library.
set -euo pipefail
unset LD_LIBRARY_PATH LD_PRELOAD
root=$(cd "$(dirname "$0")" && pwd -P)
cd "$root"
sha256sum --quiet -c SDK.sha256
work=$(mktemp -d "${TMPDIR:-/tmp}/D6HF replay.XXXXXX")
echo "output $work"
for p in scalar simd;do
  base="$root/$p"
  mkdir "$work/$p"
  o="$work/$p"
  src="$base/lib/libD6Prep.so.1.0.0"
  printf '#include <d6hf/fallback.h>\nint main(void){D6HFApiV2 t={0};return (int)t.size;}\n' | cc -std=c11 -x c -I"$base/include" -fsyntax-only -
  for name in check59 edge59 group59 native59;do
    c++ -O2 -std=c++17 -ffp-contract=off -pthread -I"$base/include" "$root/examples/$name.cpp" -L"$base/lib" -lD6History -Wl,-rpath,"$base/lib" -o "$o/$name"
    args=()
    if [[ $name = check59 ]];then args+=("$p");fi
    "$o/$name" "$src" "$o/$name.csv" "${args[@]}"
    cmp "$o/$name.csv" "$base/reference/$name.csv"
  done
  cmake -S "$base/share/d6history/example" -B "$o/build" -DCMAKE_PREFIX_PATH="$base" >"$o/configure.log" 2>&1
  cmake --build "$o/build" >"$o/build.log" 2>&1
  ctest --test-dir "$o/build" --output-on-failure >"$o/test.log" 2>&1
  cmp "$o/build/result.csv" "$base/reference/user.csv"
  "$base/bin/history_example" "$src" "$o/user.csv"
  cmp "$o/user.csv" "$base/reference/user.csv"
  echo "REPLAY $p MATCH"
done
