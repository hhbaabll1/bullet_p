#!/usr/bin/env bash
set -euo pipefail
src="$Z/orig"; b="$W/orig"; res="$R/orig"
mkdir -p "$b" "$res"
export LC_ALL=C.UTF-8
unset LD_PRELOAD
I=${I:-"$L/release/install"}
sha256sum "$src"/{worker.cpp,run.sh,report.py} "$A"/tests/{corpus,edges}.hpp "$A/parameters-v2/domain.hpp" "$I/lib/libD6Build.so.2" >"$res/inputs.sha256"
for mode in scalar simd;do
  root="$L/$mode/install"
  lib="$root/lib"
  out="$res/$mode"
  mkdir -p "$out"
  sha256sum "$lib/libD6Prep.so.1.0.0" "$lib/libD6Original.so" >>"$res/inputs.sha256"
  c++ -std=c++17 -O2 -ffp-contract=off -I"$root/include" -I"$I/include" -I"$A/tests" -I"$A/parameters-v2" "$src/worker.cpp" -L"$lib" -lD6Original -ldl -Wl,-rpath,"$lib" -o "$b/test-$mode" >"$out/compile.log" 2>&1 || { head -16 "$out/compile.log";exit 1; }
  (cd "$out"; LD_LIBRARY_PATH="$lib" "$b/test-$mode" "$lib/libD6Prep.so.1.0.0" "$I/lib/libD6Build.so.2" >run.log 2>&1 || { tail -10 run.log;tail -1 cases.csv;exit 1; }; tail -5 run.log; python3 -B "$src/report.py")
done
sha256sum -c --quiet "$res/inputs.sha256"
