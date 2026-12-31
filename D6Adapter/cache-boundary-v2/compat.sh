#!/usr/bin/env bash
set -eu -o pipefail
for p in scalar17 simd;do
  t="$W/$p" o="$R/$p" lib="$W/$p/install/lib"
  a=scalar03
  if [[ "$p" == simd ]];then a=simd02;fi
  c++ -std=c++17 -O3 -ffp-contract=off "$A/parameters-v2/original14.cpp" -I"$A/original-v2/tests" -I"$t/install/include" -isystem "$A/../D6/physx/include" -L"$lib" -lD6Original -Wl,-rpath,"$lib" -o "$t/param14"
  "$t/param14" "$lib/libD6Prep.so.1.0.0" > "$o/param14.log" 2>&1
  tail -1 "$o/param14.log"
  for x in native55 nearoriginal;do
    file="$M/$a/$x"
    LD_LIBRARY_PATH="$lib" ldd "$file" > "$o/$x.link"
    grep -F "$lib/libD6Original.so" "$o/$x.link"
    LD_LIBRARY_PATH="$lib" "$file" "$lib/libD6Prep.so.1.0.0" >"$o/$x.log" 2>&1 || { tail -4 "$o/$x.log";exit 1; }
    tail -1 "$o/$x.log"
  done
  bash "$A/performance-v2/ipctest/run.sh" "$o/loads" "$t/loads" "$t/install" release >"$o/loads.log" 2>&1 || { tail -4 "$o/loads.log"; exit 1; }
  tail -1 "$o/loads.log"
done
