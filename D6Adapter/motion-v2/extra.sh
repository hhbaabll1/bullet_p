#!/usr/bin/env bash
set -euo pipefail
r=$R/extra
mkdir "$r"
c++ -std=c++17 -O3 -ffp-contract=off "$A/parameters-v2/original14.cpp" -I"$A/original-v2/tests" -I"$W/simd/install/include" -isystem "$A/../D6/physx/include" -L"$W/simd/install/lib" -lD6Original -Wl,-rpath,"$W/simd/install/lib" -o "$W/extra14"
"$W/extra14" "$W/simd/install/lib/libD6Prep.so.1.0.0" >"$r/d6u.log" 2>&1 || { tail -5 "$r/d6u.log";exit 1; }
tail -1 "$r/d6u.log"
bash "$A/performance-v2/ipctest/run.sh" "$r/loads" "$W/extra-loads" "$W/simd/install" release >"$r/loads.log" 2>&1 || { tail -4 "$r/loads.log"; exit 1; }
tail -1 "$r/loads.log"
