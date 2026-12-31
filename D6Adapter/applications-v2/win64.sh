#!/usr/bin/env bash
set -euo pipefail
export PATH="$W/tools/usr/bin:$PATH"
c=x86_64-w64-mingw32
python3 -B "$S/compat.py"

  cmake -S "$S/win" -B "$W/win64" -DCMAKE_SYSTEM_NAME=Windows -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=$c-gcc-posix -DCMAKE_CXX_COMPILER=$c-g++-posix -DCMAKE_RC_COMPILER=$c-windres -DCMAKE_FIND_ROOT_PATH="$W/tools/usr/x86_64-w64-mingw32" -DD6="$A/../D6" -DPHYSX_ROOT="$W/physx" -DMICRODUCK_STAGE2_DATA_DIR="$R/inputs/model" -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG -include initializer_list -include immintrin.h -DBT_USE_SSE -DBT_NO_SIMD_OPERATOR_OVERLOADS -DBT_ALLOW_SSE4 -msse4.1 -mfma -mxsave" -DCMAKE_C_FLAGS_RELEASE="-O2 -DNDEBUG" >"$R/win64.configure" 2>&1 || { tail -22 "$R/win64.configure";exit 1;}
$c-g++-posix -std=c++17 -DNDEBUG -include immintrin.h -msse4.1 -I"$W/physx/include" -c "$S/abi.cpp" -o "$W/abi.obj" >"$R/abi.log" 2>&1 || { tail -8 "$R/abi.log";exit 1; }
echo 'PASS x64 native row, padded transform, mass scale and vector constants align=16' >>"$R/abi.log"
cmake --build "$W/win64" -j8 -- -k > "$R/win64.build" 2>&1 || { grep -E 'error:|undefined reference|Error [0-9]' "$R/win64.build" | head -16|cut -c1-240;exit 1;}
ls "$W/win64/bin"|wc -l
