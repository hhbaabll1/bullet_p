#!/usr/bin/env bash
set -euo pipefail
mkdir "$R/simd"
python3 -B "$A/parameters-v2/overlay.py" "$W/simd-source"
python3 - "$W/simd-source/CMakeLists.txt" "$S/simd.sha256" <<'PY'
import sys,re,pathlib
p=pathlib.Path(sys.argv[1])
c=p.read_text()
for line in pathlib.Path(sys.argv[2]).read_text().splitlines():
    digest,name=line.split()
    c,n=re.subn(r'archive\('+re.escape(name)+r' [0-9a-f]{64}\)',f'archive({name} {digest})',c)
    assert n==1
p.write_text(c)
PY
cat >> "$W/simd-source/CMakeLists.txt" <<'EOF'

# Same floating point options as the pinned Step 19 SIMD control.
target_compile_options(original INTERFACE -includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma)
EOF
cmake -S "$W/simd-source" -B "$W/simd" -DFROZEN="$A/build/step01-20261215-122702-3tByYx/linux_all" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/simd/install" -DD6_ADAPTER_ROOT="$A" >"$R/simd/configure.log"
cmake --build "$W/simd" -j5 >"$R/simd/build.log" 2>&1
cmake --install "$W/simd" >"$R/simd/install.log"
ctest --test-dir "$W/simd" --output-on-failure --no-tests=error -j1 --output-junit "$R/simd/tests.xml"|tee "$R/simd/tests.log"
cp "$W/simd/compile_commands.json" "$R/simd/"
