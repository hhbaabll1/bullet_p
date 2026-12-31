#!/usr/bin/env bash
set -euo pipefail
p=$1
t="$W/$p" src="$W/$p-src" out="$R/$p"
mkdir -p "$out"
if [[ ! -d "$src" ]];then python3 -B "$S/worker.py" "$src" "$p"; fi
options=()
if [[ $p == simd ]];then options+=("-DFROZEN=$A/build/step01-20261215-122702-3tByYx/linux_all");fi
if [[ $p == checked ]];then options+=(-DD6O_SANITIZE=ON);fi
cmake -S "$src" -B "$t" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$t/install" -DD6_ADAPTER_ROOT="$A" "${options[@]}" > "$out/configure.log" 2>&1 || { tail -15 "$out/configure.log";exit 1; }
cmake --build "$t" --parallel 5 > "$out/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error ' "$out/build.log"|cut -c1-260|head -12;exit 1; }
cmake --install "$t" >"$out/install.log"
cp "$src.admission.patch" "$out/"
ctest --test-dir "$t" --output-on-failure --no-tests=error -j2 >"$out/old.log" 2>&1 || { tail -24 "$out/old.log";exit 1; }
tail -4 "$out/old.log"
"$t/oc_basis" "$t/install/lib/libD6Prep.so.1.0.0" "$out/basis.csv" >"$out/basis.log" 2>&1 || { tail -4 "$out/basis.log";exit 1; }
tail -1 "$out/basis.log"
