#!/usr/bin/env bash
set -euo pipefail
p=$1
d="$W/$p"
src="$W/$p-src"
o="$R/$p"
mkdir -p "$o"
python3 -B "$S/overlay.py" "$W" "$p"
extra=()
if [[ $p = simd ]];then extra+=("-DFROZEN=$A/build/step01-20261215-122702-3tByYx/linux_all");fi
if [[ $p = checked ]];then extra+=(-DD6O_SANITIZE=ON);fi
cmake -S "$src" -B "$d" -DCMAKE_INSTALL_PREFIX="$d/install" -DCMAKE_BUILD_TYPE=Release -DD6_ADAPTER_ROOT="$A" "${extra[@]}" >"$o/configure.log" 2>&1 || { tail -14 "$o/configure.log";exit 1; }
cp "$W/$p-adapter.patch" "$d/history/history.patch" "$o/"
targets=()
if [[ ${2:-all} == core || $p = checked ]];then
 targets+=(--target engine client fault_engine history_example guards history_domain certificate)
 for n in check59 edge59 fault59 native59 group59;do if [[ -e "$S/$n.cpp" ]];then targets+=("$n");fi;done
fi
cmake --build "$d" -j5 "${targets[@]}" > "$o/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error [0-9]' "$o/build.log"|head -14|cut -c1-255;exit 1; }
tail -2 "$o/build.log"
if [[ ${2:-all} = all && $p != checked ]];then cmake --install "$d" > "$o/install.log";fi
