#!/usr/bin/env bash
set -eu -o pipefail
cd "$A"
variant=$1
if [[ $variant == old ]];then dir=$L/release;else dir=$J/$variant;fi
I=$dir/install
mkdir -p "$O/$variant-api" "$J/client-$variant"
for p in float double;do
  flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -pthread)
  if [[ $p == double ]];then flags+=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);else flags+=(-DD6_HOST_BYTES=4);fi
  if [[ $variant == trace ]];then flags+=(-DHC_TRACE);fi
  if [[ $variant == san ]];then flags+=(-O1 -g1 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -fno-pie -no-pie);fi
  flags+=(-isystem "$I/include" -isystem "$I/host/include" -isystem "$J/deps/src" -I"$L/release/tests/fixtures")
  libs=("$I/lib/libD6BuildHost_$p.a" "$I/host/lib/$p/libBulletDynamics.a" "$I/host/lib/$p/libBulletCollision.a" "$J/deps/build/native-complex-20261215/$p/src/LinearMath/libLinearMath.a" -ldl)
  files=("$Z/transition.cpp")
  if [[ $variant != trace ]];then files+=("$A/host-hooks-v1/tests/rotation.cpp" "$A/host-hooks-v1/example/main.cpp" "$A/host-hooks-v1/tests/edit.cpp");fi
  for src in "${files[@]}";do
    name="$p-$(basename "$src" .cpp)"
    exe="$J/client-$variant/$name"
    if ! c++ "${flags[@]}" "$src" "${libs[@]}" -o "$exe" >"$O/$variant-api/$name.log" 2>&1;then tail -10 "$O/$variant-api/$name.log";exit 1;fi
    ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 "$exe" "$I/lib/libD6Build.so.2" >"$O/$variant-api/$name.csv"
    tail -1 "$O/$variant-api/$name.csv"
    if [[ $variant != old ]];then cmp "$O/old-api/$name.csv" "$O/$variant-api/$name.csv";fi
  done
done
