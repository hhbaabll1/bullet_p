#!/usr/bin/env bash
# Exercise only installed adapter headers and artifacts in a fresh output directory.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
B="$A/../bullet_p"
I=$1
[[ "$I" =~ ^step(0[3-9]|1[0-3])-[[:alnum:]_-]+$ ]] || exit 2
W="$A/build/$I"
R="$A/results/$I"
[[ "$(realpath "$R")" == "$R" && "$(realpath "$W")" == "$W" ]] || exit 2
out=$(mktemp -d "$R/consumer-XXXXXX")
echo "output=$out"
export TMPDIR="$out"
cd "$out"
for m in float double; do
    inc="$W/install/$m/include"
    lib="$W/install/$m/lib/d6adapter/$m/libD6Adapter.a"
    host="$B/build/native-complex-20261215/$m/src"
    flags=(-DD6_HOST_BYTES=4)
    if [[ $m == double ]];then flags=(-DD6_HOST_BYTES=8 -DBT_USE_DOUBLE_PRECISION);fi
    if [[ $I == step0[56789]-* || $I == step1[0-3]-* ]];then flags+=(-DD6_TEST_REFERENCED);fi
    build=(c++ -O2 -std=c++11 -Wall -Wextra -Werror "${flags[@]}" -I"$inc" -isystem "$B/src"
           "$A/examples/installed.cpp" "$lib"
           "$host/BulletDynamics/libBulletDynamics.a" "$host/BulletCollision/libBulletCollision.a"
           "$host/LinearMath/libLinearMath.a" -ldl -pthread -o "$out/$m")
    printf '%q ' "${build[@]}" > "$m.command"
    "${build[@]}"
    "$out/$m" "$W/install/prep/lib/libD6Prep.so.1.0.0" | tee "$m.log"
    for demo in pgs tgs three checkpoint advanced articulation; do
        if [[ $demo == articulation && $I != step1[123]-* ]];then continue;fi
        if [[ $demo == advanced && $I != step1[0-3]-* ]];then continue;fi
        if [[ $demo == checkpoint && $I != step09-* && $I != step1[0-3]-* ]];then continue;fi
        if [[ $I != step1[0-3]-* && ( $I != step0[6789]-* || ($demo == tgs && $I == step06-*) || ($demo == three && $I != step0[89]-*) ) ]];then continue;fi
        build=(c++ -O2 -std=c++11 -Wall -Wextra -Werror "${flags[@]}" -I"$inc" -isystem "$B/src"
               "$A/examples/$demo.cpp" "$lib"
               "$host/BulletDynamics/libBulletDynamics.a" "$host/BulletCollision/libBulletCollision.a"
               "$host/LinearMath/libLinearMath.a" -ldl -pthread -o "$out/$demo-$m")
        printf '%q ' "${build[@]}" > "$demo-$m.command"
        "${build[@]}"
        if [[ $demo == checkpoint ]]; then
            for op in write read;do
                "$out/$demo-$m" "$W/install/prep/lib/libD6Prep.so.1.0.0" "$op" "$out/$m.d6"
            done | tee "$demo-$m.log"
        else
            "$out/$demo-$m" "$W/install/prep/lib/libD6Prep.so.1.0.0" | tee "$demo-$m.log"
        fi
        cmp "$demo-$m.log" "$R/audit/$m-$demo.log"
    done
done
