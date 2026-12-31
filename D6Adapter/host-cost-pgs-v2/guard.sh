#!/usr/bin/env bash
set -euo pipefail
export TMPDIR="$J/tmp"
unset LD_LIBRARY_PATH LD_PRELOAD
cd "$A"
mkdir -p "$O/guard" "$J/guard"
for p in float double;do
    flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -pthread)
    if [[ $p == double ]];then flags+=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);else flags+=(-DD6_HOST_BYTES=4);fi
    for mode in previous profile release san;do
        root=$J/release
        extra=()
        case $mode in
            previous)root=$V21/release;;
            profile)extra+=(-DDIAG "$J/profile/$p/pick.o");;
            san)root=$J/san;extra+=(-O1 -g1 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -fno-pie -no-pie);;
        esac
        if [[ $mode == san && ${1-} == --quick ]];then continue;fi
        I=$root/install
        libs=("$I/host/lib/$p/libBulletDynamics.a" "$I/host/lib/$p/libBulletCollision.a" "$J/deps/build/native-complex-20261215/$p/src/LinearMath/libLinearMath.a")
        exe=$J/guard/$mode-$p
        c++ "${flags[@]}" -isystem "$I/include" -isystem "$I/host/include" -isystem "$J/deps/src" "$Z/guard.cpp" "${extra[@]}" "${libs[@]}" -ldl -o "$exe"
        ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 "$exe" >"$O/guard/$mode-$p.csv"
        cmp "$O/guard/previous-$p.csv" "$O/guard/$mode-$p.csv"
        echo "$p $mode 13x32 MATCH"
    done
done
