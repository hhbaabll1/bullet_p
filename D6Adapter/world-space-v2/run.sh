#!/bin/bash
set -euo pipefail
name=$1
prefix=$W/release/install
build=$W/client-$name
flags=(-DCMAKE_BUILD_TYPE=Release)
case $name in
  four) ;;
  four_tree) prefix=$W/san/install; flags+=(-DSANITIZE=ON);;
  four_checked) flags=(-DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS);;
  *) exit 2;;
esac
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
cmake -S "$W/consumer" -B "$build" -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "${flags[@]}" >"$R/config-$name.log" 2>&1
cmake --build "$build" --parallel 3 >"$R/build-$name.log" 2>&1 || { grep -m6 'error:' "$R/build-$name.log" || tail -10 "$R/build-$name.log";exit 2; }
cp "$build/compile_commands.json" "$R/$name-commands.json"
for p in float double;do "$build/contract_$p" |tee "$R/$name-$p.log";done
for test in four far;do
    d="$R/$name"
    if [[ $test = far ]];then d="$R/far-$name";fi
    mkdir -p "$d"
    "$build/$test" "$prefix/lib/libD6Build.so.2" "$d/frames.csv" "$d/events.csv" >"$d.log" 2>&1 || { tail -8 "$d.log";exit 1; }
    echo 0 >"$d.rc"
    cat "$d.log"
done
