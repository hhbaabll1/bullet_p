#!/usr/bin/env bash
set -euo pipefail
W=$1 R=$2 name=$3
S=$(cd "$(dirname "$0")";pwd -P)
I=${4:-"$W/final/install"}
test -f "$I/lib/libD6Build.so.2"
mkdir "$R/$name" "$W/$name"
cd "$R/$name"
cmake -S "$S" -B "$W/$name" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$I" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON >configure.log 2>&1
cmake --build "$W/$name" --parallel 2 >build.log 2>&1 || { tail -30 build.log;exit 2; }
cp "$W/$name/compile_commands.json" .
"$W/$name/four" "$I/lib/libD6Build.so.2" frames.csv events.csv
