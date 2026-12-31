#!/usr/bin/env bash
set -euo pipefail
U=$1 R=$2
mkdir "$R"
for p in tree public2 batch;do
  prefix="$U/sdk/$p/install"
  b="$U/shipped-$p"
  dir=d6k/example
  if [[ $p == batch ]];then dir=d6original/examples;fi
  cmake -S "$prefix/share/$dir" -B "$b" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
  cmake --build "$b" -j4
  if [[ $p == batch ]];then
    "$b/drive" "$prefix/lib/libD6Prep.so.1.0.0" | tee "$R/batch.txt"
  else
    ctest --test-dir "$b" --output-on-failure --output-junit "$R/$p.xml"
  fi
done
