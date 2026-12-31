#!/usr/bin/env bash
set -eu -o pipefail
dst="$W/package"
mkdir "$dst" "$dst/consumer" "$dst/reference"
for p in scalar17 simd;do
  cp -a "$W/$p/install" "$dst/$p"
  test ! -e "$dst/$p/lib/seed-fault"
  test -e "$dst/$p/include/d6oc/cache.h"
  mkdir "$dst/reference/$p"
  cp "$R/$p"/{basis,normal}.csv "$dst/reference/$p/"
done
cp "$S"/{example.c,public.cpp} "$A/cache-v2/tests/basis.cpp" "$dst/consumer/"
cp "$S/consumer.cmake" "$dst/consumer/CMakeLists.txt"
cp "$S"/{USAGE.md,HANDOFF.md,replay.sh} "$dst/"
(cd "$dst";find . -type f ! -name SDK.sha256 -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SDK.sha256)
bundle="$R/D6OC-Linux-x86_64.tar.gz"
tar -C "$dst" -czf "$bundle" .
where="$W/relocated sdk"
mkdir "$where"
tar -C "$where" -xzf "$bundle"
bash "$where/replay.sh" scalar17 simd >"$R/relocated.log" 2>&1 || { tail -18 "$R/relocated.log";exit 1; }
grep 'MATCH' "$R/relocated.log"
sha256sum "$bundle"
