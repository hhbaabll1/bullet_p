#!/usr/bin/env bash
set -eu -o pipefail
dst="$W/bundle"
mkdir "$dst" "$dst/release" "$dst/worker" "$dst/expected"
cp -a "$W/release/install" "$dst/release/"
cp -a "$W/release/tests" "$dst/"
# Use the matching private collision archives only.
mkdir "$dst/deps"
tar -C "$W/deps" --exclude=libBulletCollision.a -cf - . | tar -C "$dst/deps" -xf -
for p in scalar simd; do
    cp -a "$W/$p/install" "$dst/$p"
    cp "$R/$p/final/normal.csv" "$dst/worker/$p.csv"
done
cp "$S"/original18.cpp cache-boundary-v2/public.cpp "$dst/worker/"
cp "$R/final-release/"{ccd18,islands18,atomic18}_{float,double}.csv "$dst/expected/"
cp "$S"/{replay.sh,HANDOFF.md,USAGE.md} "$dst/"
(cd "$dst";find . -type f ! -name SDK.sha256 -print0|LC_ALL=C sort -z|xargs -0 sha256sum > SDK.sha256)
tar -czf "$R/D6LR-Linux-x86_64.tar.gz" -C "$dst" .
dest="$W/relocated sdk"
mkdir "$dest"
tar -xzf "$R/D6LR-Linux-x86_64.tar.gz" -C "$dest"
bash "$dest/replay.sh" "$W/new consumer" >"$R/relocated.log" 2>&1 || { tail -14 "$R/relocated.log";exit 1; }
tail -4 "$R/relocated.log"
