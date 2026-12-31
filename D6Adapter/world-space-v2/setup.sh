#!/bin/bash
set -euo pipefail
test ! -e "$W/release"
ln -s "$BASE/deps" "$W/deps"
for k in release san;do
    mkdir "$W/$k"
    cp -a "$BASE/$k/install" "$W/$k/"
    mkdir "$W/$k/install/include/d6space"
    cp "$S/origin.hpp" "$W/$k/install/include/d6space/"
    (cd "$BASE/$k/install";find . -type f -print0|LC_ALL=C sort -z|xargs -0 sha256sum) >"$R/$k-base.sha256"
    (cd "$W/$k/install";sha256sum --quiet -c "$R/$k-base.sha256")
done
bash "$F4/four.sh" "$W" "$R" original "$W/release/install" >"$R/original.log" 2>&1
for file in events frames;do cmp "$R/original/$file.csv" "$R22/four/$file.csv";done
echo 'Unmodified reference trajectory and events MATCH'
