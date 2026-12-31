#!/usr/bin/env bash
set -euo pipefail
W=$1 R=$2
A=$(realpath "$W/../..")
tag=d6-external-v2-step19-20261219-0319
src="$A/build/$tag/history/install"
old="$A/results/$tag/history"
D="$W/history relocated"
mkdir "$D" "$R"
cp "$old/install.sha256" "$R/"
(cd "$src";sha256sum --quiet -c "$R/install.sha256")
tar -C "$src/.." -czf "$R/install.tar.gz" install
tar -C "$D" -xzf "$R/install.tar.gz"
(cd "$D/install";sha256sum --quiet -c "$R/install.sha256")
cmake -S "$D/install/share/d6history/example" -B "$D/use" -DCMAKE_BUILD_TYPE=Release -DD6History_DIR="$D/install/lib/cmake/D6History" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
cmake --build "$D/use" -j2
ctest --test-dir "$D/use" --output-on-failure --output-junit "$R/consumer.xml"
cp "$D/use/result.csv" "$R/consumer.csv"
cmp "$old/install.csv" "$R/consumer.csv"
echo HISTORY_RELOCATED
