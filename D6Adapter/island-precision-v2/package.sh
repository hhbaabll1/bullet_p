#!/bin/bash
set -euo pipefail
# Reuse the prior relocation test with the new application, SDK and examples.
mkdir -p "$W/pkgsrc/example"
cp "$S1/tests/"*.cpp "$W/pkgsrc/example/"
cp "$S/island.cpp" "$W/pkgsrc/example/"
cp "$S/USAGE.md" "$W/pkgsrc/"
sed 's/project(RHS22/project(Island22/;s/paired peer spin)/paired peer spin island)/' "$S1/CMakeLists.txt" >"$W/pkgsrc/CMakeLists.txt"
sed -e 's/RHS22.1/Island22.2/g' -e 's|"$S/tests/|"$S/example/|' -e '/^sha256sum "\$archive"/i cmp "build/island.csv" "$R/accepted/example-release/island_double.csv"' "$S1/package.sh" >"$W/pkgsrc/relocate.sh"
S=$W/pkgsrc bash "$W/pkgsrc/relocate.sh"
