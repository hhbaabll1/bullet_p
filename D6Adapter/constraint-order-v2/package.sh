#!/bin/bash
set -euo pipefail
pkg=D6Adapter-Order22.5
d="$W/package/$pkg"
mkdir -p "$d/release" "$W/unpacked sdk"
cp -a "$W/release/install" "$d/release/"
cp -a "$J/deps" "$d/deps"
cp "$W/consumer/"*.cpp "$W/consumer/CMakeLists.txt" "$S/USAGE.md" "$S/check.py" "$d/"
cp "$W/release/install/include/d6order/scope.hpp" "$R/scope.hpp"
(cd "$d";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
tar -C "$W/package" -czf "$R/$pkg-linux-x86_64.tar.gz" "$pkg"
tar -C "$W/unpacked sdk" -xzf "$R/$pkg-linux-x86_64.tar.gz"
cd "$W/unpacked sdk/$pkg"
sha256sum --quiet -c SHA256SUMS
unset D6_ORDER_OFF LD_LIBRARY_PATH LD_PRELOAD CMAKE_PREFIX_PATH
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build --parallel 3
ctest --test-dir build --no-tests=error --output-on-failure -V --output-junit "$R/relocated.xml"
python3 -B check.py build
cp build/compile_commands.json "$R/four_public2-commands.json"
for name in four far order4 order16;do
    target=$R/four_public2
    if [[ $name != four ]];then target=$R/$name-four_public2;fi
    mkdir -p "$target"
    for f in frames events;do cp "build/$name-$f.csv" "$target/$f.csv";done
    cp build/Testing/Temporary/LastTest.log "$target.log"
    echo 0 >"$target.rc"
done
sha256sum "$R/$pkg-linux-x86_64.tar.gz"
