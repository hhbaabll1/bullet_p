#!/usr/bin/env bash
set -euo pipefail
umask 077
pkg=D6Adapter-RHS22.1
target=$W/package/$pkg
mkdir -p "$target/release" "$target/example" "$W/relocated test"
cp -a "$W/accepted/release/install" "$target/release/"
cp -a "$S/tests/"*.cpp "$target/example/"
cp "$S/CMakeLists.txt" "$S/USAGE.md" "$target/"
cp -a "$J/deps" "$target/deps"
for b in float double;do
 cmp "$J/deps/build/native-complex-20261215/$b/src/LinearMath/libLinearMath.a" "$target/deps/build/native-complex-20261215/$b/src/LinearMath/libLinearMath.a"
done
(cd "$target";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
archive="$R/$pkg-linux-x86_64.tar.gz"
tar -C "$W/package" -czf "$archive" "$pkg"
tar -C "$W/relocated test" -xzf "$archive"
cd "$W/relocated test/$pkg"
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure --no-tests=error
for name in free paired peer spin; do
    cmp "build/$name.csv" "$R/accepted/tests-release/$name"_double.csv
done
sha256sum "$archive"
echo 'relocated examples match'
