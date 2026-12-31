#!/usr/bin/env bash
set -euo pipefail
unset LD_LIBRARY_PATH LD_PRELOAD
tag=${1:-package}
X=$W/$tag; P=$R/$tag; Y=$X/D6Motion
mkdir "$X" "$P" "$Y"
mkdir -p "$Y/motion/include/"{d6adapter,d6y} "$Y/motion/lib" "$Y/example"
cp -a "$U" "$Y/scalar"
cp -a "$W/simd/install" "$Y/simd"
cp -a "$W/qual01/libD6Motion.so"* "$Y/motion/lib/"
cp "$A/include/d6adapter/prep.h" "$Y/motion/include/d6adapter/"
cp "$S/motion.h" "$Y/motion/include/d6y/"
cp "$S/USAGE.md" "$Y/README.md"
cp "$A/parameters-v2/abi14.c" "$S/demo.c" "$Y/example/"
cp "$S/consumer.cmake" "$Y/example/CMakeLists.txt"
(
 cd "$Y"
 find . -type l -printf '%p -> %l\n'|LC_ALL=C sort >SYMLINKS
 find . -type f ! -name SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS
)
cd "$P"
file=D6Motion-linux-x86_64-step15.tar.gz
tar czf "$file" -C "$X" D6Motion
sha256sum "$file" >archive.sha256
sha256sum -c archive.sha256
mkdir "$X/clean test"
cd "$X/clean test"
tar xzf "$P/$file"
cd D6Motion
sha256sum -c --quiet SHA256SUMS
find . -type l -printf '%p -> %l\n'|LC_ALL=C sort|cmp SYMLINKS -
cmake -S example -B demo-build -DCMAKE_BUILD_TYPE=Release
cmake --build demo-build -j3
for f in demo original_scalar original_simd;do
 ldd "demo-build/$f" > "$P/$f.ldd"
 grep -F "$PWD/" "$P/$f.ldd"
 if grep -E 'not found|/physics/D6/|/physics/bullet_p/' "$P/$f.ldd";then exit 1;fi
done
ctest --test-dir demo-build -V --no-tests=error --output-junit "$P/consumer.xml" | tee "$P/consumer.log"
echo "RELOCATION PASS"
cat "$P/archive.sha256"
