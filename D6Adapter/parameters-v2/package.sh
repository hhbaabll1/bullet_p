#!/usr/bin/env bash
set -euo pipefail
unset LD_LIBRARY_PATH LD_PRELOAD
out=$W/package
dst=$out/D6U
mkdir "$out" "$R/package"
cp -a "$W/qualification/normal/install" "$dst"
mkdir "$dst/example"
cp "$S"/{abi14.c,original14.cpp,domain.hpp} "$A/original-v2/tests/lifecycle.cpp" "$dst/example/"
cp "$S/consumer.cmake" "$dst/example/CMakeLists.txt"
cp "$S/USAGE.md" "$dst/README.md"
(
    cd "$dst"
    find . -type l -printf '%p -> %l\n' | LC_ALL=C sort >SYMLINKS
    find . -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
)
archive=$R/package/D6U-linux-x86_64-step14.tar.gz
tar czf "$archive" -C "$out" D6U
cd "$R/package"
sha256sum D6U-linux-x86_64-step14.tar.gz > archive.sha256
sha256sum -c archive.sha256
mkdir "$out/consumer test"
cd "$out/consumer test"
tar xzf "$archive"
(
    cd D6U
    sha256sum -c SHA256SUMS
    find . -type l -printf '%p -> %l\n' | LC_ALL=C sort | cmp SYMLINKS -
    test -x lib/d6-original-fp32
    for f in lib/libD6Original.so.2 lib/d6-original-fp32 lib/libD6Prep.so.1.0.0; do
        ldd "$f"
    done
) > "$R/package/inventory.log"
if grep -Eq 'not found|/physics/(D6/|bullet_p/)' "$R/package/inventory.log";then exit 1;fi
for tag in c11 cpp; do
    args=()
    if [[ $tag == cpp ]];then args+=("-DPHYSX_INCLUDE=$A/../D6/physx/include");fi
    cmake -S D6U/example -B "$tag" -DCMAKE_BUILD_TYPE=Release "${args[@]}"
    cmake --build "$tag" -j2
    ldd "$tag/abi14" | grep -F "$PWD/D6U/lib/libD6Original.so.2"
    ctest --test-dir "$tag" --no-tests=error -V --output-junit "$R/package/$tag.xml" | tee "$R/package/$tag.log"
done
echo 'D6U RELOCATION PASS'
