#!/bin/bash
set -euo pipefail
umask 077
pkg=D6Adapter-Coupled22.3
target=$W/package/$pkg
mkdir -p "$target/release" "$target/example" "$W/relocated test"
cp -a "$W/release/install" "$target/release/"
cp "$S/CMakeLists.txt" "$S/USAGE.md" "$target/"
python3 - "$W/release/budget/fixture.cpp" "$target/example/coupled.cpp" <<'PY'
from pathlib import Path
import sys
s=Path(sys.argv[1]).read_text()
s=s.replace('if(std::getenv("D6_ENABLE_BLOCK"))guard.emplace(w);','guard.emplace(w);')
at='auto a=guard->counts;'
assert s.count(at)==1
s=s.replace(at,at+'''
        if(route==3){
            REQUIRE(a.blocks==unsigned(N*Frames*(1+(policy==Restart))));
            REQUIRE(a.restores==a.siRows && a.siRows==2*a.blocks && a.tgsRows==a.blocks);
            REQUIRE(a.steps==Frames && a.positionVisits==4*Frames && a.velocityVisits==2*Frames);
            REQUIRE(stats.peakX<=1e-4 && stats.gap<=1e-4 && stats.peakV<=5e-3);
            REQUIRE(checks==N*Frames && worst<=1.e-5);
        }''')
Path(sys.argv[2]).write_text(s)
PY
cp -a "$J/deps" "$target/deps"
(cd "$target";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
archive="$R/$pkg-linux-x86_64.tar.gz"
tar -C "$W/package" -czf "$archive" "$pkg"
tar -C "$W/relocated test" -xzf "$archive"
cd "$W/relocated test/$pkg"
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure --no-tests=error -V --output-junit "$R/relocated.xml"
sha256sum "$archive"
