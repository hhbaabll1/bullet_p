#!/usr/bin/env bash
# Run the four integration routes with the matched 22.5 provider and host.
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd "$here"
sha256sum --check SHA256SUMS
out="$(mktemp -d "${TMPDIR:-/tmp}/d6-check-22.5.XXXXXXXX")"
echo "Working directory  $out"
tar -xzf D6Adapter-Order22.5-linux-x86_64.tar.gz -C "$out"
cd "$out/D6Adapter-Order22.5"
unset D6_ORDER_OFF
sha256sum --quiet --check SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
ctest --test-dir build --no-tests=error --output-on-failure
python3 -B check.py build
printf 'Verified SDK  %s\nResults  %s/build\n' "$PWD" "$PWD"
