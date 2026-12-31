#!/usr/bin/env bash
set -euo pipefail
cd "$A"
pkg=$(mktemp -d "$J/pack.XXXXXXXX")
d=$pkg/HostCost21
mkdir -p "$d"/{release,client,expected}
cp -a "$J/release/install" "$d/release/"
cp -a "$J/deps" "$d/"
cp "$Z/consumer.sh" "$d/replay.sh"
cp "$Z"/{transition.cpp,CMakeLists.txt} "$A/host-hooks-v1/tests"/{edit.cpp,rotation.cpp} "$A/host-hooks-v1/example/main.cpp" "$A/route-validation-v2/four.cpp" "$L/release/tests/fixtures/world_fixture.hpp" "$d/client/"
cp "$O"/old-api/*-transition.csv "$d/expected/"
(cd "$O/four";sha256sum frames.csv events.csv) >"$d/expected/four.sha256"
(cd "$d";find . -type f ! -path ./FILES.sha256 -print0|LC_ALL=C sort -z|xargs -0 sha256sum >FILES.sha256)
tar -czf "$O/D6HostCost21-PGS-linux-x86_64.tar.gz" -C "$pkg" HostCost21
tmp=$(mktemp -d "$J/relocated SDK.XXXXXXXX")
tar -xzf "$O/D6HostCost21-PGS-linux-x86_64.tar.gz" -C "$tmp"
unset LD_PRELOAD LD_LIBRARY_PATH CMAKE_PREFIX_PATH
export TMPDIR="$J/tmp"
bash "$tmp/HostCost21/replay.sh"
