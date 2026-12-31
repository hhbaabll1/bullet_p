#!/usr/bin/env bash
set -eu -o pipefail
cd "$A"
test "$Z" = "$A/host-cost-pgs-v2"
test "$(realpath "$O")" = "$A/results/d6-host-cost-step21-pgs-20261222-01/final"
test ! -e "$O/SHA256SUMS"
test ! -e "$Z/SOURCE.sha256"
for f in "$Z"/*.sh;do bash -n "$f";done
(cd "$L/release/install";sha256sum --quiet -c "$O/baseline.sha256")
sha256sum --quiet -c "$O/inputs.sha256"
cmp "$Z/run.py" performance-v2/routes/run.py
cmp "$Z/fixture.cpp" performance-v2/routes/fixture.cpp
(cd "$A/host-cost-v2";sha256sum --quiet -c SOURCE.sha256)
(cd "$R21";sha256sum --quiet -c SHA256SUMS)
python3 -B "$Z/gate.py" "$O" --emit
(cd "$Z";find . -type f ! -path ./SOURCE.sha256 -print0 |LC_ALL=C sort -z|xargs -0 sha256sum >SOURCE.sha256)
(cd "$O";find . -type f ! -path ./SHA256SUMS -print0 |LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$Z/gate.py" "$O"
sha256sum "$Z/SOURCE.sha256" "$O/SHA256SUMS" "$O"/D6HostCost21-PGS-linux-x86_64.tar.gz
wc -l "$Z/SOURCE.sha256" "$O/SHA256SUMS";du -sh "$J/.." "$O"
