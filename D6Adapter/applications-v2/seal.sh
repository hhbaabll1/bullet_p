#!/usr/bin/env bash
set -euo pipefail
s=$(cd "$(dirname "$0")";pwd -P)
r=$(cd "$1";pwd -P)
[[ $r == "$(dirname "$s")/results/d6-applications-step20-"* && ! -e "$r/SHA256SUMS" ]]
[[ "$r" == */accepted && ! -e "$s/SOURCE.sha256" ]]
python3 -B "$s/gate.py" "$r" --emit
(cd "$s";find . -type f ! -path ./SOURCE.sha256 -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SOURCE.sha256)
(cd "$r";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
python3 -B "$s/gate.py" "$r"
wc -l "$s/SOURCE.sha256" "$r/SHA256SUMS"
sha256sum "$s/SOURCE.sha256" "$r/SHA256SUMS"
