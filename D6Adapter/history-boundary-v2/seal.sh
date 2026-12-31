#!/usr/bin/env bash
set -euo pipefail
s=$(cd "$(dirname "$0")";pwd -P)
r=$(cd "$1";pwd -P)
[[ $r == "$(dirname "$s")/results/d6-history-step19-"* && ! -e "$r/SHA256SUMS" ]]
python3 -B "$s/gate.py" "$r" --emit
(cd "$r";find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS)
python3 -B "$s/gate.py" "$r"
wc -l "$s/SOURCE.sha256" "$r/SHA256SUMS"
sha256sum "$s/SOURCE.sha256" "$r/SHA256SUMS"
