#!/usr/bin/env bash
# Reproduce under the retained D6Adapter tree. Never reuse evidence names.
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1
export PATH="$HOME/.local/bin:$PATH"
S=$(cd "$(dirname "$0")";pwd -P)
A=$(dirname "$S")
cd "$A"
test "$A" = /home/ai/wangky/physics/D6Adapter
(cd "$S";sha256sum --quiet -c SOURCE.sha256)
tag=d6-contact-step16-$(date +%Y%m%d-%H%M%S)-$$
W="$A/build/$tag" R="$A/results/$tag"
Q="$A/build/d6-fp64-step13-20261221-01" P="$A/results/d6-fp64-step13-20261221-01"
mkdir "$W" "$R" "$W/tmp"
export W R Q P A S TMPDIR="$W/tmp" TMP="$W/tmp" TEMP="$W/tmp"
echo "$R"
python3 -B motion-v2/gate.py "$A/results/d6-motion-step15-20261221-01" >"$R/prev.log"
bash verify-current.sh --full >"$R/before.log" 2>&1
cp -a "$Q/release/sdk/deps" "$W/deps"
python3 -B "$S/overlay.py" "$W/release" >"$R/release.log" 2>&1
python3 -B "$S/assemble.py" "$W/release/tests"
for p in 4 8;do echo '#include <d6s/host.h>'|cc -x c -std=c11 -Wall -Werror -DD6_HOST_BYTES=$p -I"$W/release/install/include" -fsyntax-only -;echo "C11 ABI $p PASS"; done >"$R/c11.log"
bash "$S/test.sh" "$W/release" "$W/release/install" "$R/normal"
mkdir -p "$W/checked";python3 -B "$S/overlay.py" "$W/checked" --sanitize > "$R/checked.log" 2>&1 || { tail -6 "$R/checked.log"|cut -c1-200;exit 1;};python3 -B "$S/assemble.py" "$W/checked/tests"; bash "$S/test.sh" "$W/checked" "$W/checked/install" "$R/checked" ON
bash route-validation-v2/four.sh "$W" "$R" four_release "$W/release/install" > "$R/four_release.log" 2>&1 || { tail -6 "$R/four_release.log" ;exit 1;};for f in frames events; do cmp "$P/four_tree/$f.csv" "$R/four_release/$f.csv"; done;cat "$R/four_release.log";tail -2 "$R/before.log"; wc -l "$R/four_release/"*.csv
bash verify-current.sh --four >"$R/old-four.log" 2>&1
bash "$S/package.sh" "$W" "$R"
bash verify-current.sh --quick >"$R/after.log" 2>&1
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
