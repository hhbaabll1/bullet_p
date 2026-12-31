#!/usr/bin/env bash
set -eu -o pipefail
umask 077
ulimit -c 0
export LC_ALL=C.UTF-8 GIT_OPTIONAL_LOCKS=0 PYTHONDONTWRITEBYTECODE=1 PATH="$HOME/.local/bin:$PATH"
S=$(cd "$(dirname "$0")";pwd -P)
A=$(dirname "$S")
cd "$A"
test "$A" = /home/ai/wangky/physics/D6Adapter
(cd "$S";sha256sum --quiet -c SOURCE.sha256)
tag=d6-cache-step17-$(date +%Y%m%d-%H%M%S)-$$
export A S W="$A/build/$tag" R="$A/results/$tag"
export V="$A/build/d6-contact-step16-20261221-01" M="$A/build/d6-motion-step15-20261221-01"
export P="$A/results/d6-fp64-step13-20261221-01"
export U="$A/build/d6-param-step14-20261221-01/qualification/normal/install"
mkdir "$W" "$R" "$W/tmp"
export TMPDIR="$W/tmp" TMP="$W/tmp" TEMP="$W/tmp"
echo "$R"
python3 -B special-contact-v2/gate.py results/d6-contact-step16-20261221-01 >"$R/prev.log"
bash verify-current.sh --full >"$R/before.log" 2>&1
for p in scalar17 simd checked;do bash "$S/all.sh" "$p";done
bash "$S/compat.sh"
bash "$S/host.sh"
bash "$S/package.sh"
bash route-validation-v2/four.sh "$W" "$R" four "$V/release/install" >"$R/four.log" 2>&1 || { tail -6 "$R/four.log";exit 1; }
for f in frames events; do cmp "$P/four_tree/$f.csv" "$R/four/$f.csv";done
cat "$R/four.log"
bash verify-current.sh --quick >"$R/after.log" 2>&1 || { tail -3 "$R/after.log";exit 1; }
tail -2 "$R/after.log"
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
