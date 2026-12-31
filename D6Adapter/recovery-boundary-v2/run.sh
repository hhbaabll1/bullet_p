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
tag=d6-recovery-step18-$(date +%Y%m%d-%H%M%S)-$$
export A S W="$A/build/$tag" R="$A/results/$tag"
export Q="$A/build/d6-fp64-step13-20261221-01" K="$A/build/d6-cache-step17-20261221-01"
export V="$A/build/d6-contact-step16-20261221-01" M="$A/build/d6-motion-step15-20261221-01"
export P="$A/results/d6-fp64-step13-20261221-01"
export U="$A/build/d6-param-step14-20261221-01/qualification/normal/install"
mkdir "$W" "$R" "$W/tmp"
export TMPDIR="$W/tmp" TMP="$W/tmp" TEMP="$W/tmp"
echo "$R"
python3 -B cache-boundary-v2/gate.py results/d6-cache-step17-20261221-01 >"$R/prev.log"
bash verify-current.sh --full >"$R/before.log" 2>&1
cp -a "$Q/release/sdk/deps" "$W/deps"
for p in scalar simd checked;do
  bash "$S/worker-build.sh" "$p"
  bash "$S/original.sh" "$p"
  bash "$S/group.sh" "$p" topology
  export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
  t="$W/$p";o="$R/$p"
  "$t/oc_rect" "$t/cert-only/d6-original-fp32" "$o/rect.csv" 2>&1 |tee "$o/rect.log"
  bash cache-boundary-v2/pair.sh "$p" 2>&1|tee "$o/paired.log"
  bash cache-boundary-v2/public.sh "$p" 2>&1|tee "$o/public.log"
done
for p in release san;do
  python3 -B "$S/host.py" "$W/$p" >"$R/$p.log" 2>&1
  cp "$W/$p/host.patch" "$R/$p.patch"
  bash "$S/test.sh" "$p"
done
bash route-validation-v2/four.sh "$W" "$R" four18 "$W/release/install" >"$R/four18.log" 2>&1 || { tail -6 "$R/four18.log";exit 1; }
for f in frames events; do cmp "$P/four_tree/$f.csv" "$R/four18/$f.csv";done
cat "$R/four18.log"
bash verify-current.sh --quick >"$R/after.log" 2>&1
bash "$S/seal.sh"
export R="$R/accepted"
python3 -B "$S/gate.py" "$R" --emit
(cd "$R";find . -type f ! -path ./SHA256SUMS -print0|LC_ALL=C sort -z|xargs -0 sha256sum >SHA256SUMS)
python3 -B "$S/gate.py" "$R"
