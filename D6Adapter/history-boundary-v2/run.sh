#!/usr/bin/env bash
# Full rerun creates its own build, evidence and relocated package.
set -euo pipefail
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONOPTIMIZE
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 PATH="$HOME/.local/bin:$PATH"
umask 077
ulimit -c 0
export S=$(cd "$(dirname "$0")";pwd -P)
export A=$(dirname "$S")
test "$A" = /home/ai/wangky/physics/D6Adapter
cd "$A"
(cd "$S"; sha256sum --quiet -c SOURCE.sha256)
id=d6-history-step19-$(date +%Y%m%d-%H%M%S)-$$
export R="$A/results/$id" W="$A/build/$id" L="$A/build/d6-recovery-step18-20261221-01" P="$A/results/d6-fp64-step13-20261221-01"
mkdir "$R" "$W"
mkdir "$W/tmp"
export TMPDIR="$W/tmp" TEMP="$W/tmp" TMP="$W/tmp"
echo "$R"
python3 -B recovery-boundary-v2/gate.py results/d6-recovery-step18-20261221-01/accepted >"$R/prev.log"
bash verify-current.sh --full >"$R/before.log" 2>&1
for p in scalar simd checked;do
    bash "$S/build.sh" "$p"
    cp "$W/$p/CMakeFiles/engine.dir/flags.make" "$R/$p/worker.flags"
    bash "$S/tests.sh" "$p"
    if [[ $p != checked ]];then bash "$S/previous.sh" "$p";fi
    bash "$S/original.sh" "$p"
done
bash "$S/cross.sh"
bash route-validation-v2/four.sh "$W" "$R" four "$L/release/install" >"$R/four.log" 2>&1
for f in frames events;do cmp "$P/four_tree/$f.csv" "$R/four/$f.csv";done
bash "$S/package.sh"
bash verify-current.sh --quick >"$R/after.log" 2>&1
bash "$S/seal.sh" "$R"
