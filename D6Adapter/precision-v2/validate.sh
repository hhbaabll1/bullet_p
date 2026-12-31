#!/usr/bin/env bash
# Requires a fresh successful test.sh ... "$W/final" normal run.
set -euo pipefail
R=$1 W=$2
N=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
T="$A/build/d6-external-v2-step21-20261219-0428"
S="$A/results/d6-external-v2-step21-20261219-0428"
export PATH="$HOME/.local/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8
unset LD_LIBRARY_PATH LD_PRELOAD CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH LIBRARY_PATH CMAKE_PREFIX_PATH
umask 077
cd "$R"
(cd "$N";sha256sum -c --quiet SOURCE.sha256)
(cd "$W/final/install";sha256sum -c --quiet "$R/final/install.sha256")
python3 -B "$N/matrix41.py" "$W/final/install" "$R/matrix" >matrix.log 2>&1
rc=0
bash "$A/acceptance-v2/numeric/run.sh" "$R/numeric" "$W/numeric" "$W/final" >numeric.log 2>&1 || rc=$?
echo "$rc" >numeric.rc
# The source comparison intentionally stays red at this stage.
test "$rc" = 1
cp "$S/review/numerics.sha256" baseline.sha256
sha256sum -c baseline.sha256 >baseline.log
cp -a "$T/measure" "$W/measure"
mkdir "$R/public2"
python3 -B "$A/performance-v2/transfer/public.py" "$W/final" "$W/measure" "$W/public2" -mstringop-strategy=libcall >"$R/public2/build.log" 2>&1
# Step 20's checker expects a subdirectory named tree.
ln -s final "$W/tree"
bash "$A/performance-v2/transfer/check.sh" "$R" "$W" "$W/public2" >public2.log 2>&1
(cd "$R/public2";sha256sum -c "$R/baseline.sha256";test "$(cat numeric.rc)" = 1) >>public2.log
python3 -B "$N/sdk.py" "$R" "$W" "$T/stage-pack1/sdk" >package.log 2>&1
mkdir "$W/relocated sdk"
tar -xzf "$R/D6Adapter-precision-Linux-x86_64.tar.gz" -C "$W/relocated sdk"
bash "$W/relocated sdk/sdk/verify.sh" "$W/consumer" >consumer.log 2>&1
cp "$W/consumer"/{tree,public2}.{xml,tests.log} "$R"
(cd "$W/final/install";sha256sum -c --quiet "$R/final/install.sha256")
echo "PASS compatibility, not numerical equivalence. Inspect numeric/summary.json."
