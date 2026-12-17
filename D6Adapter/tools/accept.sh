#!/usr/bin/env bash
# From the adapter checkout. All build, test, install and evidence paths are external.
set -eu -o pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
F="$A/results/step01-20261215-122702-3tByYx"
I=${D6_RUN:-step13-$(date +%Y%m%d-%H%M%S)-$$}
[[ "$I" =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
C=${D6_CMAKE_BIN:-/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin}
R="$A/results/$I";W="$A/build/$I"
for p in "$A/build" "$A/results" "$R" "$W"; do
    [[ "$(realpath -m "$p")" == "$p" ]] || exit 2
    mkdir -p "$p"
done
echo "output=$R"
if [[ -e "$R/guard.log" || -e "$W/prep" ]];then echo 'Choose a fresh run id' >&2;exit 2;fi
date -Iseconds > "$R/started.txt"
export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1
export PYTHONDONTWRITEBYTECODE=1 TMPDIR="$R/tmp"
mkdir -p "$TMPDIR"
cd "$R"
unset LD_LIBRARY_PATH LD_PRELOAD
bash "$F/runner/verify.sh" --quick |tee guard.log
grep -q 'Verification passed' guard.log
cd "$A"
build(){
 local tag="$1"; shift
 local out="$R/$tag" dir="$W/$tag"
 mkdir -p "$out"
 local cfg=("$C/cmake" -S "$A" -B "$dir" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/install/$tag" "$@")
 printf '%q ' "${cfg[@]}" >"$out/command.txt"
 "${cfg[@]}" >"$out/configure.log" 2>&1 || { tail -14 "$out/configure.log";return 1; }
 "$C/cmake" --build "$dir" -j6 >"$out/build.log" 2>&1 || { grep -m8 -E 'error:|undefined reference' "$out/build.log" || tail -12 "$out/build.log";return 1; }
 "$C/cmake" --install "$dir" >"$out/install.log" 2>&1
 "$C/ctest" --test-dir "$dir" --no-tests=error --output-on-failure -V --output-junit "$out/results.xml" >"$out/test.log" 2>&1 || { grep -E 'Failed|:[0-9]+: |row_equivalence:|[0-9]+: [0-9]+:|row_kind_mask|EXCEPTION|case [0-9]:' "$out/test.log" |tail -14;return 1; }
 echo "$tag $(grep -m1 'tests passed' "$out/test.log")"
}
ref="$A/build/$(basename "$F")/d6/bridge/libPhysXPrepBridge.a"
build prep -DD6_REFERENCE_ARCHIVE="$ref" -DD6_BUILD_ADAPTER=OFF -DD6_BUILD_EXAMPLES=OFF -DBULLET_P_ROOT="$W/absent-bullet"
so="$W/install/prep/lib/libD6Prep.so.1.0.0"
test -f "$so"
for m in float double;do
 build "$m" -DD6_BUILD_PREP=OFF -DD6_ROOT="$W/absent-d6" -DD6_TEST_PLUGIN="$so" -DD6_PRECISION="$m"
 build "off-$m" -DD6_BUILD_ADAPTER=OFF -DD6_BUILD_PREP=OFF -DD6_ROOT="$W/absent-d6" -DD6_PRECISION="$m"
done
build combined
build sanitize -DD6_PRECISION=double -DD6_SANITIZE=ON

python3 -B "$A/tools/check_rows.py" "$I" |tee "$R/raw.log"
python3 -B "$A/tools/check_pgs.py" "$I" |tee "$R/pgs.log"
python3 -B "$A/tools/check_tgs.py" "$I" |tee "$R/tgs.log"
python3 -B "$A/tools/check_three.py" "$I" |tee "$R/three.log"
python3 -B "$A/tools/check_state.py" "$I" |tee "$R/state.log"
bash "$A/tools/check_advanced.sh" "$I" |tee "$R/advanced.log"
bash "$A/tools/check_complex.sh" "$I" |tee "$R/complex.log"
python3 -B "$A/tools/audit.py" "$I" "$C" |tee "$R/audit.log"
bash "$F/runner/verify.sh" --quick |tee "$R/after.log"
date -Iseconds > "$R/finished.txt"
echo "PASS $I"

