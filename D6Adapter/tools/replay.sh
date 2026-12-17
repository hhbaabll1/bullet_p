#!/usr/bin/env bash
# Run from the extracted evidence archive. No checkout, compiler or installed PhysX required.
set -euo pipefail
umask 077
root=$(cd "$(dirname "$0")/../.." && pwd -P)
cd "$root"
sha256sum --quiet -c SHA256SUMS
if [[ $# -gt 0 ]]; then mkdir -- "$1"; out=$(realpath "$1");else out=$(mktemp -d);fi
echo "output=$out"
exe="$root/linux-x86_64/bin"
so="$root/linux-x86_64/lib/libD6Prep.so.1.0.0"
ref="$root/evidence/numeric"
unset LD_LIBRARY_PATH LD_PRELOAD
cd "$out"
"$exe/prep/c_contract" "$so" >contract.log
"$exe/prep/direct_rows" "$so" >direct.log
"$exe/numeric/sdk" >sdk.csv
"$exe/numeric/sdk" raw >sdk.rows
"$exe/numeric/source" >source.csv
"$exe/reference/original_two_phase" >two-phase.log
for m in float double;do
    "$exe/numeric/$m" "$so" >"$m.csv"
    "$exe/numeric/$m-rows" "$so" >"$m.rows"
    for demo in d6_example pgs-installed tgs-installed three-installed advanced-installed articulation-installed;do
        "$exe/$m/$demo" "$so" >"$m-$demo.log"
    done
    for op in write read;do
        "$exe/$m/checkpoint-installed" "$so" "$op" "$out/$m.d6" >"$m-$op.log"
    done
    "$exe/$m/host_only" >"$m-host.log"
    "$exe/$m/native_pgs" "$so" all >"$m-si.log"
    "$exe/$m/tgs_pairs" "$so" all >"$m-tgs.log"
    "$exe/$m/three_replay" "$so" all >"$m-three.log"
    for test in checkpoint runtime_checkpoint limits_policy; do
        "$exe/$m/$test" "$so" "$out/$m-$test" >"$m-$test.log"
    done
    for kind in Gear Rack;do
        "$exe/$m/restore_coupling" "$so" "$kind" "$out/$m-$kind" >"$m-$kind.log"
    done
    for test in parameters ownership frames joint_rows coupling response public_rows lifecycle warm reuse policy_host complex_contacts platform_ccd rolling articulation; do
        "$exe/$m/$test" "$so" >"$m-$test.log"
    done
    echo "PASS $m mixed routes, lifecycle and complex scenes"
    "$exe/$m/endurance" "$so" >"$m-endurance.log"
done
python3 -B "$root/D6Adapter/tools/score_numeric.py" "$out"
for f in sdk.csv source.csv float.csv double.csv sdk.rows float.rows double.rows rows.csv comparisons.csv summary.json; do
    cmp "$ref/$f" "$f"
done
echo "PASS offline replay, precise reference matches on this platform"
