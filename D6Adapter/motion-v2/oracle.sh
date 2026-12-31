#!/usr/bin/env bash
set -euo pipefail
P="$A/build/d6-external-v2-step19-20261219-0319/sdk/TestPhysXPGSStoredImpulseOracle"
mkdir "$R/oracle"
sha256sum "$P" "$H/sdk/prepared-failures.csv" >"$R/oracle/inputs.sha256"
for kind in native stored-delta;do
    "$P" --"$kind" all >"$R/oracle/$kind.out" 2>"$R/oracle/$kind.err" || { tail -3 "$R/oracle/$kind.err";exit 1; }
    grep -E 'kernel|drift_differences|continuous_sdk_differences|state_hash' "$R/oracle/$kind.out"
done
