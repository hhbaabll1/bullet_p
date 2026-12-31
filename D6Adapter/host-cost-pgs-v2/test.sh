#!/usr/bin/env bash
set -eu -o pipefail
cd "$A"
export TMPDIR="$J/tmp"
mode=$1
if [[ $mode == san ]];then check=ON;else check=OFF;fi
if [[ $mode != trace ]];then
    if [[ ! -d "$J/$mode/tests" ]];then cp -a "$L/release/tests" "$J/$mode/tests";fi
    bash special-contact-v2/test.sh "$J/$mode" "$J/$mode/install" "$O/test-$mode" "$check"
fi
bash "$Z/transition.sh" "$mode"
