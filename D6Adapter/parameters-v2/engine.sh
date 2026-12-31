#!/usr/bin/env bash
set -euo pipefail
mode=${1:-normal}
[[ "$mode" == normal || "$mode" == sanitized ]]
python3 -B "$S/overlay.py" "$W/$mode-source"
bash "$W/$mode-source/tools/test.sh" "$R/$mode" "$W/$mode" "$mode"
cp "$W/$mode-source.parameters.patch" "$R/$mode/parameters.patch"
bash "$A/performance-v2/ipctest/run.sh" "$R/$mode-loads" "$W/$mode-loads" "$W/$mode/install" "${mode/normal/release}"
