#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"
PYTHON="${ANALYSIS_PYTHON:-$HERE/.venv/bin/python}"
"$PYTHON" prepare_alignment.py > prepare_alignment.log 2>&1
mkdir -p results/Cube_aligned results/Cube_aligned_initial_only
for mode in aligned_initial_only aligned; do
  for repeat in $(seq 1 20); do
    ./test_kinova "$HERE" Cube "$mode" "$repeat" > "results/Cube_${mode}/run_${repeat}.log" 2>&1
  done
done
"$PYTHON" evaluate_alignment.py > evaluate_alignment.log 2>&1
echo "COMPLETE: 40 estimated-initialization C++ runs"
