#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"
for scenario in Single Double Cube; do
  for mode in legacy velocity; do
    ./test_kinova "$HERE" "$scenario" "$mode" > "run_${scenario}_${mode}.log" 2>&1
  done
done
# The later experimental PD version is deliberately opt-in: it is not the
# historical program that accompanied the archived CSVs and costs 100x steps.
if [[ "${1:-}" == "--include-pd" ]]; then
  for scenario in Single Double Cube; do
    ./test_kinova "$HERE" "$scenario" pd > "run_${scenario}_pd.log" 2>&1
  done
fi
"${ANALYSIS_PYTHON:-$HERE/.venv/bin/python}" evaluate.py "${1:-}" > evaluation.log 2>&1
"${ANALYSIS_PYTHON:-$HERE/.venv/bin/python}" plot_results.py >> evaluation.log 2>&1
"${ANALYSIS_PYTHON:-$HERE/.venv/bin/python}" provenance.py >> evaluation.log 2>&1
"${ANALYSIS_PYTHON:-$HERE/.venv/bin/python}" write_report.py >> evaluation.log 2>&1
echo COMPLETE
