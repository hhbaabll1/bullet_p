#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$HERE/results/sample_run"
mkdir -p "$OUT"

TOTAL_TIME="${TOTAL_TIME:-5.0}"
FRAMES="${FRAMES:-1000}"
POS_ITERS="${POS_ITERS:-8}"
VEL_ITERS="${VEL_ITERS:-2}"

echo "Running 4-constraint (A,B,C,D) + contact friction benchmark: T=${TOTAL_TIME}s, N=${FRAMES} frames..."

"$HERE/bench_abcd_bullet_p" --mode bullet_pgs --total-time "$TOTAL_TIME" --frames "$FRAMES" \
  --pos-iters "$POS_ITERS" --vel-iters "$VEL_ITERS" > "$OUT/group1_bullet_native_pgs.csv"

"$HERE/bench_abcd_bullet_p" --mode full_tgs --total-time "$TOTAL_TIME" --frames "$FRAMES" \
  --pos-iters "$POS_ITERS" --vel-iters "$VEL_ITERS" --native-float > "$OUT/group6_bulletp_full_tgs.csv"

"$HERE/bench_abcd_bullet_p" --mode hybrid --backends T,B,T,B --total-time "$TOTAL_TIME" --frames "$FRAMES" \
  --pos-iters "$POS_ITERS" --vel-iters "$VEL_ITERS" > "$OUT/group7_bulletp_hybrid_TBTB.csv"

if [[ -x "$HERE/bench_abcd_physx_native" ]]; then
  "$HERE/bench_abcd_physx_native" --solver pgs --total-time "$TOTAL_TIME" --frames "$FRAMES" \
    --pos-iters "$POS_ITERS" --vel-iters "$VEL_ITERS" > "$OUT/group2_physx_native_pgs.csv"

  "$HERE/bench_abcd_physx_native" --solver tgs --total-time "$TOTAL_TIME" --frames "$FRAMES" \
    --pos-iters "$POS_ITERS" --vel-iters "$VEL_ITERS" > "$OUT/group3_physx_native_tgs.csv"
fi

echo "All CSV trajectories written to: $OUT"
ls -lh "$OUT"
