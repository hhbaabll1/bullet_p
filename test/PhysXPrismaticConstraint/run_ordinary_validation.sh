#!/usr/bin/env bash
# Ordinary RB TGS validation. Keep every run in a new result directory.
set -euo pipefail
if [ "$#" -lt 2 ] || [ "$#" -gt 3 ]; then
 echo "usage: bash $0 BUILD_DIR NEW_RESULT_DIR [ON|OFF precision]" >&2; exit 2
fi
P=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
B=$(realpath -m "$1")
R=$(realpath -m "$2")
PRECISION=${3:-ON}
case "$PRECISION" in ON|OFF) ;; *) echo 'precision must be ON or OFF' >&2;exit 2;; esac
if [ -e "$R" ] && { [ ! -d "$R" ] || [ -n "$(find "$R" -mindepth 1 -maxdepth 1 -print -quit)" ]; }; then
 echo "refusing to overwrite nonempty result path: $R" >&2; exit 2
fi
CMAKE_BIN=${CMAKE_BIN:-cmake}
CTEST_BIN=${CTEST_BIN:-ctest}
ORACLE=OFF
if [ -n "${PHYSX_SOURCE_ROOT:-}" ]; then ORACLE=ON; fi
mkdir -p "$B" "$R"
{
 printf 'project=%s\nbuild=%s\nprecision=%s\noracle=%s\n' "$P" "$B" "$PRECISION" "$ORACLE"
 "$CMAKE_BIN" --version
} > "$R/config.txt"
"$CMAKE_BIN" -S "$P" -B "$B" -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION="$PRECISION" \
 -DBUILD_UNIT_TESTS=ON -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF \
 -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF \
 -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE="$ORACLE" -DPHYSX_SOURCE_ROOT="${PHYSX_SOURCE_ROOT:-}" > "$R/configure.log" 2>&1
TARGETS=(Test_OrdinaryJointTgs Test_ConstraintInterface Test_DistanceConstraint Test_PhysXFixedConstraint
 Test_PhysXRevoluteConstraint Test_PhysXTgsWorld Test_HybridArmPush Test_PhysXPrismaticConstraint)
if [ "$ORACLE" = ON ]; then TARGETS+=(Test_OrdinaryJointNative); fi
"$CMAKE_BIN" --build "$B" --target "${TARGETS[@]}" -j "${BUILD_JOBS:-8}" > "$R/build.log" 2>&1
STATUS=0
"$CTEST_BIN" --test-dir "$B" --output-on-failure --output-junit "$R/regression.xml" \
 -R '^(OrdinaryJointTgs_|ConstraintInterface_|DistanceConstraint_|PhysXFixedConstraint_|PhysXRevoluteConstraint_|PhysXTgsWorld_|HybridArmPush_|PhysXPrismaticConstraint_)' > "$R/regression.log" 2>&1 || STATUS=1
tail -5 "$R/regression.log"
if [ "$ORACLE" = ON ]; then
 "$CTEST_BIN" --test-dir "$B" -V --output-junit "$R/operator.xml" -R '^OrdinaryJointNativeOperator_' > "$R/operator.log" 2>&1 || STATUS=1
 tail -5 "$R/operator.log"
 "$CTEST_BIN" --test-dir "$B" --output-on-failure --output-junit "$R/strict-rollout.xml" -L strict-rollout-parity > "$R/strict-rollout.log" 2>&1 || STATUS=1
 tail -12 "$R/strict-rollout.log"
fi
printf 'validation_exit=%s\n' "$STATUS" | tee "$R/exit-status.txt"
exit "$STATUS"
