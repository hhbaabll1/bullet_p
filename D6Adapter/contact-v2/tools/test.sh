#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
for project in tgs-v2 interleaved-v2 mode-one-v2 phase-v2 cache-v2 row-v2;do
 (cd "$A/$project";sha256sum --quiet -c SOURCE.sha256)
done
export D6F_SOURCE="$S"
sed -e 's@^S=$(cd .*@S="$D6F_SOURCE"@' \
    -e 's@row-source.patch host-inputs@row-source.patch cache.patch phase.patch mode-one.patch interleaved.patch tgs.patch contact.patch host-inputs@' \
    -e 's@btPhysXTgsDynamicsWorld btSolverHooks;@btPhysXTgsDynamicsWorld btSolverHooks btHingeConstraint btSliderConstraint btGeneric6DofConstraint btGeneric6DofSpring2Constraint;@' \
    -e 's@echo PASS "$mode"@grep -E "D6F |CONTACT |FRICTION |ROUTING |ISLANDS |CROSS|ONE |PHASE ORACLE|CACHE ROUTES" "$R/results.xml" || true; echo PASS "$mode"@' \
    "$A/row-v2/tools/test.sh" | bash -s -- "$@"
