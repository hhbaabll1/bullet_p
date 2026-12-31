#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")/..";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
for project in tree-v2 lifecycle-v2 contact-v2 tgs-v2 interleaved-v2 mode-one-v2 phase-v2 cache-v2 row-v2;do
 (cd "$A/$project";sha256sum --quiet -c SOURCE.sha256)
done
export D6A_SOURCE="$S"
sed -e 's@^S=$(cd .*@S="$D6A_SOURCE"@' \
    -e 's@row-source.patch host-inputs@row-source.patch cache.patch phase.patch mode-one.patch interleaved.patch tgs.patch contact.patch life.patch tree.patch speed.patch host-inputs@' \
    -e 's@btPhysXTgsDynamicsWorld btSolverHooks;@btPhysXTgsDynamicsWorld btSolverHooks btHingeConstraint btSliderConstraint btGeneric6DofConstraint btGeneric6DofSpring2Constraint btPhysXArticulationDynamicsWorld;@' \
    -e 's@echo PASS "$mode"@grep -E "TREE |LIFE |D6F |CONTACT |FRICTION |ROUTING |ISLANDS |CROSS|ONE |PHASE ORACLE|CACHE ROUTES" "$R/results.xml" || true; echo PASS "$mode"@' \
    "$A/row-v2/tools/test.sh" | bash -s -- "$@"

# Preserve the original untruncated log and the independent restore files.
sed -n '/^ACCEPT cold contact contacts=/,/^PASS independent motion scenarios/p' "$2/Testing/Temporary/LastTest.log" > "$1/independent.log"
grep -q 'PASS independent motion scenarios accepted=13 rejected=9' "$1/independent.log"
mkdir "$1/states"
cp "$2"/life_{coupling,recovery}_*.csv.* "$1/states/"
