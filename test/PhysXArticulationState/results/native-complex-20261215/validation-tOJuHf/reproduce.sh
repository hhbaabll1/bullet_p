#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C
sourceDir=$(cd -- "$(dirname -- "$0")" && pwd)
P=/home/ai/wangky/physics/bullet_p
X=/home/ai/wangky/physics/PhysX
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
tag=native-complex-20261215
BASE="$P/test/PhysXArticulationState/results/$tag"
R=$(mktemp -d "$BASE/validation-XXXXXX")
mkdir -p "$R"/{double,float,sanitize,disabled}
printf 'VALIDATION=%s\n' "$R"
test "$(git -C "$X" rev-parse HEAD)" = 7845321d31fa3619917ebe127ab5e08e73de0bdb
cd "$X"
sha256sum -c "$P/test/PhysXPrismaticConstraint/results/ordinary-native-parity-20261209-pLJUYF/baseline/sdk-libs.sha256" > "$R/sdk-libs-check.txt"
sha256sum physx/bin/linux.x86_64/release/libPhysXCooking_static_64.a > "$R/sdk-cooking.sha256"
cd "$P"

low=(-DBUILD_UNIT_TESTS=ON -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF)
ordinary=(Test_OrdinaryJointTgs Test_ConstraintInterface Test_DistanceConstraint Test_PhysXFixedConstraint Test_PhysXRevoluteConstraint Test_PhysXTgsWorld Test_HybridArmPush Test_PhysXPrismaticConstraint)
artic=(Test_PhysXArticulationState Test_PhysXArticulationTgs Test_PhysXArticulationHybrid Test_PhysXArticulationRotation Test_PhysXArticulationInternal Test_PhysXArticulationCouplings Test_PhysXArticulationAcceptance Test_PhysXArticulationStateNative)
contacts=(Test_PhysXContactInput Test_PhysXHardContactTgs Test_PhysXPatchContactTgs Test_PhysXContactHybrid Test_PhysXExtendedContactTgs Test_PhysXContactNative Test_PhysXContactScene Test_PhysXContactSceneNative Test_PhysXContactAcceptance Test_PhysXContactAcceptanceNative)
ordinaryRe='^(OrdinaryJointTgs_|ConstraintInterface_|DistanceConstraint_|PhysXFixedConstraint_|PhysXRevoluteConstraint_|PhysXTgsWorld_|HybridArmPush_|PhysXPrismaticConstraint_)'
articRe='^PhysXArticulation(State|Tgs|Hybrid|Rotation|Internal|Couplings|Acceptance)_'
contactRe='^(PhysXContact(Input|Hybrid|Scene|Acceptance)_|PhysX(HardContactTgs|PatchContactTgs|ExtendedContactTgs)_)'
sdkRe='^(PhysXContact(Native|SceneNative|AcceptanceNative)_|PhysXArticulation(StateNative|TgsNative|RotationNative|InternalNative|CouplingsNative)_)'

record() {
  local directory=$1
  shift
  printf '%q ' "$@" >> "$directory/commands.txt"
  printf '\n' >> "$directory/commands.txt"
}

run() {
  local build=$1 directory=$2 name=$3 filter=$4 status=0
  local cmd=("$C/ctest" --test-dir "$build" --no-tests=error -j6 --output-on-failure -R "$filter" --output-junit "$directory/$name.xml")
  record "$directory" "${cmd[@]}"
  "${cmd[@]}" > "$directory/$name.log" 2>&1 || status=$?
  printf '%s\n' "$status" > "$directory/$name.exit"
  printf '%s/%s exit=%s\n' "${directory##*/}" "$name" "$status"
  grep -E '^([0-9]+% tests passed)|[[:space:]][0-9]+ - .*\(Failed\)' "$directory/$name.log" || tail -20 "$directory/$name.log"
  return "$status"
}

buildTargets() {
  local build=$1 directory=$2
  shift 2
  local cmd=("$C/cmake" --build "$build" --target "$@" -j8)
  record "$directory" "${cmd[@]}"
  "${cmd[@]}" > "$directory/build.log" 2>&1 || { tail -50 "$directory/build.log"; return 1; }
}

configure() {
  local build=$1 directory=$2
  shift 2
  local cmd=("$C/cmake" -S "$P" -B "$build" "${low[@]}" "$@")
  record "$directory" "${cmd[@]}"
  "${cmd[@]}" > "$directory/configure.log" 2>&1 || { tail -35 "$directory/configure.log"; return 1; }
}

double() {
  local B="$P/build/$tag/double" D="$R/double" status=0
  configure "$B" "$D" -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON -DBUILD_PHYSX_SCENE_GEOMETRY=ON -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=ON -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON -DBUILD_PHYSX_CONTACT_ORACLE=ON -DPHYSX_SOURCE_ROOT="$X"
  buildTargets "$B" "$D" "${ordinary[@]}" "${artic[@]}" "${contacts[@]}" Test_OrdinaryJointNative Test_PhysXUnified Test_PhysXLifecycle Test_PhysXRuntime Test_PhysXShapePairs Test_PhysXShapePairsNative Test_PhysXGeometry Test_PhysXGeometryNative Test_PhysXLegacy Test_PhysXLegacyNative Test_PhysXCcd Test_PhysXCcdNative Test_PhysXReports Test_PhysXReportsNative Test_PhysXCpuScene Test_PhysXCpuSceneNative Test_PhysXArticulationCache Test_PhysXThreePath Test_PhysXArticulationStateNative
  run "$B" "$D" complex-routes '^PhysXComplex_' || status=1
  run "$B" "$D" unified '^(PhysXThreePath|PhysXArticulationCache|PhysXCpuScene|PhysXReports|PhysXCcd|PhysXLegacy|PhysXGeometry|PhysXShapePairs|PhysXRuntime|PhysXLifecycle|PhysXUnified)(Native)?_' || status=1
  run "$B" "$D" ordinary "$ordinaryRe" || status=1
  run "$B" "$D" complex-sdk-routes '^PhysXComplexRouteNative_' || status=1
  run "$B" "$D" articulation "$articRe" || status=1
  run "$B" "$D" contact "$contactRe" || status=1
  run "$B" "$D" sdk "$sdkRe" || status=1
  run "$B" "$D" operator '^OrdinaryJointNativeOperator_' || status=1
  run "$B" "$D" rollout '^OrdinaryJointNativeRollout_' || status=1
  run "$B" "$D" matched-rack '^OrdinaryJointNativeMatchedRack_' || status=1
  local exe="$B/test/PhysXPrismaticConstraint/Test_OrdinaryJointNative"
  { 
    for mode in offset damping; do "$exe" 0 "$mode" baseline || status=1; done
    for mode in hard negative wrap d6_reference; do "$exe" 6 "$mode" same-input || status=1; done
    for mode in negative_ratio offcenter; do "$exe" 7 "$mode" same-input || status=1; done
  } > "$D/closed-cases.log"
  return "$status"
}

single() {
  local B="$P/build/$tag/float" D="$R/float" status=0
  configure "$B" "$D" -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=OFF -DBUILD_PHYSX_SCENE_GEOMETRY=ON -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=OFF -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF -DBUILD_PHYSX_CONTACT_ORACLE=OFF -DPHYSX_SOURCE_ROOT=
  buildTargets "$B" "$D" "${ordinary[@]}" Test_PhysXUnified Test_PhysXLifecycle Test_PhysXRuntime Test_PhysXArticulationHybrid Test_PhysXExtendedContactTgs Test_PhysXContactHybrid Test_PhysXContactScene Test_PhysXShapePairs Test_PhysXGeometry Test_PhysXLegacy Test_PhysXCcd Test_PhysXReports Test_PhysXCpuScene Test_PhysXArticulationCache Test_PhysXThreePath
  run "$B" "$D" complex-routes '^PhysXComplex_' || status=1
  run "$B" "$D" unified '^(PhysXThreePath|PhysXRuntime|PhysXLifecycle|PhysXUnified|PhysXArticulationHybrid|PhysXExtendedContactTgs|PhysXContactHybrid|PhysXContactScene|PhysXShapePairs|PhysXGeometry|PhysXLegacy|PhysXCcd|PhysXReports|PhysXCpuScene|PhysXArticulationCache)_' || status=1
  run "$B" "$D" ordinary "$ordinaryRe" || status=1
  local exe="$B/test/PhysXPrismaticConstraint/Test_OrdinaryJointTgs"
  ldd "$exe" > "$D/standalone-linkage.txt"
  nm -u "$exe" > "$D/standalone-symbols.txt"
  if grep -Ei 'PhysX|PxCreateFoundation|PxCreatePhysics' "$D/standalone-linkage.txt" "$D/standalone-symbols.txt"; then status=1; fi
  mkdir -p "$D/sdk"
  configure "$B" "$D/sdk" -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=OFF -DBUILD_PHYSX_SCENE_GEOMETRY=ON -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=ON -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON -DBUILD_PHYSX_CONTACT_ORACLE=ON -DPHYSX_SOURCE_ROOT="$X"
  buildTargets "$B" "$D/sdk" Test_OrdinaryJointNative Test_PhysXArticulationStateNative
  buildTargets "$B" "$D/sdk" Test_PhysXShapePairsNative Test_PhysXCcdNative Test_PhysXGeometryNative Test_PhysXReportsNative
  run "$B" "$D/sdk" reaudit '^PhysX(GeometryNative_import_|ReportsNative_|RuntimeNative_|ArticulationCacheNative_|LifecycleNative_|ShapePairsNative_|CcdNative_dom_|(Legacy|Geometry)Native_.*scene_mesh_(touch_)?(top|bottom))' || status=1
  run "$B" "$D/sdk" complex-sdk-routes '^PhysXComplexRouteNative_' || status=1
  run "$B" "$D/sdk" three-path '^PhysXThreePathNative_' || status=1
  run "$B" "$D/sdk" operator '^OrdinaryJointNativeOperator_' || status=1
  run "$B" "$D/sdk" rollout '^OrdinaryJointNativeRollout_' || status=1
  return "$status"
}

sanitized() {
  local B="$P/build/$tag/sanitize" D="$R/sanitize"
  configure "$B" "$D" -DCMAKE_BUILD_TYPE=Debug -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON -DUSE_DOUBLE_PRECISION=ON -DBUILD_PHYSX_SCENE_GEOMETRY=ON -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=OFF -DBUILD_PHYSX_CONTACT_ORACLE=ON -DPHYSX_SOURCE_ROOT="$X" \
    '-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer' '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined'
  buildTargets "$B" "$D" Test_OrdinaryJointTgs Test_DistanceConstraint Test_PhysXUnified Test_PhysXLifecycle Test_PhysXRuntime Test_PhysXArticulationHybrid Test_PhysXExtendedContactTgs Test_PhysXContactHybrid Test_PhysXContactScene Test_PhysXShapePairs Test_PhysXGeometry Test_PhysXLegacy Test_PhysXLegacyNative Test_PhysXCcd Test_PhysXCcdNative Test_PhysXReports Test_PhysXReportsNative Test_PhysXCpuScene Test_PhysXCpuSceneNative Test_PhysXArticulationCache Test_PhysXThreePath Test_PhysXArticulationStateNative Test_PhysXGeometryNative Test_PhysXShapePairsNative
  ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 run "$B" "$D" ordinary '^(OrdinaryJointTgs_|DistanceConstraint_|PhysXRuntime_|PhysXRuntimeNative_|PhysXLifecycle_|PhysXLifecycleNative_|PhysXUnified_|PhysXArticulationHybrid_|PhysXExtendedContactTgs_|PhysXContactHybrid_|PhysXContactScene_|PhysXShapePairs_|PhysXShapePairsNative_|PhysXGeometry_|PhysXLegacy_|PhysXLegacyNative_|PhysXCcd_|PhysXCcdNative_|PhysXReports_|PhysXReportsNative_|PhysXCpuScene_|PhysXCpuSceneNative_|PhysXArticulationCache_|PhysXArticulationCacheNative_|PhysXThreePath_|PhysXThreePathNative_)'
  ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 run "$B" "$D" complex-routes '^PhysXComplex(RouteNative)?_'
  ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 run "$B" "$D" mesh-extra '^PhysXGeometryNative_(import_.*|scene_mesh_(touch_)?(top|bottom))$'
}

disabled() {
  local B="$P/build/$tag/disabled" D="$R/disabled"
  configure "$B" "$D" -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=OFF -DBUILD_PHYSX_SCENE_GEOMETRY=OFF -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=OFF -DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=OFF -DBUILD_PHYSX_CONTACT_ORACLE=OFF -DPHYSX_SOURCE_ROOT=
  buildTargets "$B" "$D" Test_PhysXContactHybrid Test_PhysXExtendedContactTgs Test_PhysXRuntime Test_PhysXGeometry Test_PhysXCpuScene Test_PhysXArticulationCache
  run "$B" "$D" standalone '^(PhysXRuntime|PhysXExtendedContactTgs|PhysXContactHybrid|PhysXGeometry|PhysXCpuScene|PhysXArticulationCache)_'
}

disabled > "$R/disabled-progress.log" 2>&1 & disabledPid=$!
double > "$R/double-progress.log" 2>&1 & doublePid=$!
single > "$R/float-progress.log" 2>&1 & floatPid=$!
sanitized > "$R/sanitize-progress.log" 2>&1 & sanPid=$!
status=0
wait "$doublePid" || status=1
cat "$R/double-progress.log"
wait "$floatPid" || status=1
cat "$R/float-progress.log"
wait "$sanPid" || status=1
cat "$R/sanitize-progress.log"
wait "$disabledPid" || status=1
cat "$R/disabled-progress.log"
printf '%s\n' "$status" > "$R/exit.txt"
if ((status)); then exit "$status"; fi

D=$R
B=build/$tag
cp "$sourceDir"/{count-tests.py,impulse-audit.py} "$D/"
set -euo pipefail
test -d "$D"
for sub in double float; do
    printf 'python3 test/PhysXArticulationState/three_path_report.py --build %q --output %q --uniform\n' "$B/$sub" "$D/$sub/traces" >> "$D/$sub/commands.txt"
    python3 test/PhysXArticulationState/three_path_report.py --build "$B/$sub" --output "$D/$sub/traces" --uniform > "$D/$sub/traces.log" 2>&1 || { tail -10 "$D/$sub/traces.log"; exit 1; }
    head -5 "$D/$sub/traces.log"
    printf '0\n' > "$D/$sub/traces.exit"
done
python3 "$D/impulse-audit.py" | tee "$D/impulse-audit.log"
strict=0
for sub in double float; do
    printf 'python3 -B test/PhysXArticulationState/complex_path_report.py --build %q --output %q\n' "$B/$sub" "$D/$sub/complex" >> "$D/$sub/commands.txt"
    code=0
    python3 -B test/PhysXArticulationState/complex_path_report.py --build "$B/$sub" --output "$D/$sub/complex" > "$D/$sub/complex.log" 2>&1 || code=$?
    printf '%s\n' "$code" > "$D/$sub/complex.status"
    tail -4 "$D/$sub/complex.log"
    if ((code==3)); then strict=3; elif ((code)); then tail -15 "$D/$sub/complex.log"; exit "$code"; fi
done
printf '%s\n' "$strict" > "$D/numerical.status"
python3 "$D/count-tests.py" | tee "$D/test-summary.log"

exit "$strict"
