#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C

if [ "$#" != 2 ]; then
    echo "usage: bash run_contact_acceptance.sh NEW_RESULTS_DIR BUILD_DIR" >&2
    exit 2
fi
project=$(cd "$(dirname "$0")/../.." && pwd)
cmake="${CMAKE_BIN:-cmake}"
ctest="${CTEST_BIN:-ctest}"
physx="${PHYSX_SOURCE_ROOT:-$project/../PhysX}"
results=$1
build_root=$2
jobs="${CONTACT_BUILD_JOBS:-4}"
mkdir "$results"
results=$(cd "$results" && pwd)
mkdir -p "$build_root"
build_root=$(cd "$build_root" && pwd)

{
    date -u '+UTC %Y-%m-%dT%H:%M:%SZ'
    "${CXX:-c++}" --version | sed -n '1p'
    "$cmake" --version | sed -n '1p'
    printf 'PhysX checkout '
    git -C "$physx" rev-parse HEAD
    cd "$project"
    sha256sum src/BulletDynamics/Dynamics/bt{PhysXContactScene,PhysXContactRouting,PhysXTgsDynamicsWorld}.{h,cpp}
    sha256sum src/BulletDynamics/ConstraintSolver/btPhysX{ContactInput,HardContactTgs}.{h,cpp}
    sha256sum src/BulletDynamics/Featherstone/btPhysXArticulation{DynamicsWorld,Tgs}.{h,cpp}
    sha256sum test/PhysXContact/{CMakeLists.txt,contact_acceptance_fixture.{h,cpp},test_physx_contact_{acceptance,scene_oracle}.cpp,run_contact_acceptance.sh}
    printf 'Vendored PhysX manifest SHA-256 '
    find src/BulletDynamics/PhysXGeometry/upstream -type f -print0 | sort -z | xargs -0 sha256sum | sha256sum
} > "$results/environment.txt"

run() (
    local mode=$1
    local directory="$results/$mode" build="$build_root/$mode"
    mkdir -p "$directory" "$build"
    local -a targets=(Test_PhysXContactAcceptance Test_PhysXContactScene Test_PhysXContactHybrid Test_PhysXExtendedContactTgs
        Test_PhysXPatchContactTgs Test_PhysXHardContactTgs Test_PhysXContactInput Test_PhysXArticulationState
        Test_PhysXArticulationTgs Test_PhysXArticulationHybrid Test_PhysXArticulationRotation Test_PhysXArticulationInternal
        Test_PhysXArticulationCouplings Test_PhysXArticulationAcceptance)
    local -a flags=()
    local common='PhysXContactAcceptance_|PhysXContactScene_|PhysXContactHybrid_|PhysXExtendedContactTgs_|PhysXPatchContactTgs_|PhysXHardContactTgs_|PhysXContactInput_|PhysXArticulation(State|Tgs|Hybrid|Rotation|Internal|Couplings|Acceptance)_'
    local tests="^($common)"
    local precision=ON config=Release contact_oracle=OFF articulation_oracle=OFF scene_geometry=ON source_root=
    case "$mode" in
        double)
            targets+=(Test_Collision Test_BulletDynamics Test_ConstraintInterface Test_DistanceConstraint
                Test_PhysXFixedConstraint Test_PhysXRevoluteConstraint Test_PhysXTgsWorld Test_HybridArmPush
                Test_PhysXPrismaticConstraint Test_OrdinaryJointTgs)
            tests="^($common|Test_(Collision|BulletDynamics)_PASS$|ConstraintInterface_|DistanceConstraint_|PhysXFixedConstraint_|PhysXRevoluteConstraint_|PhysXTgsWorld_|HybridArmPush_|PhysXPrismaticConstraint_|OrdinaryJointTgs_)"
            ;;
        float) precision=OFF ;;
        sanitizer)
            config=Debug
            flags+=('-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie'
                '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined -no-pie')
            export ASAN_OPTIONS=detect_leaks=1
            export UBSAN_OPTIONS=halt_on_error=1
            targets+=(Test_ConstraintInterface Test_OrdinaryJointTgs)
            tests="^($common|ConstraintInterface_|OrdinaryJointTgs_)"
            ;;
        native)
            targets=(Test_PhysXContactAcceptanceNative Test_PhysXContactSceneNative Test_PhysXContactNative Test_PhysXArticulationStateNative)
            tests='^(PhysXContact(AcceptanceNative|SceneNative|Native)_|PhysXArticulation(StateNative|TgsNative|RotationNative|InternalNative|CouplingsNative)_)'
            contact_oracle=ON
            articulation_oracle=ON
            source_root="$physx"
            ;;
        disabled)
            scene_geometry=OFF
            targets=(Test_PhysXContactHybrid Test_BulletDynamics Test_Collision)
            tests='^(PhysXContactHybrid_|Test_(Collision|BulletDynamics)_PASS$)'
            ;;
    esac
    flags+=("-DCMAKE_BUILD_TYPE=$config" "-DUSE_DOUBLE_PRECISION=$precision" -DBUILD_UNIT_TESTS=ON
        -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF
        "-DBUILD_PHYSX_SCENE_GEOMETRY=$scene_geometry" -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF -DBUILD_PHYSX_ORDINARY_JOINT_ORACLE=OFF
        "-DBUILD_PHYSX_ARTICULATION_STATE_ORACLE=$articulation_oracle" "-DBUILD_PHYSX_CONTACT_ORACLE=$contact_oracle" "-DPHYSX_SOURCE_ROOT=$source_root")
    exec 9> "$directory/commands.log"
    BASH_XTRACEFD=9
    set -x
    "$cmake" -S "$project" -B "$build" "${flags[@]}" > "$directory/configure.log" 2>&1 || { tail -45 "$directory/configure.log"; exit 1; }
    "$cmake" --build "$build" --target "${targets[@]}" -j"$jobs" > "$directory/build.log" 2>&1 || { tail -70 "$directory/build.log"; exit 1; }
    local failed=0
    "$ctest" --test-dir "$build" -V -R "$tests" --no-tests=error --output-junit "$directory/ctest.xml" > "$directory/ctest.log" 2>&1 || failed=1
    if [ "$mode" = double ] || [ "$mode" = float ]; then
        mkdir "$directory/traces"
        local runner="$build/test/PhysXContact/Test_PhysXContactAcceptance"
        for scene in stack materials platform articulation lifecycle; do
            for path in mixed full; do
                "$runner" "$scene" "$path" "$directory/traces/$scene-$path.csv" > "$directory/traces/$scene-$path.log" 2>&1 || failed=1
            done
        done
    elif [ "$mode" = native ]; then
        mkdir "$directory/traces"
        local runner="$build/test/PhysXContact/Test_PhysXContactAcceptanceNative"
        for scene in rest_offset stack materials; do
            "$runner" "$scene" "$directory/traces/$scene-source.csv" > "$directory/traces/$scene-source.log" 2>&1 || failed=1
        done
    fi
    set +x
    if [ "$failed" != 0 ]; then
        grep -E 'FAILED|Failed|runtime error:|ERROR: AddressSanitizer|: [0-9]+: ' "$directory/ctest.log" | tail -50 || true
        return 1
    fi
    printf '%s: ' "$mode"
    grep '^100% tests passed' "$directory/ctest.log"
)

modes=(double float sanitizer native disabled)
pids=()
for mode in "${modes[@]}"; do
    run "$mode" &
    pids+=("$!")
done
failed=0
for pid in "${pids[@]}"; do
    if ! wait "$pid"; then failed=1; fi
done
printf 'Results directory: %s\n' "$results"
exit "$failed"
