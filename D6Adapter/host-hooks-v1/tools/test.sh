#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
unset LD_PRELOAD LD_LIBRARY_PATH BT_TRIP BT_OBSERVE
ulimit -c 0
umask 077
S=$(cd "$(dirname "$0")/.." && pwd -P)
P=/home/ai/wangky/physics
A=$P/D6Adapter
B=$P/bullet_p
LIB=$A/build/step13-20261215-094250Z-verified
export PATH="$(dirname "$(sed -n 's/^CMAKE_COMMAND:INTERNAL=//p' "$LIB/float/CMakeCache.txt")"):$PATH"
PLUGIN=$LIB/install/prep/lib/libD6Prep.so.1.0.0
V2=$A/build/d6-external-v2-step03-20261218-1623/r07
R=$1
W=$2
mode=$3
[[ $R == "$A/results/"* && $W == "$A/build/"* && $(realpath -m "$R") == "$R" && $(realpath -m "$W") == "$W" ]]
mkdir "$R" "$W"
cd "$W"
export TMPDIR="$W"
exec 4>"$R/commands.log"
BASH_XTRACEFD=4
set -x
python3 -B "$S/generate.py" "$B" "$W" "$R"
(cd "$B"; git apply --check "$R/solver-hooks.patch") >"$R/patch.log" 2>&1
mkdir "$W/check"
(
    cd "$W/check"
    for f in src/BulletDynamics/{ConstraintSolver/btSequentialImpulseConstraintSolver.cpp,Dynamics/btPhysXTgsDynamicsWorld.cpp,CMakeLists.txt};do
        install -D "$B/$f" "$f"
    done
    git apply --whitespace=nowarn "$R/solver-hooks.patch"
    diff -qr src "$W/overlay/src"
    echo 'PASS patch applied to private copy exactly reproduces overlay'
) >>"$R/patch.log" 2>&1
grep -E '^\+[^+]' "$R/solver-hooks.patch" |grep -E 'D6Adapter|d6adapter|D6X|D6O_|TwoPhasePGS|dlopen|--wrap' && exit 90
cc -Wall -Wextra -Werror -fPIC -shared -I"$A/tests" -I"$A/include" "$S/tests/fault.c" -o "$W/fault.so"
D=$B/src/BulletDynamics
O=$W/overlay/src/BulletDynamics
function lane(){
    local p=$1
    local L="$B/build/native-complex-20261215/$p/src"
    local dst="$W/$p" out="$R/$p"
    mkdir "$dst" "$out"
    cd "$dst"
    local defs=(-DD6_HOST_BYTES=4)
    if [[ $p == double ]];then defs=(-DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8);fi
    local flags=(-std=gnu++11 -O3 -DNDEBUG -DBT_USE_EGL -DNO_OPENGL3 -DUSE_GRAPHICAL_BENCHMARK -I"$W/overlay/src" -I"$B/src" -I"$D/PhysXGeometry/upstream/physx/include" -I"$D/Dynamics" -I"$D/ConstraintSolver" "${defs[@]}")
    local testflags=(-std=gnu++11 -O2 -DNDEBUG -I"$W/overlay/src" -I"$A/include" -isystem "$B/src" -Wall -Wextra "${defs[@]}")
    if [[ $mode == sanitized ]];then
        export ASAN_OPTIONS=halt_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
        local san=(-O1 -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all -no-pie)
        flags+=("${san[@]}");testflags+=("${san[@]}")
    fi
    local one two
    c++ "${flags[@]}" -c "$O/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp" -o btSequentialImpulseConstraintSolver.cpp.o & one=$!
    c++ "${flags[@]}" -c "$O/Dynamics/btPhysXTgsDynamicsWorld.cpp" -o btPhysXTgsDynamicsWorld.cpp.o & two=$!
    c++ "${flags[@]}" -c "$O/ConstraintSolver/btSolverHooks.cpp" -o btSolverHooks.cpp.o
    wait "$one";wait "$two"
    local real="$L/BulletDynamics/libBulletDynamics.a"
    cp "$real" libBulletDynamics.a
    ar rcs libBulletDynamics.a btSequentialImpulseConstraintSolver.cpp.o btPhysXTgsDynamicsWorld.cpp.o btSolverHooks.cpp.o
    ar t libBulletDynamics.a >"$out/members.txt"
    for entry in btSequentialImpulseConstraintSolver btPhysXTgsDynamicsWorld btSolverHooks; do
        test "$(grep -Fxc "$entry.cpp.o" "$out/members.txt")" = 1
    done
    local libs=("$LIB/$p/libD6Adapter.a" "$dst/libBulletDynamics.a" "$L/BulletCollision/libBulletCollision.a" "$L/LinearMath/libLinearMath.a" -ldl -pthread)
    sha256sum "$real" "${libs[@]:0:4}" "$PLUGIN" > "$out/inputs.sha256"
    c++ "${testflags[@]}" -c "$S/tests/matrix.cpp" -o matrix.o
    c++ "${testflags[@]}" matrix.o "${libs[@]}" -Wl,-Map,matrix.map -o matrix
    nm -C --defined-only matrix >"$out/matrix.nm"
    test "$(grep -c ' T btDiscreteDynamicsWorld::stepSimulation(' "$out/matrix.nm")" = 1
    if grep -E 'TwoPhaseWorld|TwoPhasePGS|physxbridge::prepareD6Drive|__wrap_' "$out/matrix.nm";then exit 21;fi
    grep -E ' T (btStepWithSolverHooks|btDiscreteDynamicsWorld::stepSimulation)' "$out/matrix.nm" >"$out/symbols"
    gzip "$out/matrix.nm"
    for d in off read counted failure trip;do mkdir "$out/$d";done
    ./matrix "$PLUGIN" "$out/off" all
    BT_OBSERVE=1 ./matrix "$PLUGIN" "$out/read" all
    cmp "$out/off/frames.csv" "$out/read/frames.csv"
    cmp "$out/off/frames.csv" "$A/results/d6-external-v2-step02-20261218-1606/r04/$p/plain/frames.csv"
    BT_OBSERVE=1 ./matrix "$PLUGIN" "$out/counted" all "$W/fault.so"
    BT_OBSERVE=1 ./matrix "$PLUGIN" "$out/failure" failure "$W/fault.so"
    c++ "${flags[@]}" -c "$W/trip.cpp" -o trip.o
    c++ "${testflags[@]}" matrix.o trip.o "${libs[@]}" -o trip
    local code=0
    BT_TRIP=1 ./trip builtin || code=$?
    test "$code" = 87
    BT_TRIP=1 BT_OBSERVE=1 ./trip "$PLUGIN" "$out/trip" all
    cmp "$out/off/frames.csv" "$out/trip/frames.csv"
    echo 'builtin positive=87 external routes=0' > "$out/trip.log"
    c++ "${testflags[@]}" "$S/tests/standalone.cpp" "${libs[@]:1}" -o standalone
    ./standalone >"$out/standalone.log"
    c++ "${testflags[@]}" "$S/tests/rotation.cpp" "${libs[@]:1}" -o rotation
    ./rotation >"$out/rotation.log"
    c++ "${testflags[@]}" "$S/tests/edit.cpp" "${libs[@]}" -o edit
    ./edit "$PLUGIN" >"$out/edit.log"
    tail -3 "$out/edit.log"
    local v2libs=("$V2/install/lib/libD6ExternalHost_$p.a" "${libs[@]}")
    c++ "${testflags[@]}" -std=c++17 -I"$V2/install/include" "$S/tests/v2.cpp" "${v2libs[@]}" -o driver
    for route in 1 2 3A 3B;do ./driver "$PLUGIN" "$route";done >"$out/driver.log"
    nm -C --defined-only driver >driver.nm
    test "$(grep -c ' T btDiscreteDynamicsWorld::stepSimulation(' driver.nm)" = 1
    if grep -E 'TwoPhaseWorld|TwoPhasePGS|physxbridge::prepareD6Drive|__wrap_' driver.nm;then exit 22;fi
    grep -E ' T (btRunWithSolverHooks|btDiscreteDynamicsWorld::stepSimulation)' driver.nm >"$out/driver.symbols"
    c++ "${testflags[@]}" "$V2/CMakeFiles/run_$p.dir/tests/host.cpp.o" "${v2libs[@]}" -o run_v2
    ./run_v2 "$PLUGIN" >"$out/v2.log"
    if [[ $mode == normal ]]; then
        install -Dm644 libBulletDynamics.a "$W/install/lib/$p/libBulletDynamics.a"
        python3 -B "$S/tools/regress.py" "$LIB/$p" "$LIB" "$dst" "$out" >"$out/v1.log" 2>&1
        tail -1 "$out/v1.log"
    fi
    echo "PASS $p"
}
lane float > "$R/float.log" 2>&1 & fp=$!
lane double > "$R/double.log" 2>&1 & dp=$!
err=0
wait "$fp" || err=1;wait "$dp" || err=1
tail -6 "$R/float.log"
tail -6 "$R/double.log"
test "$err" = 0
if [[ $mode == normal ]];then
    install -Dm644 "$S/api/btSolverHooks.h" "$W/install/include/BulletDynamics/ConstraintSolver/btSolverHooks.h"
    for p in float double;do
        cmake -S "$S/example" -B "$W/example-$p" -DHOOK_PREFIX="$W/install" -DBULLET_ROOT="$B" -DPRECISION=$p >"$R/$p/example.log"
        cmake --build "$W/example-$p" >>"$R/$p/example.log"
        (cd "$W/example-$p"; ctest -V) >>"$R/$p/example.log"
    done
fi
sha256sum -c --quiet "$R/host-inputs.sha256"
echo PASS "$mode"
