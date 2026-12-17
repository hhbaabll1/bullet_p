#!/usr/bin/env bash
# Run after accept.sh. No timing instrument or interposer in the installed products.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
I=$1
[[ $I =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
R="$A/results/$I"
W="$A/build/$I"
B=$(realpath "$A/../bullet_p")
D=$(realpath "$A/../D6")
X="$D/bullet/PhysX D6"
H="$B/build/native-complex-20261215"
F="$A/results/step01-20261215-122702-3tByYx"
OLD="$A/results/step11-20261215-083736Z-final"
old="$A/build/$(basename "$OLD")"
[[ $(realpath "$R") == "$R" && $(realpath "$W") == "$W" ]] || exit 2
test -s "$R/finished.txt"
test -s "$R/advanced/run2.csv"
dest="$R/performance"
bin="$W/bench"
mkdir "$dest" "$bin"
cd "$dest"
export LC_ALL=C TMPDIR="$dest" PYTHONDONTWRITEBYTECODE=1
unset LD_PRELOAD LD_LIBRARY_PATH
exec 4> commands.txt
BASH_XTRACEFD=4
set -x
{ date -Iseconds; uname -srm; lscpu; c++ --version; cat /proc/loadavg; taskset -c 2 taskset -p -c $$; } > machine.txt
cat > pinned.sha256 <<EOF
522d6309506afc2d1a0e573271fe03126f0e27d880652aecced75220bae12415  $old/install/prep/lib/libD6Prep.so.1.0.0
62b2ea960a880178f3b60878522883ee864919d7a8471f3b9602457ec7adbe7b  $old/install/float/lib/d6adapter/float/libD6Adapter.a
ac55585deb261dff1f5c1a1fd2b654665b1a317dabdfbc44f9d1cfb073361b4a  $old/install/double/lib/d6adapter/double/libD6Adapter.a
e5ac17a0eb6c210266c8133505efccee5dc2ebef7b8404d9a3974d3fc49081ff  $A/build/$(basename "$F")/d6/bridge/PhysXBridgePgsBenchmark
EOF
sha256sum -c pinned.sha256
base="$A/build/$(basename "$F")"
libs="$base/d6/bullet3/src"
ref="$base/d6/bridge/libPhysXPrepBridge.a"
flags=(-std=c++11 -O3 -ffp-contract=off -DNDEBUG -isystem "$X" -isystem "$D/physx/include")
c++ -Wall -Wextra -Werror -Wno-error=maybe-uninitialized "${flags[@]}" -isystem "$D/bullet/bullet3-master/src" "$A/tests/source_cost.cpp" "$ref" \
    "$libs/BulletDynamics/libBulletDynamics.a" "$libs/BulletCollision/libBulletCollision.a" \
    "$libs/LinearMath/libLinearMath.a" -pthread -Wl,-Map,source_cost.map -o "$bin/source_cost" 2> source_build.log || { grep -m5 "error:" source_build.log; exit 1; }

grep -q -F "LOAD $ref" source_cost.map
if grep '^LOAD ' source_cost.map |grep -E 'bullet_p/|libD6Adapter|libD6Prep';then exit 1;fi
"$bin/source_cost" >source_check.log
grep 'SOURCE_COST PASS' source_check.log
c++ -std=c++11 -O3 -DNDEBUG -Wall -Wextra -Werror -DD6_PERF_FORWARD -shared -fPIC -I"$A/include" "$A/tests/perf_adapter.cpp" -ldl -o "$bin/forward.so"
for m in float double;do
    mlib="$H/$m/src"
    opts=(-DD6_HOST_BYTES=4)
    if [[ $m == double ]];then opts=(-DD6_HOST_BYTES=8 -DBT_USE_DOUBLE_PRECISION);fi
    for ver in before after;do
        install="$W/install"
        if [[ $ver == before ]];then install="$old/install";fi
        inc="$install/$m/include"
        lib="$install/$m/lib/d6adapter/$m/libD6Adapter.a"
        flags=(-std=c++11 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Werror "${opts[@]}" -isystem "$B/src" -I"$inc")
        for t in cost profile count;do
            extra=()
            file=perf_adapter
            if [[ $t == cost ]];then file=equal_cost;fi
            if [[ $t == count ]];then
                extra=(-DD6_PERF_ALLOC -DD6_PERF_SITES -no-pie -Wl,--wrap=_Z22btAlignedAllocInternalmi
                   -Wl,--wrap=_ZNK23btPhysXTgsDynamicsWorld20getConstraintBackendEPK17btTypedConstraint)
            fi
            name="$m-$ver-$t"
            c++ "${flags[@]}" "${extra[@]}" "$A/tests/$file.cpp" "$lib" \
                "$mlib"/{BulletDynamics/libBulletDynamics,BulletCollision/libBulletCollision,LinearMath/libLinearMath}.a \
                -pthread -ldl -Wl,-Map,"$name.map" -o "$bin/$name" > "$name.build" 2>&1 ||
                { tail -15 "$name.build"; exit 1; }
            grep '^LOAD ' "$name.map" > "$name.loads"
            grep -qF "LOAD $lib" "$name.loads"
            if grep -E 'libD6Prep|libPhysX|/PhysX D6/' "$name.loads";then exit 1;fi
            if [[ $t != count ]];then
                if nm "$bin/$name"|grep -E ' T __wrap_' > "$name.check";then exit 1;fi
            fi
        done
    done
done

# Same driver and compilation flags. Alternate order to limit drift. Each
# launch generates five samples per cell. CPU affinity only for this child.
for run in 1 2 3 4;do
    order=(before after)
    if [[ $run == 2 || $run == 4 ]];then order=(after before);fi
    taskset -c 2 "$bin/source_cost" --bench >"source-$run.csv"
    for m in float double;do
        for ver in "${order[@]}";do
            install="$W/install"
            if [[ $ver == before ]];then install="$old/install";fi
            so="$install/prep/lib/libD6Prep.so.1.0.0"
            for t in profile cost; do
                name="$m-$ver-$t"
                taskset -c 2 "$bin/$name" "$so" --bench > "$name-$run.csv"
            done
        done
    done
    echo "Time trial $run complete"
done
for m in float double;do
    for ver in before after;do
        install="$W/install"
        if [[ $ver == before ]];then install="$old/install";fi
        so="$install/prep/lib/libD6Prep.so.1.0.0"
        name="$m-$ver-count"
        taskset -c 2 "$bin/$name" "$so" --bench "$bin/forward.so" > "$name.csv" 2> "$name.sites"
    done
    # Old providers lack D6PURE. Preserve the prior invocation/error semantics.
    taskset -c 2 "$bin/$m-after-count" "$old/install/prep/lib/libD6Prep.so.1.0.0" --bench "$bin/forward.so" > "$m-legacy.csv" 2> "$m-legacy.sites"
done
cat /proc/loadavg >> machine.txt
date -Iseconds >> machine.txt
sha256sum "$bin"/* > bin.sha256
set +x
python3 -B "$A/tools/score_performance.py" "$I"
