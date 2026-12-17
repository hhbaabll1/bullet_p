#!/usr/bin/env bash
# Both original executables are independent processes. No host library is linked.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
D=$(realpath "$A/../D6")
X="$D/bullet/PhysX D6"
I=$1
[[ "$I" =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
F="$A/results/step01-20261215-122702-3tByYx"
W="$A/build/$I"
R="$A/results/$I"
[[ "$(realpath "$R")" == "$R" && "$(realpath "$W")" == "$W" ]] || exit 2
base="$A/build/$(basename "$F")"
libs="$base/d6/bullet3/src"
ref="$base/d6/bridge/libPhysXPrepBridge.a"
so="$W/install/prep/lib/libD6Prep.so.1.0.0"
O="$R/advanced"
mkdir "$O"
cd "$O"
export TMPDIR="$O"
printf '%s  %s\n' 6445905d141c5700d0ed83da3689293415836c734ab13ce1c4d2b73a05765a39 "$ref" | sha256sum -c -
exec 4>commands.txt
BASH_XTRACEFD=4
set -x
flags=(-std=c++11 -O2 -ffp-contract=off -DNDEBUG -isystem "$X" -isystem "$D/physx/include")
c++ "${flags[@]}" -I"$A/include" "$A/tests/policy_oracle.cpp" "$ref" -ldl \
    -Wl,-Map,policy_oracle.map -o "$W/policy_oracle"
c++ "${flags[@]}" -isystem "$D/bullet/bullet3-master/src" "$A/tests/original_two_phase.cpp" "$ref" \
    "$libs/BulletDynamics/libBulletDynamics.a" "$libs/BulletCollision/libBulletCollision.a" \
    "$libs/LinearMath/libLinearMath.a" -pthread -Wl,-Map,original_two_phase.map -o "$W/original_two_phase"
for name in policy_oracle original_two_phase; do
    grep -q -F "LOAD $ref" "$name.map"
    if grep '^LOAD ' "$name.map" | grep -E '(bullet_p/|libD6Adapter|libD6Prep)';then exit 1;fi
done
"$W/policy_oracle" "$so" | tee oracle.log
"$W/original_two_phase" | tee two_phase.log
for name in PGSStoredImpulse CacheSourceLookup CacheValidationReuse MixedWorkspace PGSStepRollback PGSSmallScaledResponse PGSSolverPairing PGSFailedGroup; do
    exe="$base/linux_precise/bridge/TestPhysX$name"
    sha256sum "$exe" >> original.sha256
    "$exe" >"$name.log" 2>&1
    echo "PASS $name"
done
for mode in cold warm restart scaled;do
    "$base/linux_precise/bridge/PhysXBridgePgsExample" --check --quiet --mode="$mode" >"$mode.log" 2>&1
done
exe="$base/d6/bridge/PhysXBridgePgsBenchmark"
sha256sum "$exe" "$base/linux_precise/bridge/PhysXBridgePgsExample" "$ref" >> original.sha256
{ date -Iseconds; grep -m1 'model name' /proc/cpuinfo; cat /proc/loadavg; c++ --version; } > environment.txt
taskset -c 2 "$exe" --check >check.csv 2>check.log
taskset -c 2 "$exe" --first-step-check >first.csv 2>first.log
for i in 1 2; do
    taskset -c 2 "$exe" --run --joints=8,32,128 --samples=5 --frames=32 --warmup=8 >"run$i.csv" 2>"run$i.log"
    for m in float double;do
        taskset -c 2 "$W/$m/advanced_example" "$so" --bench > "$m-$i.csv"
    done
done
set +x
python3 -B - "$F/perf" <<'PY'
from pathlib import Path
import csv,sys,math,json
base=Path(sys.argv[1])
def table(path):
    with open(path) as inp: return list(csv.DictReader(inp))
def values(cells):
    return [{k:v for k,v in row.items() if not k.endswith('_us')} for row in cells]
assert Path('check.csv').read_bytes()==(base/'check.csv').read_bytes()
for name,n in [('first',32),('run1',96),('run2',96)]:
    rows=table(name+'.csv')
    assert len(rows)==n and values(rows)==values(table(base/(name+'.csv'))),name
    assert 'failures=0' in Path(name+'.log').read_text()
assert 'ORACLE PASS cases=336 scales=3 modes=4 rows=1068 weights=4740 sort=12 hard=12 slerp=12 omitted=36 retained=36' in Path('oracle.log').read_text()
assert Path('two_phase.log').read_text().count('rollback=PASS')==8
result=dict(original_modes=8,original_regressions=8,examples=4,oracle=336,comparison_cells=224)
for m in ('float','double'):
    times=[]
    for run in (1,2):
        rows=table(f'{m}-{run}.csv')
        assert [row['mode'] for row in rows]==['default','advanced_cold','advanced_warm']
        assert [int(row['last_seeded']) for row in rows]==[0,0,16]
        assert all(float(row['vx'])==114 and int(row['joints'])==16 for row in rows)
        elapsed=[float(row['median_us']) for row in rows]
        assert all(math.isfinite(t) and t>0 for t in elapsed)
        times.append(elapsed)
    result[m+'_median_us']=times
Path('summary.json').write_text(json.dumps(result,indent=2)+'\n')
print('PASS independent baseline and host benchmark',result)
PY
