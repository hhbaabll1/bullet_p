#!/usr/bin/env bash
# Run on the 4090 host. Each invocation owns a freshly allocated build and result directory.
set -euo pipefail
umask 077
ulimit -c 0
export GIT_OPTIONAL_LOCKS=0 LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 PATH="$HOME/.local/bin:$PATH"
export CMAKE_GENERATOR='Unix Makefiles'
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONOPTIMIZE
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
id="acceptance19-$(date +%Y%m%d-%H%M%S)-$$"
W="$A/build/$id"
R="$A/results/$id"
mkdir "$R" "$W"
echo "$R"
(cd "$S";sha256sum -c --quiet SOURCE.sha256)
verify(){
    for k in history-v2 tree-v2 lifecycle-v2 contact-v2 tgs-v2 interleaved-v2 mode-one-v2 phase-v2 cache-v2 row-v2 backend-v2 preprocessing-v2 construction-v2 host-hooks-v1 original-v2 external-v2;do
      (cd "$A/$k";sha256sum -c --quiet SOURCE.sha256)
    done
    bash "$A/results/build-retirement-20261218-40/runner/verify.sh" --full
}
trial(){
    local name=$1 rc=0
    shift
    printf '%q ' "$@" >> "$R/jobs.sh"
    echo >> "$R/jobs.sh"
    "$@" >"$R/$name.log" 2>&1 || rc=$?
    echo "$rc" > "$R/$name.rc"
    echo "$name $rc"
    # Preserve each runner's own status. Proceed to independent evidence after a failed assertion.
    case "$name:$rc" in
        *:0|release:8|checked-tests:8|history:8|numeric:1|gate:3) ;;
        *) tail -10 "$R/$name.log";exit "$rc";;
    esac
}
verify >"$R/before.log" 2>&1
echo 0 >"$R/before.rc"
trial host bash "$S/base/host.sh" "$R" "$W"
for k in tree original history;do
    trial "$k" bash "$A/$k-v2/tools/test.sh" "$R/$k" "$W/$k" normal
done
trial sanitized bash "$A/tree-v2/tools/test.sh" "$R/sanitized" "$W/sanitized" sanitized
trial numeric bash "$S/numeric/run.sh" "$R/numeric" "$W/numeric" "$W/tree"
trial sync python3 -B "$S/numeric/sync.py" "$R/numeric" "$W/numeric"
trial x06 python3 -B "$S/base/x06.py" "$R"
trial feature-probe bash "$S/features/probe.sh" "$R" "$W/feature-probe"
trial boundary python3 -B "$S/boundary/probe.py" "$R" "$W/tree"
trial profile bash "$S/profile/run.sh" "$R/profile" "$W/profile"
trial checked bash "$S/checked/build.sh" "$R/checked" "$W/checked"
trial release env LOCAL_CHECKED= bash "$S/sdk/run.sh" "$R/sdk" "$W/sdk"
trial checked-tests env LOCAL_CHECKED="$W/checked/input/physx/bin/linux.x86_64/checked" bash "$S/sdk/run.sh" "$R/checked-sdk" "$W/checked-sdk"
for n in sdk checked-sdk;do
    trial "diagnose-$n" python3 -B "$S/sdk/diagnose.py" "$R/$n" "$W/$n"
done
trial control python3 -B "$S/sdk/control.py" "$R" "$W"
trial matrix python3 -B "$S/features/matrix.py" "$R"
verify >"$R/after.log" 2>&1
echo 0 >"$R/after.rc"
trial gate python3 -B "$S/gate.py" "$R"
exit "$(cat "$R/gate.rc")"
