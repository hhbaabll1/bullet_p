#!/usr/bin/env bash
# Independent source contact regressions and same-input adapter replays.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
I=$1
[[ "$I" =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
W="$A/build/$I"
R="$A/results/$I"
[[ "$(realpath "$R")" == "$R" && "$(realpath "$W")" == "$W" ]] || exit 2
mkdir "$R/complex"
cd "$R/complex"
export TMPDIR="$PWD"
base="$A/build/step01-20261215-122702-3tByYx/linux_precise/bridge"
cat > original.sha256 <<EOF
fc963ca4fcd827f5d72ba17f98e57bc235e282e0281117791c4974df16f2724c  $base/TestPhysXPGSAnisotropicContact
51b3480b40f1792079545e72cc1d926df35d321a760fdfba660c13c3e16aa012  $base/TestPhysXPGSAnisotropicRolling
f5b3273507335e442bf96bbacc74899afaf23356baab84bd916a339f0d865e43  $base/TestPhysXPGSKinematicContact
e1d182d9e659d37283dbb8be93fcb828de29ea374523f448e74f970bf0753218  $base/TestPhysXPGSTorsionalContact
91b8e8f69736ed1a903ad7d9fed403ed88fd9f337deeb7a32b08cf233ef03856  $base/TestPhysXPGSContactMotion
EOF
sha256sum -c original.sha256
exec 4>commands.txt
BASH_XTRACEFD=4
set -x
for i in AnisotropicContact AnisotropicRolling KinematicContact TorsionalContact ContactMotion; do
    "$base/TestPhysXPGS$i" >"original-$i.log" 2>&1
    test -s "original-$i.log"
done
for m in float double;do
    for t in complex_contacts platform_ccd rolling articulation articulation_example endurance;do
        "$W/$m/$t" "$W/install/prep/lib/libD6Prep.so.1.0.0" > "$m-$t.log" 2>&1
    done
done
set +x
python3 -B - <<'PY'
from pathlib import Path
import re,json
out={'original_independent':5}
for m in ('float','double'):
    log=Path('../'+m+'/test.log').read_text().splitlines()
    transcript=[re.sub(r'^\d+: ', '', line) for line in log]
    items={}
    for n in ('complex_contacts','platform_ccd','rolling','articulation','articulation_example','endurance'):
        lines=Path(m+'-'+n+'.log').read_text().splitlines()
        if not lines or ' PASS ' not in lines[-1] or not all(l in transcript for l in lines):
            raise RuntimeError((m,n,'inconsistent replay'))
        items[n]=lines[-1]
    out[m]=items
Path('summary.json').write_text(json.dumps(out,indent=2)+'\n')
print('PASS complex independent=5 precise_replays=12')
PY
