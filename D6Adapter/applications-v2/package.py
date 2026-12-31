"""Package the original Linux scalar binaries and frozen data for private, offline replay."""
from pathlib import Path
import trajectory
import json,shutil,os,hashlib,subprocess,sys
A,W,R,S=[Path(os.environ[k]) for k in ('A','W','R','S')]
base=W/'Applications20'
orig=R/'evidence/scalar-final'
base.mkdir(exist_ok=True)
(base/'bin').mkdir(exist_ok=True)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for line in (orig/'calls.jsonl').read_text().splitlines():
    row=json.loads(line);src=Path(row['command'][0])
    assert digest(src)==row['exe_sha256']
    shutil.copy2(src,base/'bin'/src.name)
assert len(list((base/'bin').iterdir()))==43
for d in ('bench/oracle','bench/full','bench/contact','bench/recovery-controlled','portable'):
    shutil.copytree(R/d,base/d,dirs_exist_ok=True)
for src in (S/'run_apps.py',S/'trajectory.py',R/'registry191.csv'):shutil.copy2(src,base)
(base/'README.txt').write_text("""Private Linux x86_64 replay. Original D6, original Bullet, no SDK or network.
Use bash replay.sh /absolute/new-directory . Requires Python 3.10+ and system C++ runtime.
Checks process exits and scalar CSV data except pgs_us and correction_us, NOT all physics thresholds.
Standing contact fails. Walking guard trips. Recovery here uses scripted targets.
No final policy, automatic stand-up, GUI, native Windows, or new D6Adapter backends.
Keep in the original private research environment. Consult upstream licenses before redistribution.
""")
paths=sorted(f for f in orig.rglob('*.csv') if 'mujoco' not in f.name and f.name!='replay-errors.csv' and f.relative_to(orig).parts[0] in ('bench','full','contact','walk','recovery'))
assert len(paths)>50
(base/'expected.txt').write_text(''.join(trajectory.digest(p)+'  '+str(p.relative_to(orig))+'\n' for p in paths))
(base/'replay.sh').write_text("""#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")" && pwd -P)
out=$(realpath -m "${1:?provide a new output directory}")
test ! -e "$out"
(cd "$root";sha256sum --quiet -c FILES.txt)
python3 -B "$root/run_apps.py" --root "$root" --apps "$root/bin" --standalone "$root/bin" --out "$out" --registry "$root/registry191.csv"
python3 -B "$root/trajectory.py" "$out"
""".replace('\\$','$'))
(base/'FILES.txt').write_text(''.join(digest(p)+'  '+str(p.relative_to(base))+'\n' for p in sorted(base.rglob('*')) if p.is_file() and p.name!='FILES.txt'))
archive=R/'Applications20-linux-x86_64.tar.gz'
subprocess.run(['tar','-czf',str(archive),'-C',str(W),base.name],check=True)
print(archive.name,digest(archive))
