export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$R/evidence"
cp -r "$R/inputs" "$R/portable"
cp -r "$W/policy" "$W/rollout"
python3 -B - <<'PY'
from pathlib import Path
import os
r=Path(os.environ['R']);w=Path(os.environ['W'])
for p in [*list((r/'portable').glob('*.csv')),w/'rollout/prepared/home.csv']:
 data=p.read_bytes()
 p.write_bytes(data.replace(b'\r\n',b'\n'))
assert (r/'portable/home.csv').read_bytes()==(w/'rollout/prepared/home.csv').read_bytes()
PY
cp "$H/registry191.csv" "$R/"
