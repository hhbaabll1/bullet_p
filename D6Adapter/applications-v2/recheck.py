import os,sys,json,csv,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from trajectory import digest
base=Path(os.environ['H'])
actual=Path(os.environ['R'])
assert __debug__ and actual != base
def data(d):
    return [(r['name'],r['rc'],r['ok'],r['exe_sha256']) for r in map(json.loads,(d/'calls.jsonl').read_text().splitlines())]
for p in ('scalar','simd','win64'):
    d=Path('evidence')/(p+'-final')
    assert data(actual/d)==data(base/d)
    assert (base/d/'compare.tsv').read_bytes()==(actual/d/'compare.tsv').read_bytes()
    assert json.loads((actual/d/'recovery-compare.json').read_text())==json.loads((base/d/'recovery-compare.json').read_text())
    check=[x.relative_to(base) for x in (base/d).rglob('*.csv') if 'mujoco' not in x.name and x.name!='replay-errors.csv']
    assert len(check)==117
    for f in check:assert digest(actual/f)==digest(base/f),f
    rollout=Path('win-rollout') if p=='win64' else Path('closed20')/p
    traces=list((base/rollout).glob('*/closed.npz'))
    assert len(traces)==6
    for src in traces:
        out=actual/src.relative_to(base)
        j=json.loads(out.with_suffix('.json').read_text())
        assert j['route_verified'] and j['exit_code']==0 and (j['guard'] or j['completed'])
        with np.load(src) as a,np.load(out) as b:
            for k in a:assert np.array_equal(a[k],b[k]),(out,k)
    print(p,'MATCH 81 invocations, 117 CSV, six policy records. Preserves standing failure and fall stops.')
if '--sdk' in sys.argv:
    for cfg in ['sdk-release','sdk-checked']:
        for f in ('results.xml','shared.xml'):
            def names(rt):return {t.get('name'):t.get('status') for t in ET.parse(rt/cfg/f).findall('testcase')}
            assert names(actual)==names(base)
    print('Original SDK statuses MATCH, including recorded failures')
