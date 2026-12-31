"""A replay is valid only if the original failure, protection or completion repeats."""
from pathlib import Path
import os,numpy as np,json
from trajectory import digest
def compare(base,probe):
    traces=list(base.glob('*/*/closed.npz'))
    assert len(traces)==6
    for src in sorted(traces):
        dst=probe/src.relative_to(base)
        with np.load(src) as a,np.load(dst) as b:
            for key in a.files:assert np.array_equal(a[key],b[key]),(dst,key)
        for f in src.parent.glob('*.csv'):
            assert digest(f)==digest(dst.parent/f.name),dst.parent/f.name
        x,y=[json.loads(k.with_suffix('.json').read_text()) for k in (src,dst)]
        for k in ('actual_steps','completed','guard','submitted','exit_code','route_verified','requested_ticks'):
            assert x[k]==y[k],(dst,k)
        if x['exit_code']:
            assert (src.parent/'stderr.log').read_bytes()==(dst.parent/'stderr.log').read_bytes()
        print(src.parent.relative_to(base).as_posix(),'MATCH',x['actual_steps'],x['exit_code'],x['guard'])
if __name__=='__main__':
    p=Path(os.environ['R'])
    compare(p/'duration/long',Path((p/'rerun.log').read_text().splitlines()[0].split(' ',1)[1])/'long')
