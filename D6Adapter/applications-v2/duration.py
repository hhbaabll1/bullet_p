"""Only controller samples are synchronized. Keep runtime CSV count separate on partial ticks."""
import os,csv,json,hashlib,shutil
from pathlib import Path
import numpy as np
def collect(src,dest):
    dest.mkdir(parents=True)
    store={}
    for f in sorted(src.glob('*/*/*')):
        if not f.is_file():continue
        path=f.relative_to(src)
        store[path.as_posix()]=hashlib.sha256(f.read_bytes()).hexdigest()
        if f.name.endswith('-walking-joints.csv'):continue
        out=dest/path
        out.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(f,out)
    (dest/'raw-sha256.json').write_text(json.dumps(store,indent=2)+'\n')
    shutil.copy2(src.parent/'long.log',dest/'long.log')
def summary(d):
    manifest=json.loads((d/'raw-sha256.json').read_text())
    assert all((not (d/k).exists() and k.endswith('-walking-joints.csv')) or hashlib.sha256((d/k).read_bytes()).hexdigest()==h for k,h in manifest.items())
    result=[]
    for p in ('scalar','simd','win64'):
        for profile in ('bullet-mjcf-dantzig','d6-reference'):
            f=d/p/profile
            j=json.loads((f/'closed.json').read_text())
            assert not j['original_final'] and j['requested_ticks']==750
            assert j['onnx_sha256']=='40f7af33cc67218a9b5dc8c8daa4dc0c52260dfcbb76d8a71f66335cd254dec2'
            b=profile.split('-')[0]
            with np.load(f/'closed.npz') as z:
                assert int(z['states'][-1,0])==j['actual_steps'] and len(z['action'])==j['submitted']
                assert all(np.isfinite(z[k]).all() for k in ('states','obs','action','target'))
                phase=str(z['phase'][-1])
            with (f/(b+'-walking.csv')).open(newline='') as h:tab=list(csv.DictReader(h))
            assert j['actual_steps']<=len(tab)<=j['actual_steps']+4
            msg=(f/'stderr.log').read_text(errors='replace')
            if j['completed']:
                state='COMPLETED'
                assert j['actual_steps']==3000 and j['submitted']==750 and not j['guard'] and phase=='stop'
            elif j['guard']:
                state='GUARD'
                assert j['actual_steps']<3000
            else:
                assert j['exit_code'] and 'error' in j and 'Could not run walking scene' in msg
                state='ERROR'
            if state!='ERROR':assert j['route_verified'] and j['exit_code']==0
            result.append([p,profile,state,j['submitted'],j['actual_steps'],len(tab),phase])
    return result
if __name__=='__main__':
    r=Path(os.environ['R'])
    collect(r/'duration/long',r/'accepted/long')
    for row in summary(r/'accepted/long'):print(*row)
