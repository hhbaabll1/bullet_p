"""Use the frozen independent FP32 and SDK inputs with the original comparator."""
import os,sys,shutil,subprocess as sp
from pathlib import Path
A,S,W,R,N=[Path(os.environ[k]) for k in ('A','S','W','R','N')]
out=R/sys.argv[1]
dest=W/sys.argv[1]
dest.mkdir()
out.mkdir()
(dest/'final').symlink_to(W/'release')
(dest/'deps').symlink_to(W/'deps')
shutil.copyfile(N/'baseline.sha256',out/'baseline.sha256')
shutil.copytree(N/'numeric',out/'numeric')
def sub(x,a,b):
    assert x.count(a)==1,(a,x.count(a))
    return x.replace(a,b)
v=(A/'integration-precision-v2/experiments.py').read_text()
v=sub(v,"for label in ['source32','mixed64','host64']:","for label in ['rhs32']"+(" + ['source32','mixed64','host64']" if len(sys.argv)>2 else "")+":")
v=sub(v,"profile='D6J_'+label.upper()","profile='D6J_'+('SOURCE32' if label=='rhs32' else label.upper())")
v=sub(v,"    tmp=w/(job+",r'''    if label=='rhs32':
        x=x.replace('d6v/host.h','d6z/host.h').replace('D6VHostV2 precise','D6ZHostV2 precise').replace('D6V_EXT_HOST,D6V_ABI_V2','D6Z_EXT_HOST,D6Z_ABI_V2')
        x=x.replace("instrument('OK(phases.step(', 'OK(precise.step(')", "instrument('OK(phases.step(w,&opts,sizeof opts,&step,sizeof step))', 'OK(precise.step(w,&opts,sizeof opts,&step,sizeof step,D6Z_RHS32))')")
        assert 'D6Z_RHS32' in x and 'D6J_SOURCE32' in x
    tmp=w/(job+''')
(dest/'compare.py').write_text(v)
sp.run([sys.executable,'-B',dest/'compare.py',dest,out,'phases'],check=True)
import json,csv
print('RHS result',json.loads((out/'rhs32/summary.json').read_text())['phase']['double'])
records=list(csv.DictReader(open(out/'rhs32/phase-deltas.csv')))
for field in ('position_rhs','velocity_rhs'):
    a=[r for r in records if r['precision']=='double' and r['field']==field and r['inside']=='0']
    print(field,len(a),[tuple(r[k] for k in ('case','frame','row','source','v2')) for r in a[:3]])
if len(sys.argv)>2:
    for label in ['native','source32','mixed64','host64']:
        for n in ('summary.json','double.csv','double.phase.csv'):
            assert (out/label/n).read_bytes()==(N/label/n).read_bytes(),(label,n)
    print('Old modes identical')
