"""Reject a changed backend, matrix, failure count or residual across interfaces."""
import subprocess,sys
from pathlib import Path
out=Path(sys.argv[3])
out.mkdir(exist_ok=True)
with (out/'direct.log').open('wb') as stdout,(out/'direct.err').open('wb') as stderr:
    p=subprocess.run([sys.argv[1],'--phases'],stdout=stdout,stderr=stderr)
q=subprocess.run([sys.argv[2],sys.argv[4],str(out/'external.csv')])
if q.returncode:raise RuntimeError("external domain reproduction failed")
def read(path):
    return [r.split(',') for r in path.read_text().splitlines() if r.startswith(('matrix,','status,','fallback,'))]
x,y=read(out/'direct.log'),read(out/'external.csv')
import math
def compare(i,j):
    if i==j:return True
    try:return float(i)==float(j)
    except ValueError:return False
fail=[]
for i,(a,b) in enumerate(zip(x,y)):
    if len(a)!=len(b) or not all(compare(u,v) for u,v in zip(a,b)):
        fail.append((i,a,b))
(out/'differences.txt').write_text('\n'.join(str(f) for f in fail[:40]))
if len(x)!=1606 or len(y)!=1606 or fail:
    raise ValueError((len(x),len(y),len(fail),fail[:2]))
print("DIRECT VS IPC MATCH records=1606 original_exit=%d (comparison only)"%p.returncode)
for r in x:
    if r[0]!='matrix':print(','.join(r))
