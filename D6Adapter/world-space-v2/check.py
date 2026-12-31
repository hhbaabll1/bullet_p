"""Check an unpacked SDK's ctest files. No baseline files or server paths needed."""
import csv,math,sys
from pathlib import Path
assert __debug__
d=Path(sys.argv[1])
for name in ('four','far'):
    frames={}
    for row in csv.DictReader((d/(name+'-frames.csv')).open()):
        assert all(math.isfinite(float(v)) for v in row.values())
        k=tuple(row[v] for v in 'policy driver tgs_float capped reverse switching idle route frame offset'.split())
        assert k not in frames
        frames[k]=row
    assert len(frames)==(11184 if name=='four' else 12024)
    maxima=[0.]*4
    n=0
    for k,r in frames.items():
        if not int(k[-1]):continue
        a=frames[k[:-1]+('0',)]
        assert all(a[u]==r[u] for u in r if u not in ('a','b','c','id','offset'))
        for j,fields in enumerate(['a b c','va vb vc','total_p total_v','external point fixed']):
            maxima[j]=max(maxima[j],*(abs(float(r[v])-float(a[v])) for v in fields.split()))
        n+=1
    assert n==(6624 if name=='four' else 7464)
    assert all(x<=y for x,y in zip(maxima,[1e-5,1e-4,2e-5,2e-5]))
    print(name,n,'paired frames, peak dx / dv / impulse / force*dt',*maxima)
