import json, math,csv,collections
from pathlib import Path
D=Path(__file__).resolve().parent
with (D/"baseline-field-changes.csv").open('w',newline='') as out:
    w=csv.writer(out)
    w.writerow(('build','route','field','changed_samples','max_abs','scene','frame'))
    for build in ('float','double'):
        path=D/build/'traces'
        c=collections.Counter()
        best={}
        for scene in json.loads((path/'summary.json').read_text())['trace_sha256']:
            fname=scene+'.csv'
            a=list(csv.DictReader((D.parent/'baseline'/build/fname).open()))
            b=list(csv.DictReader((path/fname).open()))
            assert len(a)==len(b)
            for x,y in zip(a,b):
                assert x['route']==y['route']
                for k in x:
                    if x[k]==y[k]:continue
                    route=x['route']
                    assert route!='sdk'
                    e=abs(float(x[k])-float(y[k]))
                    if not e:continue
                    c[route,k]+=1
                    best[route,k]=max(best.get((route,k),(-1,'',0)),(e,scene,int(x['frame'])))
        for (route,k),n in sorted(c.items()):
            w.writerow((build,route,k,n,*best[route,k]))
        print(build,"fields",sorted({k for route,k in c}),"max",sorted(((v[0],k) for k,v in best.items()),reverse=True)[:4])
