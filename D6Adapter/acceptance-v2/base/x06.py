"""Recheck every ERP group and guide against the current SDK trace."""
import csv,itertools,sys,math
from pathlib import Path
R=Path(sys.argv[1]).resolve()
ref={(c,int(n),int(b)):(float(x),float(v)) for route,c,n,b,x,q,w,v,o in csv.reader((R/'numeric/sdk.csv').open()) if route=='sdk_pgs'}
assert len(ref)==768
table=[]
for p in ['float','double']:
    for route,stem in [('1','one_policy'),('3A','cross_limits')]:
        rows=list(csv.DictReader((R/'tree'/(stem+'_'+p+'.csv')).open()))
        assert len(rows)==1152
        for c,k,erp in itertools.product(('upper','lower','limit_pair'),range(3),(.125,.375)):
            samples={(int(x['frame']),int(x['body'])):x for x in rows if x['scene']==c and int(x['path'])==k and float(x['erp'])==erp}
            assert set(samples)==set(itertools.product(range(1,33),[0,1]))
            dx=dv=0
            ok=True
            for (n,b),x in samples.items():
                expect=ref[c,n,b]
                assert all(math.isfinite(float(y)) for key,y in x.items() if key!='scene')
                assert (float(x['ref_x']),float(x['ref_v']))==expect
                dx=max(dx,abs(float(x['x'])-expect[0]))
                dv=max(dv,abs(float(x['v'])-expect[1]))
                ok &= float(x['diagonal'])==.5
                if n==1:
                    ok &= abs(float(x['native_p']))==2*erp
                    if k:ok &= float(x['native_v'])==0
                other=samples[(n,1-b)]
                ok &= all(x[a]==other[a] for a in ['d0_p','d0_v','d1_p','d1_v','diagonal','native_p','native_v'])
            first=samples[(1,0)]
            ok &= dx<=1e-5 and dv<=1e-4
            table.append([route,p,c,k,erp,len(samples),dx,dv,first['native_p'],first['native_v'],first['diagonal'],int(ok)])
with (R/'x06.csv').open('w',newline='') as f:
    out=csv.writer(f)
    out.writerow('route precision scene path erp states dx dv native_p native_v diagonal pass'.split())
    out.writerows(table)
print('X06 samples',sum(x[5] for x in table),'groups',len(table),'max dx',max(x[6] for x in table),'max dv',max(x[7] for x in table))
assert len(table)==72 and all(x[-1] for x in table)
