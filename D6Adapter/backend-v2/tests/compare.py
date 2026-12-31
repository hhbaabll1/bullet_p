"""Replay the frozen Step 13 suite with the same per-component tolerances."""
import sys,csv,math
from pathlib import Path
d=Path(sys.argv[1])
def load(path):
    data={}
    for name,k,n,b,x,q,w,v,o in csv.reader(path.open()):
        key=(k,int(n),int(b))
        states=data.setdefault(name,{})
        assert key not in states
        states[key]=(float(x),2*math.atan2(float(q),float(w)),float(v),float(o))
        assert all(math.isfinite(z) for z in states[key])
    return data
reference=load(d/'sdk.csv')
reference.update(load(d/'source.csv'))
limits={'upper','lower','limit_pair'}
tol=[1e-5,1e-5,1e-4,1e-4]
errors=0
with (d/'summary.csv').open('w') as output:
    out=csv.writer(output)
    out.writerow(['host','solver','reference','case','dx','dangle','dv','domega','pass'])
    for host in ['float','double']:
        samples=load(d/(host+'.csv'))
        for engine,target in [('ext_pgs','sdk_pgs'),('ext_tgs','sdk_tgs'),('ext_pgs','source'),('builtin_pgs','sdk_pgs')]:
            table=samples[engine]
            oracle=reference[target]
            cases=sorted({k for k,n,b in table})
            assert len(cases)==12 and len(table)==12*32*2 and set(table)==set(oracle)
            failed=set()
            for name in cases:
                worst=[0.]*4
                for n in range(1,33):
                    for b in (0,1):
                        key=name,n,b
                        for i,(x,y) in enumerate(zip(table[key],oracle[key])):
                            delta=math.remainder(x-y,2*math.pi) if i==1 else x-y
                            worst[i]=max(worst[i],abs(delta))
                ok=all(a<=b for a,b in zip(worst,tol))
                if not ok:failed.add(name)
                out.writerow([host,engine,target,name,*worst,int(ok)])
            print(host,engine,target,'passed',12-len(failed),'outside',sorted(failed))
            if failed!=(limits if engine=='builtin_pgs' else set()): errors+=1
assert not errors
