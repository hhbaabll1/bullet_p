"""Informational end-to-end scope cost. Same budget, unequal accuracy, no speed gate."""
from pathlib import Path
import csv,os,statistics as st,subprocess as sp
W,R=[Path(os.environ[x]) for x in ['W','R']]
cpu=min(os.sched_getaffinity(0))
os.sched_setaffinity(0,{cpu})
raw=(R/'budget-release/cost_samples.csv').open('w')
out=(R/'budget-release/cost.csv').open('w')
print('cpu,precision,policy,pair,enabled,median_ns',file=raw)
print('cpu,precision,policy,median_off_ns,median_on_ns,median_pair_pct',file=out)
for p in ['float','double']:
    for m in range(4):
        seq=[[],[]]
        for j in range(10):
            for use in [j%2,1-j%2]:
                env=os.environ.copy()
                env.pop('D6_ENABLE_BLOCK',None)
                if use:env['D6_ENABLE_BLOCK']='1'
                res=sp.run([W/('release/budget/fixture-'+p),W/'release/install/lib/libD6Build.so.2','3',str(m),'4'],capture_output=True,env=env,text=True,check=True)
                rows=list(csv.reader(res.stdout.splitlines()))
                assert len(rows)==4 and len(set(x[1] for x in rows))==1
                values=[int(t) for x in rows for t in x[12:]]
                assert len(values)==128
                dt=st.median(values)
                seq[use].append(dt)
                print(cpu,p,m,j,use,dt,sep=',',file=raw)
        v=st.median([(b/a-1)*100 for a,b in zip(*seq)])
        print(cpu,p,m,st.median(seq[0]),st.median(seq[1]),round(v,2),sep=',',file=out)
