#!/usr/bin/env python3
"""Fresh balanced confirmations at already frozen legacy costs and double budgets."""
from pathlib import Path
import csv,sys,math,json,statistics as st,hashlib,random,os,time,subprocess as sp
w,r=(Path(t).resolve(strict=True) for t in sys.argv[1:])
if not __debug__:raise RuntimeError("assertions required")
assert os.sched_getaffinity(0)=={2}
out=r/'confirmation'
out.mkdir()
cost=w/'cost'
_,old,new=[Path(t) for t in (cost/'inputs.txt').read_text().splitlines()]
def verify():
    for path in ['bins.sha256','inputs.sha256']:
        sp.run(['sha256sum','--quiet','-c',path],cwd=cost,check=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(name,items):
    with (out/name).open('x',newline='') as h:
        wr=csv.DictWriter(h,list(items[0]));wr.writeheader();wr.writerows(items)
def p95(raw):return sorted(raw)[math.ceil(len(raw)*.95)-1]
def ci(samples):
    gen=random.Random(20261221)
    v=sorted(st.median(gen.choices(samples,k=len(samples))) for _ in range(5000))
    return v[124],v[4874]
verify()
best=r/'cost/best.csv'
pin=sha(best)
(out/'frozen.sha256').write_text(pin+'  cost/best.csv\n')
with best.open() as h:choices={(i['impl'],i['precision'],i['route'],i['target']):i for i in csv.DictReader(h)}
with (r/'cost/grid.csv').open() as h:grid={(i['impl'],i['precision'],i['route'],i['k']):i for i in csv.DictReader(h)}
def specs(a,t):
    v,p,route=a
    point=choices[*a,t]
    assert int(point['qualified'])==1
    k=point['k']
    record=grid[*a,k]
    assert record[t]=='1' and record['repeatable']=='1'
    if v=='source':cmd=[cost/'source','plain',k]
    else:cmd=[cost/v/('cost_'+p),route,k,(new if v=='after' else old)/'lib/libD6Build.so.2']
    return list(map(str,cmd)),record
def pair(name,target,arm,block):
    cmd,pt=specs(arm,target)
    ret=sp.run(cmd,timeout=100,capture_output=True,text=True,cwd=cost)
    print(json.dumps(dict(name=name,target=target,arm=arm,block=block,cmd=cmd,code=ret.returncode,
                          stdout=ret.stdout,stderr=ret.stderr)),file=log,flush=True)
    ret.check_returncode()
    vals=ret.stdout.strip().split(',')
    assert len(vals)==46 and vals[0]==pt['route'] and vals[1]==pt['k'] and vals[6]==pt['state_hash']
    assert all(float(vals[k])==float(pt[key]) for k,key in enumerate(('x_m','speed_m_s','gap_m','tip_m'),2))
    assert all(0<float(z)<1e9 for z in vals[9:])
    return st.median(map(float,vals[9:14])),list(map(float,vals[14:]))
jobs={}
for t in ['loose','strict']:
    for v,p,n,goal in sorted(choices):
        if v=='before' and p=='double' and goal==t:
            jobs[n,t]=[('before',p,n),('after',p,n)]
    for p in ['float','double']:
        jobs['source_vs_si_'+p,t]=[('source','float','plain'),('after',p,'si')]
assert len(jobs)==26
blocks=[]
tails={}
dur=time.monotonic()
with (out/'commands.jsonl').open('x') as log:
    for b in range(10):
        print('block',b,'elapsed',round(time.monotonic()-dur,2),os.getloadavg(),flush=True)
        seq=list(jobs)
        random.Random(20261221+b).shuffle(seq)
        for n,t in seq:
            costs=[[],[]]
            pattern='ABBA' if b%2==0 else 'BAAB'
            for side in pattern:
                idx=int(side=='B')
                x,s=pair(n,t,jobs[n,t][idx],b)
                costs[idx].append(x)
                tails.setdefault((n,t,idx),[]).extend(s)
            a,c=map(st.mean,costs)
            blocks.append(dict(route=n,target=t,block=b,pattern=pattern,ref_us=a,us=c,ratio=c/a,
                 ref_noise=abs(costs[0][0]-costs[0][1])/a,noise=abs(costs[1][0]-costs[1][1])/c))
verify()
assert sha(best)==pin
save('blocks.csv',blocks)
final=[]
for (n,t),arms in jobs.items():
    v=[e for e in blocks if (e['route'],e['target'])==(n,t)]
    ratios=[e['ratio'] for e in v]
    low,high=ci(ratios)
    qs=[specs(arm,t)[1] for arm in arms]
    aa=max(p95([e[k] for e in v]) for k in ('noise','ref_noise'))
    fp=[p95(tails[n,t,j]) for j in [0,1]]
    mid=st.median(ratios)
    final.append(dict(route=n,target=t,ref_k=qs[0]['k'],k=qs[1]['k'],
        ref_us=st.median(e['ref_us'] for e in v),us=st.median(e['us'] for e in v),
        ref_p95=fp[0],p95=fp[1],ratio=mid,low=low,high=high,noise_p95=aa,wins=sum(z<1 for z in ratios),
        watch_3pct=int(low>1.03),tail_watch_5pct=int(fp[1]/fp[0]>1.05),
        direction='higher' if low>1 and mid>1+aa else 'lower' if high<1 and mid<1-aa else 'unresolved'))
save('summary.csv',final)
print('confirmation',len(final),'watch',[(v['route'],v['target']) for v in final if v['watch_3pct']])
