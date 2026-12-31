"""Match the protected Step 1 SI vs direct-source claim. Freeze budgets first."""
from pathlib import Path
import csv,math,statistics as st,random,sys,json,subprocess as sp
R,W=map(Path,sys.argv[1:])
def rows(f):
    with f.open(newline='') as h:return list(csv.DictReader(h))
scan=rows(R/'cost/best.csv')
with Path(__file__).with_name('step01.tsv').open(newline='') as f:
    previous=list(csv.DictReader(f,delimiter='\t'))
ref=[r for r in previous if r['target']=='strict' and r['mode']=='plain' and
     (r['impl']=='original' or (r['impl']=='external' and r['precision']=='float' and r['backend']=='pgs' and r['version']=='after'))]
assert len(ref)==2 and float(ref[1]['step_us'])<float(ref[0]['step_us'])
out=R/'protected'
out.mkdir()
def verify():
    for file in ['inputs.sha256','bins.sha256']:
        sp.run(['sha256sum','--quiet','-c',file],check=True,cwd=W)
def save(k,items):
    with (out/k).open('x',newline='') as f:
        w=csv.DictWriter(f,list(items[0]));w.writeheader();w.writerows(items)
verify()
O,B,T=map(Path,(W/'inputs.txt').read_text().splitlines())
raw=[]
comp=[]
def qt(x,p):return sorted(x)[math.ceil(p*len(x))-1]
def interval(r):
    rng=random.Random(20261219)
    vals=[st.median(rng.choices(r,k=len(r))) for _ in range(5000)]
    return qt(vals,.025),qt(vals,.975)
with (out/'commands.jsonl').open('x') as log:
    for target in ['loose','strict']:
        # The two arms must independently qualify. Never pick k on the validation samples.
        def point(impl,route):
            p,=[r for r in scan if r['impl']==impl and r['precision']=='float' and r['route']==route and r['target']==target]
            assert int(p['qualified'])
            return p
        a,b=point('source','plain'),point('after','si')
        results=[[],[]]
        tails=[[],[]]
        for block in range(10):
            duo=[[],[]]
            for slot,arm in enumerate([0,1,1,0][::1 if block%2==0 else -1]):
                q=[a,b][arm]
                k=q['k']
                cmd=[W/'after/cost_float','si',k,T/'lib/libD6Build.so.2'] if arm else [W/'source','plain',k]
                res=sp.run(cmd,capture_output=True,text=True,cwd=W)
                print(json.dumps(dict(cmd=list(map(str,cmd)),block=block,slot=slot,target=target,code=res.returncode,stdout=res.stdout,stderr=res.stderr)),file=log)
                res.check_returncode()
                x=res.stdout.strip().split(',')
                assert len(x)==46 and x[:2]==[q['route'],k]
                assert all(float(x[i])==float(q[key]) for i,key in [(2,'x_m'),(3,'speed_m_s'),(4,'gap_m')])
                assert all(0<float(v)<1e9 for v in x[9:])
                us=st.median(map(float,x[9:14]))
                frames=list(map(float,x[14:]))
                duo[arm].append(us)
                tails[arm]+=frames
                raw.append(dict(target=target,block=block,slot=slot,impl=q['impl'],route=q['route'],k=k,median_us=us,p95_us=qt(frames,.95),hash=x[6]))
            for i in range(2):results[i].append(st.median(duo[i]))
        for impl in ['source','after']:
            assert len({x['hash'] for x in raw if x['target']==target and x['impl']==impl})==1
        ratios=[b1/a1 for a1,b1 in zip(*results)]
        lo,hi=interval(ratios)
        comp.append(dict(target=target,source_k=a['k'],si_k=b['k'],source_us=st.median(results[0]),si_us=st.median(results[1]),
                         source_p95=qt(tails[0],.95),si_p95=qt(tails[1],.95),si_over_source=st.median(ratios),
                         low=lo,high=hi,si_wins=sum(r<1 for r in ratios)))
verify()
save('launches.csv',raw)
save('paired.csv',comp)
print(comp)
if comp[1]['high']>=1:sys.exit(3)
