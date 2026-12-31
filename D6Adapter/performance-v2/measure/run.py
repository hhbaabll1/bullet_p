import csv,statistics as st,subprocess,itertools,sys,random,math,json,time
from pathlib import Path
R,W=map(Path,sys.argv[1:])
R.mkdir()
def out(file,rows):
    with (R/file).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def q(a,p):return sorted(a)[math.ceil(len(a)*p)-1]
def ci(x):
    g=random.Random(20261219)
    z=[st.median(g.choices(x,k=len(x))) for i in range(5000)]
    return q(z,.025),q(z,.975)
pairs=[]
points=[]
runs=[]
t=time.monotonic()
with (R/'cycles.csv').open('w') as f:
    f.write('precision,block,side,version,mode,sample,cycle,ns\n')
    for p in ['float','double']:
        for i in range(10):
            for j,v in enumerate(['base','new','new','base'][::1 if i%2==0 else -1]):
                res=subprocess.run([W/v/('prep_'+p),(W/(v+'.provider')).read_text().strip(),str(i)],capture_output=True,text=True,check=True)
                cold,rss,m,n=map(int,res.stderr.strip().split(','))
                row=dict(precision=p,block=i,side=j,version=v)
                runs.append(dict(row,cold_ns=cold,peak_kib=rss))
                values=[[] for _ in range(4)]
                for line in res.stdout.splitlines():
                    mode,s,c,ns=map(int,line.split(','))
                    f.write(f'{p},{i},{j},{v},'+line+'\n')
                    values[mode].append(ns)
                for label,x in zip(['provider','session','v2','adapter'],values):
                    assert (m,n,len(x))==(238,459,160)
                    points.append(dict(row,mode=label,ns_per_pose=st.median(x)/m,ns_per_row=st.median(x)/n,cycle_p95_us=q(x,.95)/1000))
        for mode in ['provider','session','v2','adapter','open_acquire']:
            for metric in (['cold_ns'] if mode=='open_acquire' else ['ns_per_pose','cycle_p95_us']):
                data=[r for r in (runs if metric=='cold_ns' else points) if r['precision']==p and r.get('mode',mode)==mode]
                vals,aa=[],[]
                for v in ['base','new']:
                    sample=[r[metric] for r in data if r['version']==v]
                    vals.append([st.median(sample[i:i+2]) for i in range(0,20,2)])
                    aa += [abs(sample[j+1]/sample[j]-1) for j in range(0,20,2)]
                ratios=[b/a for a,b in zip(*vals)]
                lo,hi=ci(ratios)
                pairs.append(dict(precision=p,mode=mode,metric=metric,before=st.median(vals[0]),after=st.median(vals[1]),ratio=st.median(ratios),low=lo,high=hi,aa_p95=q(aa,.95)))
out('cold.csv',runs)
out('points.csv',points)
out('paired.csv',pairs)
print('MATCH 238 poses 459 rows across all four interfaces, 80 process starts, peak KiB',max(x['peak_kib'] for x in runs),'elapsed',time.monotonic()-t)
