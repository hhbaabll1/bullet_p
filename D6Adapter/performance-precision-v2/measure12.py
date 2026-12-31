#!/usr/bin/env python3
"""Equal-error cost on the frozen chain and shared worlds. Linux, CPU 2."""
from collections import defaultdict, Counter
from pathlib import Path
import csv, json, math, os, random, statistics, subprocess as sp, sys, time, hashlib, platform
if not __debug__:raise RuntimeError('assertions required')
action=sys.argv[1]
w,r,i=[Path(z).resolve(strict=True) for z in sys.argv[2:5]]
assert action in ('smoke','run') and os.sched_getaffinity(0)=={2}
quick=action=='smoke'
out=r/('smoke' if quick else 'precision')
out.mkdir()
start=time.monotonic()
seed=20261221
rng=random.Random(seed)
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
latest=i/'lib/libD6Build.so.2'
c=w/'cost'
p=w/'precision/bin'
ipc=Path((c/'inputs.txt').read_text().splitlines()[0])/'lib/libD6Prep.so.1.0.0'
def verify():
    for path in [r/'precision-build/inputs.sha256',c/'inputs.sha256',c/'bins.sha256']:
        sp.run(['sha256sum','--quiet','-c',path],cwd=c,check=True)
def dump(name,data):
    (out/name).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
def save(name,items):
    if not items:return
    with (out/name).open('x',newline='') as f:
        t=csv.DictWriter(f,list(items[0]))
        t.writeheader();t.writerows(items)
def p95(t):return sorted(t)[math.ceil(len(t)*.95)-1]
med=statistics.median
def limits(x,g,v):return int(max(x,g)<=.001 and v<=.05),int(max(x,g)<=.0001 and v<=.005)
verify()
dump('environment.json',dict(time=time.strftime('%FT%T%z'),platform=platform.platform(),cpu=sorted(os.sched_getaffinity(0)),
     seed=seed,smoke=quick,load=os.getloadavg(),definitions=dict(chain='single k, TGS k+1, phase k+k',
     shared='PGS k+k/2 sweeps, TGS and paired k positions plus k/2 velocities',frames=40,warmup=8)))
bases=['default','source32','mixed64','host64']
profiles=bases+['mixed64_relative64','host64_relative64','mixed64_grid32','host64_grid32']
chain=['bullet','builtin_pgs','builtin_tgs','si','pgs','pgs_warm','tgs','tgs_warm','phase','phase_warm','phase_restart']
cases=[]
for route in chain:
    available=profiles if route.startswith('phase') else bases if route in chain[4:8] else bases[:1]
    cases.extend(('chain',route,tag) for tag in available)
for who in ['source','ipc']:
    for mode in ['plain','warm','restart']:
        cases.append(('chain',who+'_'+mode,'original32'))
for n in ('1','2','3A','3B'):
    for mode in (['single','paired','restart'] if n in ('1','3A') else ['single']):
        for tag in (bases if mode=='single' else profiles[:6]):
            cases.append(('shared',n+'_'+mode,tag))
assert len(cases)==90 and len(set(cases))==len(cases)
def label(case):
    return dict(zip(('world','route','profile'),case))
def spec(case,k):
    world,route,tag=case
    row=0 if tag=='original32' else bases.index(tag.split('_')[0])
    coord=1 if 'relative' in tag else 2 if 'grid' in tag else 0
    if world=='shared':
        n,mode=route.split('_')
        return [p/'shared',latest,['1','2','3A','3B'].index(n)+1,['single','paired','restart'].index(mode)+1,5,row,coord,k]
    if tag=='original32':
        who,mode=route.split('_')
        return [c/who,mode,k]+([ipc] if who=='ipc' else [])
    if tag=='default':return [c/'after/cost_double',route,k,latest]
    return [p/'chain',route,k,latest,row,coord]
log=(out/'commands.jsonl').open('x')
raw=[]
def run(case,k,stage,block,slot):
    cmd=list(map(str,spec(case,k)))
    t=time.monotonic()
    proc=sp.run(cmd,capture_output=True,text=True,timeout=100,cwd=w)
    print(json.dumps(dict(stage=stage,block=block,slot=slot,case=case,k=k,cmd=cmd,code=proc.returncode,seconds=time.monotonic()-t,
                          stdout=proc.stdout,stderr=proc.stderr)),file=log,flush=True)
    assert not proc.returncode,(cmd,proc.returncode,proc.stderr[:500])
    records=[line.split(',') for line in proc.stdout.strip().splitlines()]
    if case[0]=='chain':
        a,=records
        assert len(a)==46 and a[1]==str(k)
        x,v,g=map(float,a[2:5]);rss=int(a[7]);child=int(a[8])
        physics=a[2:7]
        times=list(map(float,a[9:14]))
        frames=list(map(float,a[14:]))
        fingerprint=a[6]
    else:
        assert len(records)==5 and all(len(z)==44 and int(z[0])==j and z[1:11]==records[0][1:11] for j,z in enumerate(records))
        a=records[0];physics=a[1:11]
        x,g,v=map(float,a[2:5])
        fingerprint=a[1]
        rss=max(int(z[11]) for z in records);child=0
        groups=[[float(t)*.001 for t in z[12:]] for z in records]
        frames=sum(groups,[])
        times=[statistics.mean(q) for q in groups]
    assert all(math.isfinite(t) and t>0 for t in times+frames) and rss>0
    assert all(math.isfinite(t) and t>=0 for t in (x,g,v))
    assert len(fingerprint)==16
    loose,strict=limits(x,g,v)
    d=dict(**label(case),k=k,stage=stage,block=block,slot=slot,x_m=x,gap_m=g,speed_m_s=v,hash=fingerprint,
           signature='|'.join(physics),loose=loose,strict=strict,us=med(times),p95_us=p95(frames),peak_kib=rss,
           child_peak_kib=child,frames=frames)
    raw.append({j:z for j,z in d.items() if j!='frames'})
    return d
def stats(group):
    return dict(us=med(d['us'] for d in group),p95_us=p95([s for d in group for s in d['frames']]),
                peak_kib=max(d['peak_kib'] for d in group),child_peak_kib=max(d['child_peak_kib'] for d in group))
def progress(*msg):print(*msg,round(time.monotonic()-start,2),os.getloadavg(),flush=True)
budgets=(4,8,16,32,64,128) if not quick else (4,128)
grid=defaultdict(list)
allpoints=[(case,k) for case in cases for k in budgets]
rng.shuffle(allpoints)
for b in range(1 if quick else 4):
    progress('scan',b)
    for slot,(case,k) in enumerate(allpoints if b%2==0 else allpoints[::-1]):
        grid[case,k].append(run(case,k,'scan',b,slot))
    if b==1:rng.shuffle(allpoints)
table={}
for (case,k),samples in sorted(grid.items()):
    d=samples[0]
    assert len({q['signature'] for q in samples})==1,(case,k)
    table[case,k]=dict(**label(case),k=k,**{a:d[a] for a in ['x_m','gap_m','speed_m_s','hash','signature','loose','strict']},
                       **stats(samples))
save('grid.csv',list(table.values()))
if quick:
    log.close()
    verify()
    progress('PASS smoke',len(table))
    sys.exit(0)
targets=['loose','strict']
selected={}
winners=[]
for case in cases:
    for target in targets:
        valid=[table[case,k] for k in budgets if table[case,k][target]]
        best=min(valid,key=lambda t:(t['us'],t['k'])) if valid else {}
        selected[case,target]=best.get('k')
        winners.append(dict(**label(case),target=target,eligible=len(valid),**{a:best.get(a,'') for a in ('k','x_m','gap_m','speed_m_s','hash','us','p95_us')}))
save('best.csv',winners)
def freeze():return hashlib.sha256((out/'best.csv').read_bytes()).hexdigest()
pin=freeze()
(out/'frozen.sha256').write_text(pin+'  best.csv\n')
# A process always times one case with one budget. Alternate complete mirrors
# for paired validation. Reuse a sample only for identical frozen winners.
jobs=[]
for case in cases:
    for k in sorted(set(selected[case,t] for t in targets if selected[case,t] is not None)):
        jobs.append((case,k))
new=defaultdict(list)
for b in range(10):
    progress('validate',b)
    if b%2==0:rng.shuffle(jobs)
    order=jobs if b%2==0 else jobs[::-1]
    for slot,(case,k) in enumerate(order+order[::-1]):
        sample=run(case,k,'validation',b,slot)
        assert sample['signature']==table[case,k]['signature'],(case,k)
        new[case,k,b].append(sample)
assert freeze()==pin
log.close()
save('runs.csv',raw)
result={}
blocks=[]
for case in cases:
    for target in targets:
        k=selected[case,target]
        if k is None:continue
        group=[]
        for b in range(10):
            a,h=new[case,k,b]
            assert a[target] and h[target]
            cost=(a['us']+h['us'])/2
            blocks.append(dict(**label(case),target=target,k=k,block=b,us=cost,first=a['us'],second=h['us'],
                               noise=abs(a['us']-h['us'])/cost))
            group.extend((a,h))
        metric=stats(group)
        pairs=blocks[-10:]
        metric['us']=med(x['us'] for x in pairs)
        result[case,target]=dict(**label(case),target=target,k=k,**metric,**{a:table[case,k][a] for a in ['x_m','gap_m','speed_m_s','hash']},
                                 noise_p95=p95([v['noise'] for v in pairs]),values=[v['us'] for v in pairs])
save('blocks.csv',blocks)
save('validated.csv',[{a:v for a,v in x.items() if a!='values'} for x in result.values()])
# Report change as candidate/reference. Different physical signatures do not
# support a fixed-work speed claim. Shared route comparisons never cross loads.
comparisons=[]
def comparison(a,b,t,kind):
    if (a,t) not in result or (b,t) not in result:return
    x,y=result[a,t],result[b,t]
    ratios=[v/u for u,v in zip(x['values'],y['values'])]
    ratio=med(ratios)
    gen=random.Random(seed)
    sim=sorted(med(gen.choices(ratios,k=len(ratios))) for _ in range(5000))
    low,high=sim[124],sim[4874]
    noise=max(x['noise_p95'],y['noise_p95'])
    verdict='inconclusive'
    if abs(1-ratio)>noise:
        if high<1:verdict='lower_cost'
        if low>1:verdict='higher_cost'
    comparisons.append(dict(world=a[0],target=t,kind=kind,ref_route=a[1],ref_profile=a[2],route=b[1],profile=b[2],
        ref_k=x['k'],k=y['k'],ref_us=x['us'],us=y['us'],ref_p95=x['p95_us'],p95=y['p95_us'],candidate_over_ref=ratio,
        low=low,high=high,noise_p95=noise,wins=sum(v<1 for v in ratios),result=verdict,
        same_k_and_hash=int(x['k']==y['k'] and x['hash']==y['hash'])))
for case in cases:
    world,route,tag=case
    for target in targets:
        if tag not in ('default','original32'):
            comparison((world,route,'default'),case,target,'opt_in')
        if '_' in tag and tag!='original32':
            comparison((world,route,tag.split('_')[0]),case,target,'spatial')
        if world=='chain' and tag!='original32':
            if route.startswith('phase'):
                src='source_'+dict(phase='plain',phase_warm='warm',phase_restart='restart')[route]
            else:src='source_plain'
            comparison((world,src,'original32'),case,target,'cross_precision')
        if world=='chain' and tag=='default' and route in ('si','pgs','pgs_warm','tgs','tgs_warm'):
            comparison((world,'builtin_'+('tgs' if route.startswith('tgs') else 'pgs'),'default'),case,target,'builtin')
        if route.startswith('ipc_'):
            comparison((world,route.replace('ipc_','source_'),'original32'),case,target,'process')
save('comparisons.csv',comparisons)
verify()
summary=dict(precision='double host plus original FP32 source and worker',cases=len(cases),points=len(grid),
   targets=len(winners),qualified=len(result),blocks=len(blocks),processes=len(raw),timed_steps=sum(192 if x['world']=='chain' else 160 for x in raw),
   seconds=time.monotonic()-start,load=os.getloadavg(),comparisons=len(comparisons),frozen=pin)
dump('summary.json',summary)
print(summary)
