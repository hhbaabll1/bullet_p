"""Mirrored process pairs on an inherited single-CPU affinity. No simulation in Python."""
import argparse,collections,csv,json,math,os,platform,random,shutil,statistics as stats,subprocess as sp,time
from pathlib import Path

def check(v,why):
    if not v:raise ValueError(why)

parser=argparse.ArgumentParser()
parser.add_argument('report',type=Path)
parser.add_argument('build',type=Path)
parser.add_argument('--smoke',action='store_true')
args=parser.parse_args()
R=args.report.resolve()
W=args.build.resolve()
R.mkdir()
smoke=args.smoke
rep=1 if smoke else 10
count=1 if smoke else 5
cpus=sorted(os.sched_getaffinity(0))
check(smoke or cpus==[2],['run under taskset -c 2',cpus])
start=time.monotonic()
os.environ.update(LC_ALL='C',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
os.environ.pop('LD_PRELOAD',None)
os.environ.pop('LD_LIBRARY_PATH',None)
for name in ('inputs.sha256','driver.sha256','executables.sha256','commands.log','closed.txt'):
    shutil.copyfile(W/name,R/name)
for name in ('inputs.sha256','executables.sha256'):
    sp.run(['sha256sum','-c','--quiet',name],check=True,cwd=W)

route_names={1:'1',2:'2',3:'3A',4:'3B'}
modes=['builtin','advanced','paired','restart']
def percentile(values,q):
    return sorted(values)[max(0,math.ceil(len(values)*q)-1)]
def report(name,items):
    with (R/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]))
        w.writeheader()
        w.writerows(items)

def filejson(name,value):
    (R/name).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')

def launch(p,route,policy,arm,block,idx):
    plugin=(W/(arm+'.plugin')).read_text().strip() if arm in ['next','base'] else '-'
    cmd=[str(W/(arm+'-'+p)),plugin,str(route),str(policy),str(count)]
    r=sp.run(cmd,cwd=R,capture_output=True,text=True,timeout=90)
    meta=dict(precision=p,route=route_names[route],mode=modes[policy],arm=arm,block=block,slot=idx)
    print(json.dumps(dict(**meta,cmd=cmd,exit=r.returncode,stderr=r.stderr[:1000])),file=cmdlog,flush=True)
    if r.returncode:
        print('FAILED',cmd,r.returncode,r.stderr[-400:],flush=True)
        raise SystemExit(2)
    lines=list(csv.reader(r.stdout.splitlines()))
    check(len(lines)==count,cmd)
    samples=[]
    state=None
    for i,a in enumerate(lines):
        check(len(a)==44 and int(a[0])==i,(cmd,a))
        check(state is None or state==a[1:11],(cmd,'non-repeatable states',state,a[1:11]))
        state=a[1:11]
        values=list(map(float,a[2:8]))
        frames=list(map(int,a[12:]))
        check(min(frames)>0 and all(math.isfinite(x) for x in values),(cmd,a))
        x,gap,v,point,fixed,d6=values
        check(d6>1e-6 and (route==2 or point>1e-6) and (route==1 or fixed>1e-6),(cmd,'unloaded'))
        check(int(a[10])==(6 if route>=3 else 0),(cmd,'incorrect interleave'))
        data=dict(**meta,sample=i,checksum=a[1],peak_x=x,gap=gap,peak_v=v,
                  point_impulse=point,fixed_impulse=fixed,d6_impulse=d6,
                  si_published=int(a[8]),tgs_rows=int(a[9]),overlap=int(a[10]),rss_kib=int(a[11]),
                  mean_us=sum(frames)/32000,p95_us=percentile(frames,.95)/1000)
        if not samples and not records:raw.writerow(list(data)+['ns_'+str(n) for n in range(9,41)])
        raw.writerow(list(data.values())+frames)
        samples.append(dict(**data,frames=frames))
    key=(p,route,policy,arm)
    check(key not in signatures or signatures[key]==state,(cmd,'replay mismatch'))
    signatures[key]=state
    records[key].append(samples)
    return stats.median(x['mean_us'] for x in samples)

records=collections.defaultdict(list)
signatures={}
design=[(p,r,m) for p in ('float','double') for r in route_names for m in (range(4) if r in (1,3) else range(2))]
order=random.Random(732019)
blocks=[]
with (R/'samples.csv').open('w',newline='') as f,(R/'commands.jsonl').open('w') as cmdlog:
    raw=csv.writer(f)
    for block in range(rep):
        order.shuffle(design)
        for p,r,m in design:
            arms=['base','next'] if m else ['stock','closed-base','closed-next','base','next']
            if m==0:
                rot=block%len(arms)
                arms=arms[rot:]+arms[:rot]
            if block%2:arms.reverse()
            # Independent invocations in mirrored order. Each arm has its own A/A control.
            seq=arms if smoke else arms+arms[::-1]
            times=collections.defaultdict(list)
            for ix,a in enumerate(seq):times[a].append(launch(p,r,m,a,block,ix))
            for a,t in times.items():
                aa=0 if smoke else abs(t[0]-t[1])/stats.mean(t)
                blocks.append(dict(precision=p,route=route_names[r],mode=modes[m],arm=a,block=block,
                                   first_us=t[0],last_us=t[-1],aa_fraction=aa,center_us=stats.mean(t)))
        f.flush()
        print('block',block+1,'elapsed',round(time.monotonic()-start,3),flush=True)
report('blocks.csv',blocks)
for name in ('inputs.sha256','executables.sha256'):
    sp.run(['sha256sum','-c','--quiet',name],check=True,cwd=W)

agg={}
for key,groups in sorted(records.items()):
    p,r,m,arm=key
    check(len(groups)==rep*(1 if smoke else 2),key)
    samples=[x for g in groups for x in g]
    first=samples[0]
    frames=[n for x in samples for n in x['frames']]
    proc=[stats.median(x['mean_us'] for x in g) for g in groups]
    vals={k:first[k] for k in list(first) if k not in ('sample','slot','block','mean_us','p95_us','frames','rss_kib')}
    x,g,v=[first[k] for k in ('peak_x','gap','peak_v')]
    agg[key]=dict(**vals,frames=len(frames),processes=len(proc),median_us=stats.median(proc),
                  frame_p95_us=percentile(frames,.95)/1000,rss_peak_kib=max(x['rss_kib'] for x in samples),
                  loose=int(x<=1e-3 and g<=1e-3 and v<=5e-2),
                  strict=int(x<=1e-4 and g<=1e-4 and v<=5e-3))
report('points.csv',list(agg.values()))

rng=random.Random(2019)
comparisons=[]
def comparison(suite,p,r,ma,a,mb,b):
    ka,kb=(p,r,ma,a),(p,r,mb,b)
    old,new=agg[ka],agg[kb]
    def take(m,arm):
        return [q for q in blocks if q['precision']==p and q['route']==route_names[r]
               and q['mode']==modes[m] and q['arm']==arm]
    x,y=take(ma,a),take(mb,b)
    check(len(x)==len(y)==rep,'unpaired')
    paired=[u['center_us']/v['center_us'] for u,v in zip(x,y)]
    speed=stats.median(paired)
    aa=[q['aa_fraction'] for q in x+y]
    noise=percentile(aa,.95)
    boot=[stats.median(rng.choices(paired,k=len(paired))) for _ in range(5000)] if not smoke else [1.]
    lo,hi=percentile(boot,.025),percentile(boot,.975)
    identical=int(signatures[ka]==signatures[kb])
    loose=old['loose']*new['loose']
    strict=old['strict']*new['strict']
    mismatch=(suite!='B_builtin' and not identical)
    if smoke:decision='smoke'
    elif mismatch:decision='changed_state'
    elif not loose:decision='outside_accuracy'
    elif suite=='B_builtin':decision='descriptive_only'
    elif lo>1 and speed>1+noise:decision='faster'
    elif hi<1 and speed<1-noise:decision='slower'
    else:decision='unresolved'
    comparisons.append(dict(group=suite,precision=p,route=route_names[r],mode=modes[mb],ref=a,candidate=b,
          ref_us=old['median_us'],candidate_us=new['median_us'],ref_p95=old['frame_p95_us'],
          candidate_p95=new['frame_p95_us'],ref_rss_kib=old['rss_peak_kib'],candidate_rss_kib=new['rss_peak_kib'],
          matching=identical,loose=loose,strict=strict,speed_ratio=speed,aa_p95=noise,ci_low=lo,ci_high=hi,decision=decision))

for p,r,m in sorted(design):
    if m:
        comparison('B',p,r,m,'base',m,'next')
        comparison('B_builtin',p,r,0,'next',m,'next')
    else:
        for label,a,b in [('D_install','stock','closed-next'),('D_hook','closed-base','closed-next'),
                          ('D_module','closed-next','next'),('D_external','base','next'),('D_all','stock','next')]:
            comparison(label,p,r,0,a,0,b)
report('comparisons.csv',comparisons)
summary=dict(smoke=smoke,cpus=cpus,platform=platform.platform(),elapsed_seconds=time.monotonic()-start,blocks=rep,
             samples=count,points=len(agg),frames=sum(v['frames'] for v in agg.values()),
             decisions={g:dict(collections.Counter(x['decision'] for x in comparisons if x['group']==g))
                        for g in sorted(set(x['group'] for x in comparisons))},
             regressions=[x for x in comparisons if x['decision'] in ('slower','changed_state')],
             mismatches=[x for x in comparisons if x['group']!='B_builtin' and not x['matching']])
filejson('summary.json',summary)
print('Summary',summary['points'],summary['frames'],summary['decisions'],flush=True)
if summary['mismatches']:raise SystemExit(3)
