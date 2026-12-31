"""Offline Step 20 replay. Strict identity checks are separate from the source-precision gates."""
from pathlib import Path
import math,statistics as s,json,csv,hashlib,gzip,sys,random
from collections import Counter,defaultdict
R=Path(sys.argv[1])
O=Path(sys.argv[2])
O.mkdir()
def rows(k):
    with (R/k).open(newline='') as f:return list(csv.DictReader(f))
def save(k,items):
    with (O/k).open('x',newline='') as f:
        w=csv.DictWriter(f,list(items[0]))
        w.writeheader()
        w.writerows(items)
def read(k):return json.loads((R/k).read_text())
def q(x,p):return sorted(x)[math.ceil(p*len(x))-1]
def ci(x):
    rng=random.Random(20261219)
    b=[s.median(rng.choices(x,k=len(x))) for _ in range(5000)]
    return q(b,.025),q(b,.975)
def cmp(a,b,**key):
    ratio=[x/y for x,y in zip(b,a)]
    assert len(a)==len(b)>0
    lo,hi=ci(ratio)
    return dict(**key,pairs=len(a),before=s.median(a),after=s.median(b),new_over_old=s.median(ratio),ci_low=lo,ci_high=hi)
totals={}
# Raw upstream benchmark has sample means, no per-frame tail distribution.
a,b,src=[rows('frozen/'+n+'.csv') for n in ('run1','run2','sealed')]
assert len(a)==len(b)==len(src)==96
fixed_fields=[k for k in a[0] if not k.endswith('_us')]
for f in fixed_fields:assert [r[f] for r in a]==[r[f] for r in b]==[r[f] for r in src],f
aa=[abs(float(r['median_step_us'])/float(t['median_step_us'])-1) for t,r in zip(a,b)]
totals['upstream']=dict(cases=len(a),AA_median=s.median(aa),AA_p95=q(aa,.95),AA_max=max(aa))
raw=read('fixed/summary.json')
assert not raw['problems'] and not raw['plain_observe_drift']
assert hashlib.sha256((R/'fixed/oracle.csv').read_bytes()).hexdigest()==raw['run']['baseline_sha']
T=rows('fixed/trials.csv')
groups=defaultdict(dict)
for r in T:groups[(r['trial'],r['case'])][r['engine']]=r
assert len(T)==1400 and len(groups)==200
pairs=[('direct','ipc'),('ipc','batch'),('base_float','new_float'),('base_double','new_double')]
n=0;channels=defaultdict(dict)
with gzip.open(R/'fixed/frames.csv.gz','rt') as f:
    for row in csv.DictReader(f):
        n+=1
        key=(row['trial'],row['case'],row['sample'],row['frame'])
        channels[key][row['engine']]=tuple(row[k] for k in ['ready','pseeds','vseeds','nonzero','digest'])
assert n==280000 and len(channels)==40000
for k,values in channels.items():
    assert len(values)==7
    for left,right in pairs:assert values[left]==values[right],(k,left,right)
    if int(k[1])%4==1:
        plain=channels[k[0],str(int(k[1])-1),*k[2:]]
        assert all(v[4]==plain[z][4] for z,v in values.items())
for k,group in groups.items():
    for left,right in pairs:assert group[left]['trace_sha']==group[right]['trace_sha'],(k,left,right)
    for name,r in group.items():
        seeds=[list(channels[(*k,str(i),str(j))][name][:4]) for i in range(5) for j in range(1,41)]
        assert hashlib.sha256(str(seeds).encode()).hexdigest()==r['frame_seed_sha']
        assert r['repeat']=='1'
for engine in ('direct','ipc','batch'):assert not raw['by_engine'][engine]['outside']
totals['fixed']=dict(frames=n,matched_groups=len(channels),cases=96,whole_trajectories_per_engine=len(groups),
                      outside={k:v['outside'] for k,v in raw['by_engine'].items()})
bad=[r for r in T if r['trial']=='1' and r['admissible']!='1']
if bad:save('excluded.csv',bad)
comp=[]
for x,y in pairs+[('direct','batch')]:
    for field in ('median_sample_us','p95_frame_us'):
        for size in ('8','32','128','all','case79'):
            z=[]
            for i in range(96):
                if size=='case79' and i!=79:continue
                a,b=[],[]
                for t in range(1,11 if size=='case79' else 3):
                    group=groups[str(t),str(i)]
                    if size not in ('all','case79',group[x]['joints']):continue
                    if not all(group[w]['admissible']=='1' for w in (x,y)):continue
                    a.append(float(group[x][field]))
                    b.append(float(group[y][field]))
                if a:
                    if size=='case79':z=list(zip(a,b))
                    elif len(a)==2:z.append((s.median(a),s.median(b)))
            if z:comp.append(cmp(*zip(*z),ref=x,candidate=y,category=size,metric=field))
save('matrix.csv',comp)
# Medians and p95 in the same direction (smaller ratio costs less). Mirror the
# two process starts in each block. P95 uses the underlying 320 frame samples.
routes=read('clean/routes/summary.json')
assert not routes['mismatches'] and routes['frames']==230400
raws=rows('clean/routes/samples.csv')
p95=defaultdict(list)
for z in raws:
    r=(z['precision'],z['route'],z['mode'],z['arm'],int(z['block']))
    p95[r].extend(int(z['ns_'+str(j)]) for j in range(9,41))
assert len(p95)==720 and all(len(z)==320 for z in p95.values())
centers={ (v['precision'],v['route'],v['mode'],v['arm'],int(v['block'])):float(v['center_us']) for v in rows('clean/routes/blocks.csv')}
routes_output=[]
for r in rows('clean/routes/comparisons.csv'):
    if r['group']=='B_builtin':continue
    for typ,d,cut in [('center_us',centers,1.03),('frame_p95_us',p95,1.05)]:
        def series(arm):
            lst=[d[(r['precision'],r['route'],r['mode'],arm,i)] for i in range(10)]
            return [q(x,.95)/1000 for x in lst] if typ.startswith('frame') else lst
        item=cmp(series(r['ref']),series(r['candidate']),**{k:r[k] for k in ['group','precision','route','mode','ref','candidate']},metric=typ)
        item['line']=cut
        item['alert']=int(item['ci_low']>cut)
        item['aa_p95_center']=r['aa_p95']
        item['crosses_line']=int(item['ci_low']<=cut<=item['ci_high'])
        routes_output.append(item)
save('routes.csv',routes_output)
totals['route_alerts']=dict(Counter(r['group']+'/'+r['metric'] for r in routes_output if r['alert']))
totals['observed']=routes['decisions']
a=read('checked/allocation/summary.json' if (R/'checked/allocation/summary.json').is_file() else 'clean/allocation/summary.json')
assert a['physical_mismatches']==0 and a['crosscheck_routes']
totals['allocations']=a
p=read('clean/pressure/summary.json')
assert all(v['identical'] for v in p['pairs'])
totals['pressure_outside']=p['source_outside']
totals['event_requests']=read('clean/events/summary.json')['requests']
case=read('cost/summary.json')
assert not case['errors'] and case['grid']==300
totals['cost']={k:case[k] for k in ('grid','winners','qualified','validation_groups','processes')}
states=rows('cost/fixed.csv')
assert len(states)==150 and all(z['same_physics']=='1' for z in states)
joined=[]
for z in rows('cost/validated.csv'):
    if z['valid_pairs']!='10':continue
    ratios=[float(r['speedup']) for r in rows('cost/pairs.csv') if all(r[k]==z[k] for k in ('route','target','precision'))]
    assert len(ratios)==10
    lo,hi=ci([1/v for v in ratios])
    joined.append(dict(**z,ratio_ci_low=lo,ratio_ci_high=hi,p95_after_over_before=float(z['after_p95_us'])/float(z['before_p95_us'])))
save('equal.csv',joined)
totals['numeric']=read('numeric/summary.json')['unexpected']
(O/'assessment.json').write_text(json.dumps(totals,indent=2)+'\n')
print(json.dumps(totals))
# A functional match against Step 19 and a complete match against the original
# are separate questions. Keep an explicit exit status for source differences.
if totals['numeric'] or any(totals['fixed']['outside'].values()) or totals['pressure_outside']:sys.exit(3)
if totals['route_alerts']:sys.exit(4)
