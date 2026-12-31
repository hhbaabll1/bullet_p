"""Independent offline check of timed batches, routes, tolerances and selection. No binaries required."""
from pathlib import Path
import collections,csv,json,math,statistics,sys
if not __debug__:raise ValueError("Assertions required")
R=Path(sys.argv[1])
def read(name):
    with (R/name).open(newline='') as f:return list(csv.DictReader(f))
def match(x,y):return math.isclose(float(x),float(y),abs_tol=1e-10,rel_tol=1e-12)
def med(vals):return statistics.median(list(vals))
meta=json.loads((R/'summary.json').read_text())
smoke=meta['smoke'];reps=1 if smoke else 4
assert smoke or meta['affinity']==[2]
runs=read('runs.csv')
logs=[json.loads(s) for s in (R/'commands.jsonl').read_text().splitlines()]
assert len(logs)==len(runs)==meta['processes']
def identity(r):return (r['impl'],r['precision'],r['route'],r['k'])
def physical(r):return tuple(r[k] for k in ('x_m','gap_m','speed_m_s','tip_m','state_hash','loose','strict'))
def summary(records,stats,prefix=''):
    times=[float(x['median_us']) for x in records]
    frames=sorted(float(r['frame_us_'+str(k)]) for r in records for k in range(1,33))
    assert match(stats[prefix+'median_us'],med(times))
    assert match(stats[prefix+'p95_us'],frames[math.ceil(.95*len(frames))-1])
    assert int(stats[prefix+'peak_kib'])==max(int(r['peak_kib']) for r in records)
batches=collections.defaultdict(list)
for a,b in zip(runs,logs):
    raw=b['stdout'].strip().split(',')
    assert b['exit']==0 and a['stage']==b['stage'] and int(a['run'])==b['run'] and int(a['order'])==b['order']
    assert [a['route'],a['k']]==raw[:2] and a['state_hash']==raw[6] and a['peak_kib']==raw[7] and a['child_peak_kib']==raw[8]
    assert len(raw)==46 and tuple(float(a[z]) for z in ('x_m','speed_m_s','gap_m','tip_m'))==tuple(map(float,raw[2:6]))
    for field,count,offset in [('batch_us_',5,9),('frame_us_',32,14)]:
        assert [float(a[field+str(k+1)]) for k in range(count)]==list(map(float,raw[offset:offset+count]))
    assert match(a['median_us'],med(map(float,raw[9:14])))
    assert all(t>0 and math.isfinite(t) for t in map(float,raw[9:]))
    x,s,gap=map(float,raw[2:5])
    for name,pos,v in [('loose',.001,.05),('strict',.0001,.005)]:
        assert int(a[name])==int(max(x,gap)<=pos and s<=v)
    r=a['route'];k=int(a['k'])
    budget=(0,k,k) if r.startswith('phase') or a['impl'] in ('ipc','source') else (0,k,1) if 'tgs' in r else (k,0,0)
    assert tuple(map(int,(a['pgs_iters'],a['position_iters'],a['velocity_iters'])))==budget
    group=a['stage'],*identity(a)
    batches[group].append(a)
grid={identity(x):x for x in read('grid.csv')}
assert len(grid)==meta['grid']==(50 if smoke else 300)
for k,r in grid.items():
    sample=batches['grid',*k]
    assert len(sample)==reps and [int(x['run']) for x in sample]==list(range(1,reps+1))
    assert all(int(x['order'])==(1 if (x['impl'] in ('before','source'))==(int(x['run'])%2==1) else 2) for x in sample)
    assert int(r['repeatable'])==int(all(physical(x)==physical(r) for x in sample))
    summary(sample,r)
for row in read('fixed.csv'):
    a,b=[grid[v,row['precision'],row['route'],row['k']] for v in (row['a'],row['b'])]
    assert int(row['same_physics'])==int(physical(a)==physical(b))
best=read('best.csv')
assert len(best)==100
for r in best:
    relevant=[x for k,x in grid.items() if k[:3]==identity(r)[:3] and x[r['target']]=='1' and x['repeatable']=='1']
    assert bool(relevant)==(r['qualified']=='1')
    if relevant:
        pick=min(relevant,key=lambda x:(float(x['median_us']),int(x['k'])))
        assert r['k']==pick['k'] and match(r['median_us'],pick['median_us'])
if not smoke:
    for v in read('validated.csv'):
        p=v['precision'];r=v['route']
        if int(v['valid_pairs'])!=10:continue
        for who in ('before','after'):
            t=who,p,r,v[who+'_k']
            rows=batches['validate',*t]
            assert len(rows)==10 and all(physical(x)==physical(grid[t]) and x[v['target']]=='1' for x in rows)
            summary(rows,v,who+'_')
        ratios=[float(a['median_us'])/float(b['median_us']) for a,b in
                zip(batches['validate','before',p,r,v['before_k']],batches['validate','after',p,r,v['after_k']])]
        assert match(v['paired_speedup'],med(ratios))
print('cost consistency verified',len(runs),'launches',len(grid),'grid cells',meta['qualified'],'qualifying targets',meta['validation_groups'],'groups with 10 validation pairs','flags',len(meta['errors']))
if meta['errors']:sys.exit(3)
