#!/usr/bin/env python3
"""Independently decode published sweeps and compare matched trajectories."""
import csv, json, math, sys, hashlib
from collections import Counter, defaultdict
from pathlib import Path

if not __debug__:
    raise RuntimeError("do not disable assertions")
r = Path(sys.argv[1]).resolve(strict=True)
dest = r / (sys.argv[2] if len(sys.argv)>2 else 'analysis')
dest.mkdir()
names = {1:'1',2:'2',3:'3A',4:'3B'}
policies = {1:'SOURCE32',2:'MIXED64',3:'HOST64'}
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def tab(name, data):
    with (dest/(name+'.csv')).open('x', newline='') as f:
        w = csv.DictWriter(f,fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)
def load(p):
    with p.open() as f:
        for row in csv.DictReader(f):
            d = {k:float(v) for k,v in row.items()}
            assert all(math.isfinite(v) for v in d.values())
            yield d
sigs=[]
for build in ('four','four_tree','four_public2','four_checked'):
    assert (r/(build+'.rc')).read_text().strip()=='0'
    assert 'FOUR PASS pairs=917 negatives=605' in (r/(build+'.log')).read_text()
    sigs.append(dict(build=build,**{k:sha(r/build/(k+'.csv')) for k in ('frames','events')}))
assert all(len(set(a[k] for a in sigs))==1 for k in ('frames','events'))
tab('replicas',sigs)
rows=list(load(r/'four/frames.csv'))
assert len(rows)==11184 and len(set(x['id'] for x in rows))==917
assert len(set((x['id'],x['frame']) for x in rows))==len(rows)
out=[]
samples=load(r/'four/events.csv')
chains=defaultdict(list)
total=0
for x in rows:
    n=int(x['route'])
    fp = x['tgs_float']
    si=n!=2
    tgs=n!=1
    bpgs=n in (1,3)
    assert x['external_rows']==1 and x['point_rows']==3*si and x['fixed_rows']==6*tgs
    assert x['si_sweeps']==6*si and x['tgs_sweeps']==6*tgs
    assert x['overlap']==6*(n>=3) and x['exchanges']==(11-x['restart'])*(n>=3)
    assert x['seed_error']==0 and (x['hot'] or (x['seed_p']==0 and x['seed_v']==0))
    if x['changed']:assert not x['hot']
    if x['switching']:chains[int(x['id'])].append(n)
    if not x['idle'] and x['frame']==1:
        assert abs(x['external'])>1e-4
        assert (abs(x['vb'])>1e-4)==si and (abs(x['vc'])>1e-4)==tgs
        assert (abs(x['point'])>1e-4)==si and (abs(x['fixed'])>1e-4)==tgs
    for t in range(6):
        for be in ([1] if n==1 else [2] if n==2 else [1,2]):
            mask={1:[15,0],2:[0,1009],3:[15,1008],4:[14,1009]}[n][be-1]
            for after in (0,1):
                e=next(samples)
                total+=1
                assert (e['id'],e['frame'],e['route'])==(x['id'],x['frame'],n)
                assert (e['backend'],e['iteration'],e['phase'],e['mask'],e['after'])==(be,t,1+(t>=4),mask,after)
                assert e['raw_iteration']==(t-4 if n==1 and t>=4 else t)
                assert e['native_float']==(fp if be==2 else 0)
                if not after and be==(1 if bpgs else 2):
                    if t==0:assert e['d6']==x['seed_p']
                    if t==4 and x['restart']:assert e['d6']==x['seed_v'] and (n!=1 or e['p2p']==0)
assert next(samples,None) is None and total==215712
assert len(chains)==20 and all(seq==[i for i in [1,3,4,2,4,3,1] for j in range(3)] for seq in chains.values())
for n in names:
    data=[x for x in rows if x['route']==n]
    strong=[x for x in data if not x['tgs_float'] and x['policy']!=1]
    def count(k):return int(sum(x[k] for x in data))
    out.append(dict(route=names[n],constant_pairs=len(set(x['id'] for x in data if not x['switching'])),
        frames=len(data),hot=count('hot'),hot_restart=sum(int(x['restart'] and x['hot']) for x in data),
        changed=count('changed'),si=count('si_sweeps'),tgs=count('tgs_sweeps'),
        overlap=count('overlap'),handoffs=count('exchanges'),
        **{prefix+k:max(x[k] for x in sub) for prefix,sub in [('',data),('double_',strong)]
           for k in ('momentum_error','exchange_error','write_error','seed_error')}))
tab('routes',out)

def key(x):
    return tuple(int(x[k]) for k in 'route policy driver tgs_float capped reverse offset frame'.split())
grid={key(x):x for x in rows if not x['idle'] and not x['switching']}
assert len(grid)==9936
shifts=defaultdict(list)
drop=[]
order=[]
def delta(a,b,keys):
    return max(abs(a[k]-b[k]) for k in keys.split())
def fields(a,b):
    return dict(dx=delta(a,b,'a b c'),dv=delta(a,b,'va vb vc'),di=delta(a,b,'total_p total_v'),
                dfdt=delta(a,b,'external point fixed'))
for (n,p,c,f,cap,rev,off,frame),x in grid.items():
    if rev:
        ref=grid[n,p,c,f,cap,0,off,frame]
        order.append(dict(route=names[n],id=int(x['id']),frame=frame,**fields(x,ref)))
    if n>=3 and frame==1 and not off and not f:
        ref=grid[n-2,p,c,0,cap,rev,0,frame]
        # 3A loses its Fixed, 3B loses its P2P. No loads in frame one.
        new='vc' if n==3 else 'vb'
        assert ref[new]==0 and abs(x[new])>1e-4 and abs(x['va']-ref['va'])>1e-4
        drop.append(dict(route=names[n],id=int(x['id']),removed=int(ref['id']),follower=new,
                         on=x[new],off=ref[new],shared=x['va'],shared_off=ref['va']))
    if off:
        ref=grid[n,p,c,f,cap,rev,0,frame]
        metrics=fields(x,ref)
        bad=[k for k,cut in [('dx',1e-5),('dv',1e-4),('di',2e-5),('dfdt',2e-5)] if metrics[k]>cut]
        shifts[int(x['id'])].append(dict(id=int(x['id']),ref=int(ref['id']),route=names[n],policy=policies[p],
            driver=c,relative=int(x['relative']),tgs_float=f,capped=cap,reverse=rev,offset=off,frame=frame,
            **metrics,exceeded='+'.join(bad)))
assert len(shifts)==552 and all(len(a)==12 for a in shifts.values())
assert len(drop)==84 and len(order)==4968
tab('remove_peer',drop)
tab('registration_order',order)
tab('translation_frames',[v for a in shifts.values() for v in a])
cases=[]
for a in shifts.values():
    bad=[v for v in a if v['exceeded']]
    cases.append(dict(**{k:v for k,v in a[0].items() if k not in ('frame','dx','dv','di','dfdt','exceeded')},
        **{k:max(v[k] for v in a) for k in ('dx','dv','di','dfdt')},outside_frames=len(bad),
        first=bad[0]['frame'] if bad else '',first_field=bad[0]['exceeded'] if bad else ''))
tab('translation_cases',cases)
for keyvals,name in [('route relative tgs_float','translation'),('route relative tgs_float policy','translation_by_policy')]:
    keys=keyvals.split()
    groups=defaultdict(list)
    for x in cases:groups[tuple(x[k] for k in keys)].append(x)
    table=[]
    for k,g in sorted(groups.items()):
        table.append(dict(**dict(zip(keys,k)),cases=len(g),passed=sum(not x['outside_frames'] for x in g),
            position_ok=sum(x['dx']<=1e-5 for x in g),velocity_ok=sum(x['dv']<=1e-4 for x in g),
            d6_ok=sum(x['di']<=2e-5 for x in g),feedback_ok=sum(x['dfdt']<=2e-5 for x in g),
            **{m:max(v[m] for v in g) for m in ('dx','dv','di','dfdt')}))
    tab(name,table)
print('routes',out)
print('registration',len(order),max(max(o[k] for k in ('dx','dv','di','dfdt')) for o in order))
print('peer',len(drop),'translation',sum(not x['outside_frames'] for x in cases),len(cases))
