#!/usr/bin/env python3
"""Validate deterministic data before comparing the independent timed launches."""
import csv, json, math, re, statistics, subprocess, sys
from pathlib import Path
from collections import defaultdict

if not __debug__: raise SystemExit("Do not run with -O")
root=Path(__file__).resolve().parents[1]
tag=sys.argv[1]
assert re.fullmatch('step13-[A-Za-z0-9_-]+',tag)
base=root/'results'/tag
dest=base/'performance'
exe=root/'build'/tag/'bench'
prior=root/'results'/'step11-20261215-083736Z-final'
assert dest.resolve()==dest and exe.resolve()==exe
med=statistics.median
def read(file,n):
    with file.open() as f: rows=list(csv.DictReader(f))
    assert len(rows)==n,(file,len(rows))
    return rows

def write(name,rows):
    with (dest/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

def robust(values):
    assert all(math.isfinite(x) and x>0 for x in values)
    return med(values)

def deterministic(row):
    return {k:v for k,v in row.items() if not k.endswith('_us') and not re.fullmatch('us[1-5]',k)
            and k not in ('new_count','new_bytes','aligned_count','aligned_bytes','provider_calls')}

def fraction(old,new):
    return round(100*(old-new)/old,4)

report={}
# The original driver has a different scene and its own pinned protocol.
# Only compare that driver to itself here.
mat=[read(d/f'run{i}.csv',96) for d in (prior/'advanced',base/'advanced') for i in (1,2)]
matrix=[]
for group in zip(*mat):
    assert all(deterministic(g)==deterministic(group[0]) for g in group)
    first=group[0]
    assert (first['samples'],first['frames'],first['warmup'])==('5','32','8')
    times=[float(g['median_step_us']) for g in group]
    old=robust(times[:2]); new=robust(times[2:])
    matrix.append(dict(**deterministic(first),before_us=old,after_us=new,
                       saving_pct=fraction(old,new),run1_us=times[2],run2_us=times[3]))
assert len({(r['mode'],r['topology'],r['joints'],r['preprocessing'],r['scaled']) for r in matrix})==96
write('matrix96.csv',matrix)
report['source_matrix']={'cells':96,'runs':2,'non_timing_differences':0,
    'median_paired_saving_pct':med(r['saving_pct'] for r in matrix),
    'geometric_speed_ratio':math.exp(sum(math.log(r['before_us']/r['after_us']) for r in matrix)/96)}
# One diagnostic process per build, separate from the four timing processes.
profile=[]
sites=[]
lookup=[]
for m in ('float','double'):
    stats={}
    for ver in ('before','after'):
        name=f'{m}-{ver}'
        trace=read(dest/(name+'-count.csv'),43)
        trials=[read(dest/(name+f'-profile-{i}.csv'),43) for i in range(1,5)]
        oldPlugin=read(dest/(m+'-legacy.csv'),43)
        unique=set()
        for counted,safe,*sample in zip(trace,oldPlugin,*trials):
            key=counted['mode'],int(counted['joints'])
            assert key not in unique
            unique.add(key)
            assert all(deterministic(g)==deterministic(counted) for g in sample+[safe]),(m,ver,key)
            t=[float(g['median_us']) for g in sample]
            assert all(float(g['min_us'])<=float(g['median_us'])<=float(g['max_us']) and
                       g['provider_calls']=='-1' for g in sample)
            calls=int(counted['calls'])
            mode,n=key
            before=0 if mode in ('last_rows','adapter_free','host_free') else (2*calls if mode.startswith('update_') else calls)
            after=0 if mode.startswith('idle_') or mode in ('preview_static','preview_advanced') else min(calls,before)
            assert int(safe['provider_calls'])==before,(key,safe)
            assert int(counted['provider_calls'])==(before if ver=='before' else after),(key,counted)
            if n>1 and not mode.endswith('_free'): assert int(counted['prepare_calls'])==calls
            if mode=='last_rows':
                assert int(counted['aligned_count'])==(calls if ver=='before' else 0)
            if mode=='advanced_warm': assert int(counted['last_seeded'])==n
            if ver=='after' and mode in ('typed_pgs','typed_tgs'):
                prev_count=int(stats[key][0]['aligned_count'])
                assert prev_count-int(counted['aligned_count'])>=calls,(key,prev_count,counted)
            if ver=='before': stats[key]=(counted,t)
            else:
                prev,oldtimes=stats[key]
                assert deterministic(prev)==deterministic(counted),(key,prev,counted)
                old,new=robust(oldtimes),robust(t)
                row=dict(precision=m,mode=mode,joints=n,before_us=old,after_us=new,speedup=old/new,
                         saving_pct=fraction(old,new),faster_pairs=sum(a>b for a,b in zip(oldtimes,t)),
                         min_pair_ratio=min(a/b for a,b in zip(oldtimes,t)),max_pair_ratio=max(a/b for a,b in zip(oldtimes,t)),
                         checksum=counted['checksum'],warm_seeds=counted['last_seeded'])
                for k in ('provider_calls','prepare_calls','new_count','new_bytes','aligned_count','aligned_bytes'):
                    row['before_'+k]=int(prev[k]);row['after_'+k]=int(counted[k])
                profile.append(row)
        with (dest/(name+'-count.sites')).open() as f:
            callers=list(csv.reader(f))
        addresses=sorted({r[3] for r in callers if r[2]=='aligned'})
        names=subprocess.check_output(['addr2line','-C','-f','-e',str(exe/(name+'-count')),*addresses],text=True)
        labels=dict(zip(addresses,names.splitlines()[::2]))
        for mode,n,op,pc,c,b in callers:
            if op=='lookup':
                lookup.append(dict(precision=m,version=ver,mode=mode,joints=n,wrapped_backend_queries=int(c)))
            else:
                assert op=='aligned'
                sites.append(dict(precision=m,version=ver,mode=mode,joints=n,caller=labels[pc],return_site=pc,
                                  requests=int(c),payload_bytes=int(b)))
assert len(profile)==86
write('profile.csv',profile)
write('sites.csv',sites)
write('lookups.csv',lookup)
for m in ('float','double'):
    rows=[r for r in profile if r['precision']==m and not r['mode'].endswith('_free')]
    assert len(rows)==37
    report[m]={'performance_cells':len(rows),'median_paired_speedup':med(r['speedup'] for r in rows),
               'faster_all_four':sum(r['faster_pairs']==4 for r in rows),
               'slower_percent_over_5':[r['mode']+'-'+str(r['joints']) for r in rows if r['saving_pct']< -5],
               'unchanged_checksums':43}
# Independently re-score all 40-frame sup norms. Compare end-to-end times
# only among eligible points within one implementation/backend/precision.
grids=[]
best=[]
for precision,ver in [('original','pinned')]+[(m,v) for m in ('float','double') for v in ('before','after')]:
    original=precision=='original'
    pre='source' if original else precision+'-'+ver+'-cost'
    trials=[read(dest/f'{pre}-{i}.csv',18 if original else 36) for i in range(1,5)]
    groups=defaultdict(list)
    for sample in zip(*trials):
        a=sample[0]
        assert all(deterministic(r)==deterministic(a) for r in sample)
        assert int(a['scalar_bytes'])==(8 if precision=='double' else 4)
        assert [a[k] for k in ('joints','warmup','frames','samples')]==['8','8','32','5']
        k=int(a['k'])
        assert (a['backend']=='two_phase')==original
        expected={'tgs':(0,k,1),'pgs':(k,0,0),'two_phase':(0,k,k)}[a['backend']]
        assert tuple(int(a[x]) for x in ('pgs_iters','position_iters','velocity_iters'))==expected
        x,v,gap=(float(a[z]) for z in ('max_position_m','max_speed_m_s','max_link_gap_m'))
        assert all(math.isfinite(value) and value>=0 for value in (x,v,gap))
        assert v>0 and x>0
        assert int(a['loose'])==int(max(x,gap)<=.001 and v<=.05)
        assert int(a['strict'])==int(max(x,gap)<=.0001 and v<=.005)
        for r in sample:
            times=[float(r[f'us{i}']) for i in range(1,6)]
            assert (min(times),robust(times),max(times))==tuple(float(r[z]) for z in ('min_us','median_us','max_us'))
        t=[float(r['median_us']) for r in sample]
        row=dict(precision=precision,version=ver,**deterministic(a),
                 step_us=robust(t),joint_us=med(t)/8,low_us=min(t),high_us=max(t))
        grids.append(row)
        groups[a['impl'],a['mode'],a['backend']].append(row)
    assert len(groups)==(3 if original else 6)
    for key,rows in groups.items():
        assert [int(r['k']) for r in rows]==[4,8,16,32,64,128]
        for target in ('loose','strict'):
            ok=[r for r in rows if int(r[target])]
            assert ok,(precision,key,target)
            best.append(dict(target=target,eligible=len(ok),**min(ok,key=lambda r:r['step_us'])))
for m in ('float','double'):
    def physics(version):
        return [tuple(r[k] for k in ('impl','mode','backend','k','max_position_m','max_speed_m_s',
                         'max_link_gap_m','final_x_m')) for r in grids if r['precision']==m and r['version']==version]
    assert physics('before')==physics('after'),m
assert len(grids)==162 and len(best)==54
write('cost_grid.csv',grids)
write('equal_error.csv',best)
report['equal_error']={'grid_cells':len(grids),'winners':len(best),'matched_host_points':72,
    'chain_joints':8,'frames_measured':40,'tail_force_N':16,'timed_frames':32,'repeats':5,'launches':4,
    'targets':dict(loose=[.001,.05],strict=[.0001,.005])}
(dest/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report))
print('PERFORMANCE PASS source=2x96 profiles=2x43 grid=162 accepted=54')

