"""One process per route, budget and replicate. See README.md for the physical task."""
import argparse, csv, hashlib, json, math, os, platform, shutil, statistics, subprocess, sys, time
from pathlib import Path
from collections import defaultdict

parser=argparse.ArgumentParser()
parser.add_argument('results',type=Path)
parser.add_argument('build',type=Path)
parser.add_argument('--smoke',action='store_true')
args=parser.parse_args()
R=args.results.resolve()
W=args.build.resolve()
R.mkdir()
os.environ.update(LC_ALL='C',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
for name in ('LD_LIBRARY_PATH','LD_PRELOAD'):
    os.environ.pop(name,None)
timer=time.monotonic()
def inputs():
    for f in ('inputs.sha256','bins.sha256'):
        subprocess.run(['sha256sum','--quiet','-c',f],check=True,cwd=W)
inputs()
for file in ('inputs.sha256','inputs.txt','bins.sha256','build.log','before/compile_commands.json','after/compile_commands.json'):
    shutil.copyfile(W/file,R/file.replace('/','-'))
O,B,T=map(Path,(W/'inputs.txt').read_text().splitlines())
smoke=args.smoke
def require(ok,why):
    if not ok:raise RuntimeError(why)
affinity=sorted(os.sched_getaffinity(0))
require(smoke or affinity==[2],('pin benchmark to CPU 2',affinity))
meta=dict(start=time.strftime('%FT%T%z'),affinity=affinity,smoke=smoke,platform=platform.platform(),load=os.getloadavg())
def save(name,value):
    (R/name).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
save('environment.json',meta)
def write(f,items):
    if not items:return
    with (R/f).open('w',newline='') as out:
        w=csv.DictWriter(out,fieldnames=list(items[0]))
        w.writeheader()
        w.writerows(items)
budgets=(32,) if smoke else (4,8,16,32,64,128)
runs=1 if smoke else 4
modes=('plain','warm','restart')
precisions=('float','double')
hosts=('bullet','builtin_pgs','builtin_tgs','si','pgs','pgs_warm','tgs','tgs_warm','phase','phase_warm','phase_restart')
raw=[]
groups=defaultdict(list)
errors=[]
def policy(impl,route,k):
    if impl in ('source','ipc') or route.startswith('phase'):return 'two_phase',0,k,k
    if 'tgs' in route:return 'tgs',0,k,1
    return 'pgs',k,0,0
def issue(problem,**fields):errors.append(dict(problem=problem,**fields))
def execute(stage,i,order,impl,p,route,k):
    if impl=='source':cmd=[W/'source',route,k]
    elif impl=='ipc':cmd=[W/'ipc',route,k,O/'lib/libD6Prep.so.1.0.0']
    else:cmd=[W/impl/('cost_'+p),route,k,(B if impl=='before' else T)/'lib/libD6Build.so.2']
    cmd=list(map(str,cmd))
    t=time.monotonic()
    result=subprocess.run(cmd,capture_output=True,text=True,timeout=80,cwd=W)
    rawlog.write(json.dumps(dict(stage=stage,run=i,order=order,cmd=cmd,exit=result.returncode,
                             elapsed=time.monotonic()-t,stdout=result.stdout,stderr=result.stderr))+'\n')
    rawlog.flush()
    require(result.returncode==0,(cmd,result.returncode,result.stderr[:1500]))
    a=result.stdout.strip().split(',')
    require(len(a)==46 and a[:2]==[route,str(k)],(cmd,a[:10],len(a)))
    x,v,gap,tip=map(float,a[2:6]);rss,child=map(int,a[7:9])
    times=list(map(float,a[9:14]));frames=list(map(float,a[14:]))
    require(min(x,v,gap)>=0 and all(math.isfinite(z) for z in [x,v,gap,tip]),(cmd,a[2:6]))
    require(len(a[6])==16 and all(t>0 and math.isfinite(t) for t in times+frames) and rss>0,
            (cmd,'clock/hash/memory'))
    solver,pgs,pos,vel=policy(impl,route,k)
    cell=dict(stage=stage,run=i,order=order,impl=impl,precision=p,route=route,k=k,
              solver=solver,pgs_iters=pgs,position_iters=pos,velocity_iters=vel,
              x_m=x,gap_m=gap,speed_m_s=v,tip_m=tip,state_hash=a[6],
              loose=int(max(x,gap)<=.001 and v<=.05),strict=int(max(x,gap)<=.0001 and v<=.005),
              median_us=statistics.median(times),peak_kib=rss,child_peak_kib=child,
              **{'batch_us_'+str(j+1):v for j,v in enumerate(times)},
              **{'frame_us_'+str(j+1):v for j,v in enumerate(frames)})
    raw.append(cell)
    groups[stage,impl,p,route,k].append(cell)
    return cell
def p95(values):
    return sorted(values)[math.ceil(.95*len(values))-1]
def describe(records):
    values=[r['median_us'] for r in records]
    frames=[r['frame_us_'+str(j+1)] for r in records for j in range(32)]
    return dict(launches=len(records),median_us=statistics.median(values),p95_us=p95(frames),
                frame_count=len(frames),peak_kib=max(x['peak_kib'] for x in records),
                child_peak_kib=max(x['child_peak_kib'] for x in records))
physics=('x_m','gap_m','speed_m_s','tip_m','state_hash','loose','strict')
def physical(a):return tuple(a[k] for k in physics)
def runorders(i,sets):
    return sets if i%2 else sets[::-1]
rawlog=(R/'commands.jsonl').open('x')
for i in range(1,runs+1):
    print('grid',i,'elapsed',round(time.monotonic()-timer,2),flush=True)
    for route in modes:
        for k in budgets:
            for j,impl in enumerate(runorders(i,['source','ipc'])):
                execute('grid',i,j+1,impl,'float',route,k)
    for p in precisions:
        for route in hosts:
            for k in budgets:
                for j,impl in enumerate(runorders(i,['before','after'])):
                    execute('grid',i,j+1,impl,p,route,k)
    write('runs.csv',raw)
grid={}
for (stage,impl,p,route,k),samples in groups.items():
    require(len(samples)==runs,(stage,impl,p,route,k))
    a=samples[0]
    same=all(physical(r)==physical(a) for r in samples)
    if not same:issue('nonrepeatable grid',impl=impl,p=p,route=route,k=k)
    grid[impl,p,route,k]={**{x:a[x] for x in ('impl','precision','route','solver','k','pgs_iters',
                          'position_iters','velocity_iters',*physics)},**describe(samples), 'repeatable':int(same)}
write('grid.csv',list(grid.values()))
fixed=[]
for (impl,p,route,k),a in grid.items():
    if impl not in ('before','source'):continue
    target='after' if impl=='before' else 'ipc'
    b=grid[target,p,route,k]
    same=int(physical(a)==physical(b))
    if not same:issue('different physics',impl=impl,p=p,route=route,k=k)
    fixed.append(dict(a=impl,b=target,precision=p,route=route,k=k,same_physics=same,hash_a=a['state_hash'],
                      hash_b=b['state_hash'],a_us=a['median_us'],b_us=b['median_us'],
                      a_over_b=a['median_us']/b['median_us'] if same else ''))
write('fixed.csv',fixed)
winners={}
for impl,p,route in sorted({key[:3] for key in grid}):
    for target in ('loose','strict'):
        eligible=[grid[impl,p,route,k] for k in budgets if grid[impl,p,route,k][target] and grid[impl,p,route,k]['repeatable']]
        best=min(eligible,key=lambda a:(a['median_us'],a['k'])) if eligible else None
        winners[impl,p,route,target]=dict(impl=impl,precision=p,route=route,target=target,qualified=int(bool(best)),
                  **{field:(best[field] if best else '') for field in
                     ('k','x_m','gap_m','speed_m_s','median_us','p95_us','peak_kib','child_peak_kib')})
write('best.csv',list(winners.values()))
pairs=[]
# Freeze the winning budgets before taking ten new independent pairs.
# Changed k is allowed only in the equal-error table. Pair evidence is not a fixed-work speedup.
if not smoke:
    for i in range(1,11):
        print('validate',i,'elapsed',round(time.monotonic()-timer,2),flush=True)
        for p in precisions:
            for route in hosts:
                used={}
                for target in ('loose','strict'):
                    a,b=[winners[v,p,route,target] for v in ('before','after')]
                    if not(a['qualified'] and b['qualified']):continue
                    for j,w in enumerate(runorders(i,[a,b])):
                        impl=w['impl'];k=w['k']
                        if (impl,k) not in used:
                            cell=execute('validate',i,j+1,impl,p,route,k)
                            used[impl,k]=cell
                            if physical(cell)!=physical(grid[impl,p,route,k]):
                                issue('validation state changed',impl=impl,p=p,route=route,k=k,replicate=i)
                    old,new=used['before',a['k']],used['after',b['k']]
                    good=old[target] and new[target] and all(
                        physical(r)==physical(grid[r['impl'],p,route,r['k']]) and physical(grid['before',p,route,r['k']])==physical(grid['after',p,route,r['k']])
                        for r in (old,new))
                    pairs.append(dict(run=i,precision=p,route=route,target=target,old_k=a['k'],new_k=b['k'],qualified=int(good),
                                      old_us=old['median_us'],new_us=new['median_us'],speedup=old['median_us']/new['median_us'] if good else ''))
    write('pairs.csv',pairs)
    write('runs.csv',raw)
rawlog.close()
summary=[]
for p in precisions:
    for route in hosts:
        for target in ('loose','strict'):
            picked=[x for x in pairs if x['precision']==p and x['route']==route and x['target']==target and x['qualified']]
            wk=[winners[v,p,route,target] for v in ('before','after')]
            ok=len(picked)==10
            ratios=[z['speedup'] for z in picked]
            line=dict(precision=p,route=route,target=target,valid_pairs=len(picked),
                paired_speedup=statistics.median(ratios) if ok else '',new_faster=sum(v>1 for v in ratios) if ok else '')
            for w in wk:
                v=w['impl'];k=w['k']
                stats=describe(groups['validate',v,p,route,k]) if ok else {}
                line[v+'_k']=k
                for metric in ('median_us','p95_us','peak_kib'):line[v+'_'+metric]=stats.get(metric,'')
            summary.append(line)
if not smoke:write('validated.csv',summary)
inputs()
meta.update(seconds=time.monotonic()-timer,end_load=os.getloadavg(),grid=len(grid),winners=len(winners),
            qualified=sum(x['qualified'] for x in winners.values()),validation_groups=sum(x['valid_pairs']==10 for x in summary),
            processes=len(raw),timed_batches=5*len(raw),frame_samples=32*len(raw),errors=errors)
save('summary.json',meta)
print(json.dumps(meta,indent=1))
if errors:sys.exit(3)
