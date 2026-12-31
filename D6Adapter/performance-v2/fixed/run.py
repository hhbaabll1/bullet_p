"""Replay all original workloads on the direct, isolated and paired host binaries."""
import argparse,array,collections,csv,gzip,hashlib,io,json,math,os,re,shlex,shutil
from pathlib import Path
from statistics import median,mean
import subprocess as sp,tempfile,time
if not __debug__:raise RuntimeError('Assertions required')
p=argparse.ArgumentParser()
p.add_argument('results',type=Path)
p.add_argument('build',type=Path)
p.add_argument('--smoke',action='store_true')
a=p.parse_args()
R=a.results.resolve()
W=a.build.resolve(strict=True)
S=Path(__file__).resolve().parent
R.mkdir()
samples=1 if a.smoke else 5
def sha(raw):return hashlib.sha256(raw).hexdigest()
def text(f):return f.read_text().strip()
def percentile(v,q=.95):return sorted(v)[math.ceil(q*len(v))-1]
def write(n,data):
    with (R/n).open('w',newline='') as f:
        w=csv.DictWriter(f,list(data[0]))
        w.writeheader()
        w.writerows(data)
def digest_inputs():
    sp.run(['sha256sum','--quiet','-c',W/'inputs.sha256'],check=True)
digest_inputs()
for name in ('new','base'):
    for f in ('compile_commands.json','CMakeCache.txt'):
        shutil.copy(W/name/f,R/(name+'.'+f))
shutil.copy(W/'inputs.sha256',R)
tests=list(csv.DictReader((S/'oracle.csv').open()))
assert len({tuple(x.values())[:5] for x in tests})==len(tests)==96
for r in tests:
    assert (r['samples'],r['frames'],r['warmup'])==('5','32','8')
def pair(v):return text(W/(v+'.provider')),text(W/(v+'.client'))
drivers=dict(direct=(W/'new/matrix_direct','-','-'),ipc=(W/'new/matrix_float',*pair('ipc')))
if (W/'batch.client').exists():drivers['batch']=W/'new/matrix_batch',*pair('batch')
for precision in ['float','double']:
    for version in ['base','new']:
        drivers[version+'_'+precision]=W/version/('matrix_'+precision),text(W/(version+'.provider')),'-'
meta=dict(cpu=sorted(os.sched_getaffinity(0)),start=time.strftime('%FT%T%z'),samples=samples,
          frames=32,warmup=8,dt=1/128,iterations=[4,1],load=os.getloadavg(),engines=list(drivers))
def errors(reference,actual,n):
    # First sample of each independent process, including warmup. Compare all 40 frames.
    if actual==reference:return [0]*6
    d=25*n+13
    assert len(actual)==len(reference)==40*d*8
    x=memoryview(reference).cast('d')
    y=memoryview(actual).cast('d')
    pos=vel=spin=rot=imp=first=0
    for t in range(40):
        begin=t*d
        body_end=begin+13*(n+1)
        for j in range(begin,body_end,13):
            pos=max(pos,abs(x[j]-y[j]),abs(x[j+3]-y[j+3]),abs(x[j+6]-y[j+6]))
            vel=max(vel,abs(x[j+1]-y[j+1]),abs(x[j+4]-y[j+4]),abs(x[j+7]-y[j+7]))
            spin=max(spin,abs(x[j+2]-y[j+2]),abs(x[j+5]-y[j+5]),abs(x[j+8]-y[j+8]))
            # Normalize before evaluating q and -q on the same hemisphere.
            u=x[j+9:j+13]
            v=y[j+9:j+13]
            nu=sum(z*z for z in u)**-.5
            nv=sum(z*z for z in v)**-.5
            if sum(c*e for c,e in zip(u,v))<0:nv=-nv
            rot=max(rot,4*math.asin(min(1,.5*math.sqrt(sum((c*nu-e*nv)**2 for c,e in zip(u,v))))))
        imp=max(imp,max(abs(x[j]-y[j]) for j in range(body_end,begin+d)))
        if not first and (max(pos,rot)>1e-5 or max(vel,spin)>1e-4 or imp>2e-5):first=t+1
    return [pos,rot,vel,spin,imp,first]
modes=['plain','observe','warm','restart']
keys=['topology','joints','preprocessing','scaled','mode']
problems=[]
trials=[]
session={}
frames=gzip.open(R/'frames.csv.gz','wt',newline='',compresslevel=2)
raw=csv.writer(frames)
raw.writerow('trial case engine sample frame step_ns ready pseeds vseeds nonzero digest'.split())
commands=(R/'commands.jsonl').open('w')
def one(engine,cell,index,trial,output):
    n=int(cell['joints'])
    mode=modes.index(cell['mode'])
    args=[int(engine in ('ipc','batch')), *drivers[engine][1:],n,int(cell['topology']=='chain'),
          int(cell['preprocessing']=='improved-slerp'),cell['scaled'],mode,samples,output]
    cmd=list(map(str,[drivers[engine][0]]+args))
    start=time.monotonic()
    t=sp.run(cmd,cwd=W,capture_output=True,timeout=180)
    log=dict(trial=trial,case=index,engine=engine,command=shlex.join(cmd),exit=t.returncode,
             elapsed=round(time.monotonic()-start,6),stderr=t.stderr.decode(errors='replace')[:680])
    print(json.dumps(log),file=commands,flush=True)
    if t.returncode:
        problems.append(log)
        print('failed',trial,index,engine,log['stderr'][:160],flush=True)
        return None
    rss,child=map(int,re.search(r'RSS_KiB self=(\d+) child=(\d+)',log['stderr']).groups())
    entries=list(csv.reader(io.StringIO(t.stdout.decode())))[1:]
    assert len(entries)==40*samples and all((int(r[0]),int(r[1]))==(i//40,i%40+1) for i,r in enumerate(entries))
    for row in entries:raw.writerow([trial,index,engine,*row])
    # Sampling noise cannot excuse a change in work or results.
    assert all(row[3:]==entries[i%40][3:] for i,row in enumerate(entries))
    sample_us=[]
    elapsed=[]
    counts=[0]*4
    for sample in range(samples):
        span=entries[40*sample+8:40*sample+40]
        ns=[int(z[2]) for z in span]
        assert min(ns)>0
        elapsed.extend(ns)
        sample_us.append(mean(ns)*.001)
        for z in span:
            for k in range(4):counts[k]+=int(z[k+3])
    ready,pseeds,vseeds,nz=counts
    checksum=entries[-1][-1]
    expected=[round(n*32*samples*float(cell['ready_fraction']))]+[int(cell[s])*samples//5 for s in
             ('position_seed_rows','velocity_seed_rows','nonzero_seed_rows')]
    payload=output.read_bytes()
    assert len(payload)==40*(25*n+13)*8
    state=sha(payload)
    seeds=sha(str([r[3:7] for r in entries]).encode())
    record=dict(trial=trial,case=index,engine=engine,**{k:cell[k] for k in keys},
                median_sample_us=median(sample_us),median_frame_us=median(elapsed)*.001,
                p95_frame_us=percentile(elapsed)*.001,peak_self_kib=rss,peak_child_kib=child,
                sample_means_us='|'.join(map(str,sample_us)),ready=ready,pseeds=pseeds,vseeds=vseeds,nonzero=nz,
                seed_counts=int(expected==counts),checksum=checksum,checksum_match=int(checksum==cell['state_checksum']),
                frame_seed_sha=seeds,trace_sha=state)
    return record,payload
pairs=[]
extras=[i for i,r in enumerate(tests) if r['topology']=='chain' and r['joints']=='32' and
    r['preprocessing']=='improved-slerp' and r['scaled']=='1' and r['mode']=='restart']
assert len(extras)==1
meta['representative']=extras[0]
meta['smoke']=a.smoke
meta['baseline_sha']=sha((S/'oracle.csv').read_bytes())
(R/'metadata.json').write_text(json.dumps(meta,indent=2))
allcases=list(range(96))
if a.smoke:allcases=[0,1,2,3,40,41,42,43,extras[0]]
start=time.monotonic()
with tempfile.TemporaryDirectory(dir=W) as tmp:
    for trial in range(1,2 if a.smoke else 11):
        todo=allcases if trial<=2 else extras
        for i in (todo if trial%2 else todo[::-1]):
            group=tests[i]
            assert group['mode']==modes[i%4]
            names=list(drivers)
            if (i+trial)%2==0:names.reverse()
            values={}
            for label in names:
                sample=one(label,group,i,trial,Path(tmp)/'run.bin')
                if sample is not None:values[label]=sample
            if 'direct' not in values:continue
            base,direct=values['direct']
            for name,(r,content) in values.items():
                prev=session.setdefault((name,i),(r['trace_sha'],r['frame_seed_sha']))
                r['repeat']=int(prev==(r['trace_sha'],r['frame_seed_sha']))
                r['frame_seed_match']=int(base['frame_seed_sha']==r['frame_seed_sha'])
                err=errors(direct,content,int(group['joints']))
                for f,v in zip(('dx','dangle','dv','domega','dimpulse','first_off'),err):r[f]=v
                r['physical']=int(not err[-1])
                r['admissible']=int(all(r[x] for x in ['seed_counts','frame_seed_match','physical','repeat']))
                if name in ('direct','ipc','batch'):r['admissible'] &= r['checksum_match']
                trials.append(r)
            for left,right in [('ipc','batch'),('base_float','new_float'),('base_double','new_double')]:
                if left not in values or right not in values:continue
                before=values[left][0];after=values[right][0]
                exact=all(before[k]==after[k] for k in ['trace_sha','frame_seed_sha','checksum'])
                eligible=exact and before['admissible'] and after['admissible']
                pairs.append(dict(case=i,trial=trial,before=left,after=right,trace_identical=int(exact),eligible=int(eligible),
                                  median_ratio=before['median_sample_us']/after['median_sample_us'],
                                  p95_ratio=before['p95_frame_us']/after['p95_frame_us']))
            if i%8==0 or i==extras[0]:print('trial',trial,'cell',i,'errors',len(problems),'elapsed',round(time.monotonic()-start,2),flush=True)
            if len(problems)>20:raise RuntimeError('widespread binary errors, see commands.jsonl')
        frames.flush()
        if trials:write('trials.csv',trials)
        if pairs:write('paired.csv',pairs)
frames.close()
commands.close()
digest_inputs()
shutil.copy(S/'oracle.csv',R)
bykey={(x['trial'],x['case'],x['engine']):x for x in trials}
drift=[]
for (r,k,which),v in bykey.items():
    if k%4==1 and (r,k-1,which) in bykey and bykey[r,k-1,which]['trace_sha']!=v['trace_sha']:
        drift.append([r,k,which])
summary={}
for d in drivers:
    rows=[r for r in trials if r['engine']==d and r['trial']<=2]
    summary[d]=dict(rows=len(rows),cases=len({v['case'] for v in rows}),
                    admissible=len({v['case'] for v in rows if v['admissible']})-len(
                    {v['case'] for v in rows if v['admissible']}&{v['case'] for v in rows if not v['admissible']}),
                    outside=sorted(set(v['case'] for v in rows if not v['admissible'])),
                    fields={k:sum(x[k] for x in rows) for k in ('seed_counts','frame_seed_match','checksum_match','repeat','physical')},
                    worst={k:max((x[k] for x in rows),default=None) for k in ('dx','dangle','dv','domega','dimpulse','peak_self_kib','peak_child_kib')})
ratios={}
for target in {r['after'] for r in pairs}:
    total=[r for r in pairs if r['after']==target]
    valid=[r for r in total if r['eligible']]
    ratios[target]={}
    for ident,rows in [('matrix',[r for r in valid if r['trial']<=2]),('representative',[r for r in valid if r['case']==extras[0]])]:
        ratios[target][ident]=dict(pairs=len(rows),cases=len({p['case'] for p in rows}),median_ratio=median(r['median_ratio'] for r in rows) if rows else None,
            median_p95_ratio=median(r['p95_ratio'] for r in rows) if rows else None)
    ratios[target]['different']=sum(not r['trace_identical'] for r in total)
meta.update(end=time.strftime('%FT%T%z'),end_load=os.getloadavg(),elapsed=time.monotonic()-start)
result=dict(run=meta,by_engine=summary,paired=ratios,problems=problems,plain_observe_drift=drift)
(R/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
if problems or drift or any(v['different'] for v in ratios.values()):raise SystemExit(1)
if any(v['outside'] for v in summary.values()):raise SystemExit(3)
