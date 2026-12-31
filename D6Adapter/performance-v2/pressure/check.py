"""Boundary checks with one sample. No claims about latency gains."""
import csv, gzip, hashlib, io, json, os, re, shlex, subprocess, sys, time
from pathlib import Path
if not __debug__:
    raise RuntimeError('Assertions required')
start=time.monotonic()
R,W=map(Path,sys.argv[1:])
sys.path.insert(0,str(W/'source'))
from diagnostics import errors
B=W/'bin'

def read(name):
    return (B/name).read_text().strip()

drivers={'direct':(B/'new/matrix_direct','-','-'),
         'ipc':(B/'new/matrix_float',read('ipc.provider'),read('ipc.client')),
         'batch':(B/'new/matrix_batch',read('batch.provider'),read('batch.client'))}
for p in ('float','double'):
    for v in ('base','new'):
        drivers[v+'_'+p]=(B/v/('matrix_'+p),read(v+'.provider'),'-')
results=[]
pairs=[]
outside=[]
with (R/'commands.jsonl').open('w') as commands, (R/'frames.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('joints engine sample frame step_ns ready pseeds vseeds nonzero digest'.split())
    for n in (1,256):
        data={}
        for key,(exe,provider,client) in drivers.items():
            dest=R/f'{n}-{key}.bin'
            # chain, Legacy, unit scaling, warm, 1 independent sample
            cmd=list(map(str,[exe,int(key in ('ipc','batch')),provider,client,n,1,0,0,2,1,dest]))
            t=subprocess.run(cmd,cwd=B,capture_output=True,timeout=12)
            stderr=t.stderr.decode(errors='replace')
            print(json.dumps(dict(command=shlex.join(cmd),code=t.returncode,stderr=stderr)),file=commands,flush=True)
            if t.returncode:
                raise RuntimeError((n,key,stderr))
            rows=list(csv.reader(io.StringIO(t.stdout.decode())))[1:]
            assert len(rows)==40
            counts=[]
            for i,row in enumerate(rows):
                assert (int(row[0]),int(row[1]))==(0,i+1) and int(row[2])>0
                writer.writerow([n,key,*row])
                counts.append(tuple(map(int,row[3:7])))
            assert counts[0]==(0,0,0,0) and sum(a[3] for a in counts)>0
            assert all(a[:3]==(n,6*n,0) for a in counts[1:]),(n,key,counts)
            payload=dest.read_bytes()
            assert len(payload)==40*(25*n+13)*8
            # Preserve traces in the result directory without duplicate raw files.
            with gzip.open(str(dest)+'.gz','xb',compresslevel=2) as stream:
                stream.write(payload)
            dest.unlink()
            data[key]=payload,counts
            direct,reference=data['direct']
            delta=errors(direct,payload,n)
            if delta[-1] or counts!=reference:
                outside.append([n,key])
            rss,worker=map(int,re.search(r'RSS_KiB self=(\d+) child=(\d+)',stderr).groups())
            results.append(dict(joints=n,engine=key,frames=40,ready=sum(a[0] for a in counts),
                    position_seed_rows=sum(a[1] for a in counts),nonzero=sum(a[3] for a in counts),
                    source_seed_counts=counts==reference,source_exact=payload==direct,
                    trace_sha=hashlib.sha256(payload).hexdigest(),checksum=rows[-1][-1],
                    peak_kib=rss,worker_kib=worker,measured_ms=sum(int(x[2]) for x in rows[8:])*1e-6,
                    **dict(zip(('dx','dangle','dv','domega','dimpulse','first_off'),delta))))
        for left,right in [('direct','ipc'),('ipc','batch'),('base_float','new_float'),('base_double','new_double')]:
            pairs.append(dict(joints=n,before=left,after=right,identical=data[left]==data[right]))
for name,rows in [('trials',results),('pairs',pairs)]:
    with (R/(name+'.csv')).open('w',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)
summary=dict(cpu=sorted(os.sched_getaffinity(0)),elapsed=time.monotonic()-start,checks=len(results),
             mode='warm',topology='chain',preprocessing='legacy',scaled=False,samples=1,frames=32,
             warmup=8,dt=1/128,iterations=[4,1],pairs=pairs,source_outside=outside)
(R/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary))
if not all(r['identical'] for r in pairs):
    raise SystemExit(1)
if outside:
    raise SystemExit(3)
