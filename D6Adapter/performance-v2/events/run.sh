#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C.UTF-8 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset LD_PRELOAD LD_LIBRARY_PATH
exec python3 -B - "$@" <<'PY'
import csv,json,os,math,statistics as st,subprocess as sp,sys,shutil
from pathlib import Path
r,w=(Path(x).resolve() for x in sys.argv[1:])
r.mkdir()
for name in ('inputs.sha256','driver.sha256','executables.sha256','commands.log','events.cpp'):
    shutil.copyfile(w/name,r/name)
def verify():
    for name in ('inputs.sha256','driver.sha256','executables.sha256'):
        sp.run(['sha256sum','-c','--quiet',name],cwd=w,check=True)
verify()
def check(ok,why):
    if not ok:raise ValueError(why)
def dump(name,items):
    with (r/name).open('w',newline='') as f:
        cs=csv.DictWriter(f,fieldnames=list(items[0]))
        cs.writeheader()
        cs.writerows(items)
def p95(values):
    return sorted(values)[math.ceil(.95*len(values))-1]
records=[]
signatures={}
names=['clear_continuity','reject_backend','reject_id','reroute']
for block in range(10):
    for p in ('float','double'):
        order=['base','next'] if block%2==0 else ['next','base']
        for ix,arm in enumerate(order+order[::-1]):
            cmd=[str(w/(arm+'-'+p)),(w/(arm+'.plugin')).read_text().strip(),'3','1','4']
            proc=sp.run(cmd,cwd=r,text=True,capture_output=True,timeout=60)
            lines=proc.stderr.splitlines()
            errors=[x for x in lines if not x.startswith('EVENT,')]
            with (r/'commands.jsonl').open('a') as log:
                print(json.dumps(dict(cmd=cmd,block=block,slot=ix,code=proc.returncode,stderr=errors[:5])),file=log)
            check(not proc.returncode,(cmd,proc.returncode,errors[:5]))
            out=list(csv.reader(proc.stdout.splitlines()))
            check(len(out)==4 and all(len(x)==44 and x[1:11]==out[0][1:11] for x in out),cmd)
            check(signatures.setdefault(p,out[0][1:11])==out[0][1:11],(cmd,'state mismatch'))
            frames=[list(map(int,x.split(',')[1:])) for x in lines if x.startswith('EVENT,')]
            check(len(frames)==128,cmd)
            for k,(sample,t,event,tgs,ns,step) in enumerate(frames):
                check((sample,t-8)==divmod(k,32) and event==t%4 and ns>0 and step>0,cmd)
                check(tgs==int(3<=t%8<=6) and step==int(out[sample][12+t-8]),cmd)
                records.append(dict(precision=p,arm=arm,block=block,slot=ix,sample=sample,frame=t+1,
                                    event=names[event],before='3B' if tgs^(event==3) else '3A',
                                    after='3B' if tgs else '3A',batch_ns=ns,step_ns=step,checksum=out[0][1]))
verify()
dump('events.csv',records)
points=[]
for key in sorted(set((a['precision'],a['arm'],a['event'],a['before'],a['after']) for a in records)):
    group=[a for a in records if (a['precision'],a['arm'],a['event'],a['before'],a['after'])==key]
    req=[a['batch_ns'] for a in group]
    step=[a['step_ns'] for a in group]
    check(len(group)==320,key)
    points.append(dict(zip(('precision','arm','event','before','after'),key),batches=len(req),
                       median_batch_ns=st.median(req),p95_batch_ns=p95(req),amortized_ns=st.median(req)/8,
                       median_step_us=st.median(step)/1000,p95_step_us=p95(step)/1000))
dump('points.csv',points)
summary=dict(cpus=sorted(os.sched_getaffinity(0)),points=len(points),batches=len(records),requests=len(records)*8,
             trajectories=signatures,classification='diagnostic only')
(r/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary))
PY
