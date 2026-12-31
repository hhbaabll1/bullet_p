"""Count interposable C++ allocations on the calling thread. Ignore all timing values."""
from pathlib import Path
import csv,json,os,statistics as stats,subprocess as sp,shutil,sys

r,w=(Path(x).resolve() for x in sys.argv[1:])
r.mkdir()
for name in ('inputs.sha256','driver.sha256','executables.sha256','commands.log','instrumented.cpp'):
    shutil.copyfile(w/name,r/name)
def verify():
    for name in ('inputs.sha256','driver.sha256','executables.sha256'):
        sp.run(['sha256sum','-c','--quiet',name],cwd=w,check=True)
verify()

def check(ok,detail):
    if not ok:raise RuntimeError(detail)

def dump(name,items):
    with (r/name).open('w',newline='') as f:
        a=csv.DictWriter(f,fieldnames=list(items[0]))
        a.writeheader()
        a.writerows(items)

ref={}
points=r.parent/'routes'/'points.csv'
if points.is_file():
    with points.open() as f:
        for row in csv.DictReader(f):
            ref[(row['precision'],row['route'],row['mode'],row['arm'])]=row['checksum']

records=[]
pairs=[]
repeat=5
def measure(precision,route,mode,arm):
    tag=dict(precision=precision,route=['','1','2','3A','3B'][route],
             mode=['builtin','advanced','paired','restart'][mode],arm=arm)
    cmd=[str(w/(arm+'-'+precision)),(w/(arm+'.plugin')).read_text().strip(),str(route),str(mode),str(repeat)]
    result=sp.run(cmd,cwd=r,capture_output=True,text=True,timeout=90)
    lines=result.stderr.splitlines()
    other=[x for x in lines if not x.startswith('ALLOC,')]
    with (r/'commands.jsonl').open('a') as log:
        print(json.dumps(dict(**tag,cmd=cmd,code=result.returncode,stderr=other[:10])),file=log)
    check(not result.returncode,(cmd,result.returncode,other[:5]))
    data=list(csv.reader(result.stdout.splitlines()))
    check(len(data)==repeat and all(len(a)==44 and int(a[0])==i for i,a in enumerate(data)),cmd)
    signature=data[0][1:11]
    check(all(a[1:11]==signature for a in data),(cmd,'non-repeatable state'))
    check(float(data[0][7])>1e-6 and (route==2 or float(data[0][5])>1e-6) and
          (route==1 or float(data[0][6])>1e-6),(cmd,'not loaded'))
    if ref:check(ref[tuple(tag.values())]==signature[0],(cmd,'different from timing run'))
    frames=[list(map(int,x.split(',')[1:])) for x in lines if x.startswith('ALLOC,')]
    check(len(frames)==40*repeat,(cmd,len(frames)))
    live=[]
    for k,(sample,t,n,b,arrays,aligned) in enumerate(frames):
        check((sample,t)==divmod(k,40) and n>=max(arrays,aligned) and b>=0,(cmd,k))
        rec=dict(**tag,sample=sample,frame=t+1,steady=int(t>=8),checksum=signature[0],
                 allocations=n,requested_bytes=b,arrays=arrays,aligned=aligned)
        records.append(rec)
        if t>=8:live.append(rec)
    counts=[a['allocations'] for a in live]
    sizes=[a['requested_bytes'] for a in live]
    # A valid native step may allocate zero objects after warmup. Validate
    # interception on the same executable with loaded two-phase worlds below.
    return signature,dict(calls=stats.mean(counts),min_calls=min(counts),max_calls=max(counts),
                          bytes=stats.mean(sizes),min_bytes=min(sizes),max_bytes=max(sizes))

for precision in ('float','double'):
    for route in range(1,5):
        for mode in range(4 if route in (1,3) else 2):
            old,a=measure(precision,route,mode,'base')
            new,b=measure(precision,route,mode,'next')
            tag={k:records[-1][k] for k in ('precision','route','mode')}
            pairs.append(dict(**tag,matching=int(old==new),base_checksum=old[0],next_checksum=new[0],
                              **{'base_'+k:v for k,v in a.items()},**{'next_'+k:v for k,v in b.items()},
                              saved_calls=a['calls']-b['calls'],saved_bytes=a['bytes']-b['bytes']))
verify()
for p in ('float','double'):
    for arm in ('base','next'):
        witnessed=[t for t in records if t['precision']==p and t['arm']==arm and t['mode']=='paired' and t['steady']]
        check(len(witnessed)==320 and all(t['allocations']>0 and t['requested_bytes']>0 for t in witnessed),
              ('no positive control',p,arm))
dump('frames.csv',records)
dump('comparisons.csv',pairs)
summary=dict(physical_mismatches=sum(not row['matching'] for row in pairs),
             crosscheck_routes=bool(ref),frames=len(records),steady=sum(row['steady'] for row in records),
             cpus=sorted(os.sched_getaffinity(0)),pairs=len(pairs))
for kind in ('calls','bytes'):
    for group,select in [('builtin',False),('external',True)]:
        values=[row['saved_'+kind] for row in pairs if (row['mode']!='builtin')==select]
        summary[group+'_'+kind]=dict(fewer=sum(v>0 for v in values),equal=values.count(0),more=sum(v<0 for v in values))
(r/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary))
if summary['physical_mismatches']:raise SystemExit(3)
