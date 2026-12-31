"""Strict paired results. Never require two different registration lists to compare equal."""
from pathlib import Path
from collections import defaultdict,Counter
import csv,math,sys,json
assert __debug__
def rows(f):
    with f.open() as src:
        yield from csv.DictReader(src)
def trace(path):
    out=defaultdict(list)
    for x in rows(path):
        i=x.pop('id')
        out[i].append(tuple(x.values()))
    return out
def key(x):
    return tuple(x[k] for k in 'route policy driver tgs_float capped offset switching frame'.split())
def gap(a,b):
    return [max(abs(float(a[k])-float(b[k])) for k in keys.split()) for keys in
            ('a b c','va vb vc','total_p total_v','external point fixed')]
def strict(gaps):
    return all(x<=y for x,y in zip(gaps,[1e-5,1e-4,1e-5,1e-5]))
def check(name,frame_file,event_file,registry=None,base=None):
    expected={'four':(11184,4968,210),'far':(12024,4968,630),'raw':(11184,4968,210),
              'order4':(576,288,0),'order16':(576,288,0)}[name]
    data=list(rows(frame_file))
    assert len(data)==expected[0]
    assert all(math.isfinite(float(v)) for x in data for v in x.values())
    primary={key(x):x for x in data if x['reverse']=='0' and x['idle']=='0'}
    ids={}
    result=Counter();before=Counter();diff=Counter()
    values=[]
    old={}
    if base:
        baseline=list(rows(base/'frames.csv'))
        assert len(baseline)==len(data)
        old={(x['id'],x['frame']):x for x in baseline}
        assert len(old)==len(data)
    for x in data:
        i,t=x['id'],x['frame']
        if x['reverse']=='0':
            if base:assert old[i,t]==x,(name,i,t,'forward changed')
            continue
        b=primary[key(x)]
        j=b['id']
        assert i!=j and ids.setdefault(i,j)==j
        metrics=gap(x,b)
        assert all(v==0 for v in metrics) and strict(metrics),(name,i,t,metrics)
        for k in x:
            if k not in ('id','reverse'):assert x[k]==b[k],(name,i,t,k,x[k],b[k])
        group='switch' if x['switching']=='1' else ['','1','2','3A','3B'][int(x['route'])]
        result[group]+=1
        if base:
            g=gap(old[i,t],old[j,t])
            if not strict(g):before[group]+=1
            if any(g):diff[group]+=1
        if registry is not None:
            left,right=registry[j,t],registry[i,t]
            assert left[0:2]==[x['route'],'0'] and right[0:2]==[x['route'],'1']
            if group!='switch' or t=='1':
                assert left[2][0]=='1' and right[2][-1]=='1' and left[2]!=right[2]
            assert left[3:]==right[3:],(name,i,t,left,right)
        values.append((group,i,j,t,*metrics))
    count=result.get('switch',0)
    assert (sum(result.values())-count,count)==expected[1:]
    events=trace(event_file)
    assert len(events)==len(set(x['id'] for x in data))
    for i,j in ids.items():assert events[i]==events[j],(name,i,j,'event divergence')
    n=sum(len(events[i]) for i in ids)
    if base:
        ref=trace(base/'events.csv')
        for i in events:
            if i not in ids:assert events[i]==ref[i],(name,i,'forward events changed')
    return dict(matched=dict(result),paired_events=n,paired_trajectories=len(ids),total_frames=len(data),
                off_outside=dict(before),off_nonzero=dict(diff)),values
if __name__=='__main__':
    d=Path(sys.argv[1])
    for name in ('four','far','order4','order16'):
        print(name,check(name,d/(name+'-frames.csv'),d/(name+'-events.csv'))[0])
