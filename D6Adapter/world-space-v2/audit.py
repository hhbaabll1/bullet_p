"""Independently compare shifted position, velocity, reaction, seeds and each solver visit."""
from pathlib import Path
import os,hashlib,csv,json,sys,subprocess as sp
from collections import defaultdict,Counter
assert __debug__
W,R,R22,F=[Path(os.environ[k]) for k in ['W','R','R22','F4']]
labels={1:'1',2:'2',3:'3A',4:'3B'}
def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()
def read(f):
    with f.open() as src:yield from csv.DictReader(src)
def write(f,x):
    with f.open('w',newline='') as dst:
        w=csv.DictWriter(dst,fieldnames=list(x[0]));w.writeheader();w.writerows(x)
def compare(file,extra):
    frames=list(read(R/file/'frames.csv'))
    groups=defaultdict(dict)
    ids={}
    ref={}
    for f in frames:
        key=tuple(f[k] for k in 'policy driver tgs_float capped reverse switching idle'.split())+(f['route'] if f['switching']=='0' else 'cycle',)
        off=int(f['offset']);i=f['id']
        if off in groups[key]:assert groups[key][off]==i
        groups[key][off]=i
        ids[i]=(key,off)
        ref[i,f['frame']]=f
    assert len(ids)==(957 if extra else 917) and len(ref)==len(frames)==(12024 if extra else 11184)
    shift=1048576 if extra else 2048
    mapping={}
    for k,g in groups.items():
        if k[-2]=='1' or (k[-1]=='cycle' and not extra):
            assert set(g)=={0}
            continue
        assert set(g)=={0,-shift,shift}
        for off in [-shift,shift]:mapping[g[off]]=g[0]
    assert len(mapping)==(592 if extra else 552)
    checks=[]
    for i,j in mapping.items():
        key=ids[i][0]
        route=labels[int(key[-1])] if key[-1]!='cycle' else 'switch'
        errs=dict(dx=0.,dv=0.,di=0.,dfdt=0.)
        n=21 if route=='switch' else 12
        for t in range(1,n+1):
            a,b=[ref[k,str(t)] for k in [i,j]]
            for field in a:
                if field not in ('a','b','c','id','offset'):assert a[field]==b[field],(i,t,field,a[field],b[field])
            for metric,cols in zip(errs,('a b c','va vb vc','total_p total_v','external point fixed')):
                errs[metric]=max(errs[metric],max(abs(float(a[u])-float(b[u])) for u in cols.split()))
        assert all(errs[k]<=v for k,v in zip(errs,(1e-5,1e-4,2e-5,2e-5)))
        checks.append(dict(route=route,id=i,reference=j,offset=ids[i][1],frames=n,**errs))
    def events(folder):
        allrows=defaultdict(list)
        for row in read(R/folder/'events.csv'):
            i=row.pop('id');allrows[i].append(tuple(row.values()))
        return allrows
    ev=events(file)
    for i,j in mapping.items():assert ev[i]==ev[j],(i,j)
    if not extra:
        old=list(read(R/'original/frames.csv'))
        assert len(old)==len(frames)
        for x,y in zip(old,frames):
            if x['offset']=='0':assert x==y
        raw=events('original')
        for i in ev:
            if ids[i][1]==0:assert ev[i]==raw[i]
    write(R/(file+'-pairs.csv'),checks)
    return dict(count=len(checks),by_route=dict(Counter(c['route'] for c in checks)),paired_frames=sum(c['frames'] for c in checks),
                paired_events=sum(len(ev[i]) for i in mapping),maxima={k:max(v[k] for v in checks) for k in errs},
                events=sum(len(row) for row in ev.values()),all_frames=len(frames),pairs=len(ids))
report={'standard':compare('four',False),'far':compare('far-four',True)}
baseline=list(read(R22/'analysis/translation_cases.csv'))
assert len(baseline)==552 and sum(int(x['outside_frames']) for x in baseline)==2967
report['historical']={r:sum(not int(x['outside_frames']) for x in baseline if x['route']==r) for r in labels.values()}
assert sum(report['historical'].values())==240
if '--early' not in sys.argv:
    for name,role in [('four','Release'),('four_tree','ASan+UBSan'),('four_public2','relocated SDK'),('four_checked','Debug + libstdc++ checks')]:
        for key in ['frames','events']:
            assert digest(R/('far-'+name)/(key+'.csv'))==digest(R/'far-four'/(key+'.csv'))
        report[name]=role
    assert not (R/'analysis').exists()
    with (R/'analysis.log').open('w') as log:sp.run(['python3','-B',F/'analyze11.py',R],check=True,stdout=log,stderr=sp.STDOUT)
    cases=list(read(R/'analysis/translation_cases.csv'))
    assert len(cases)==552 and all(int(x['outside_frames'])==0 for x in cases)
    for x,y in zip(cases,baseline):
        for k in 'id ref route policy driver relative tgs_float capped reverse offset'.split():assert x[k]==y[k]
    (R/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report))
