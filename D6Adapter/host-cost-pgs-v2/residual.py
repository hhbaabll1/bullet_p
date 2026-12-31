"""Stricter residual check for the pinned pure SI scene; independent of the A/A noise flag."""
import csv,json,random,statistics as st,io,collections,math
from pathlib import Path
def read(p):return p.read_text(encoding='utf8')
def rows(p):return list(csv.DictReader(io.StringIO(read(p))))
def interval(pairs,rng):
    boot=sorted(st.median(rng.choices(pairs,k=len(pairs))) for _ in range(5000))
    return st.median(pairs),boot[124],boot[4874]
def audit(R,table):
    matched={}
    out=io.StringIO()
    w=csv.writer(out,lineterminator='\n')
    w.writerow('trial precision comparison cost_pct lo_pct hi_pct original_decision'.split())
    results=[]
    for tag in ('pgs-extra','pgs-recheck'):
        d=R/tag
        assert read(d/'executables.sha256')==read(R/'official/executables.sha256')
        s=json.loads(read(d/'summary.json'))
        assert (s['cpus'],s['frames'],s['blocks'],s['samples'],s['points'])==([2],652800,20,51,10)
        samples=collections.defaultdict(list)
        arms=collections.defaultdict(list)
        for x in rows(d/'samples.csv'):
            p=x['precision']
            assert x['route']=='1' and x['mode']=='builtin'
            sig=tuple(x[k] for k in 'checksum peak_x gap peak_v point_impulse fixed_impulse d6_impulse si_published tgs_rows overlap'.split())
            assert matched.setdefault(p,sig)==sig
            assert max(float(x['peak_x']),float(x['gap']))<=1e-4 and float(x['peak_v'])<=.005
            v=[int(x['ns_'+str(n)]) for n in range(9,41)]
            mean=sum(v)/32000
            assert min(v)>0 and mean==float(x['mean_us'])
            samples[p,x['arm'],int(x['block']),int(x['slot'])].append(mean)
        assert len(samples)==400 and all(len(s)==51 for s in samples.values())
        for x in rows(d/'blocks.csv'):
            p,a,b=x['precision'],x['arm'],int(x['block'])
            ends=[(j,st.median(samples[p,a,b,j])) for j in range(10) if (p,a,b,j) in samples]
            assert len(ends)==2 and ends[0][0]+ends[1][0]==9
            center=st.mean(k[1] for k in ends)
            assert float(x['center_us'])==center and len(arms[p,a])==b
            arms[p,a].append(center)
        assert len(arms)==10 and all(len(v)==20 for v in arms.values())
        comps=rows(d/'comparisons.csv')
        assert len(comps)==10
        rng=random.Random(2019)
        for x in comps:
            assert x['matching']==x['strict']=='1'
            p=x['precision'];g=x['group']
            v=[u/t for u,t in zip(arms[p,x['ref']],arms[p,x['candidate']])]
            mid,lo,hi=interval(v,rng)
            assert (mid,lo,hi)==tuple(float(x[k]) for k in ['speed_ratio','ci_low','ci_high'])
            cost,low,high=[(1/r-1)*100 for r in (mid,hi,lo)]
            w.writerow([tag,p,g,*[round(t,5) for t in (cost,low,high)],x['decision']])
            if g in ('D_install','D_all'):
                assert x['ref']=='stock' and x['candidate']==('next' if g=='D_all' else 'closed-next')
                results.append((tag,p,g,high))
    assert len(set(x[:3] for x in results))==8
    merged=[x for x in csv.DictReader(io.StringIO(table)) if x['group'] in ('D_all','D_install') and x['route']=='1']
    assert len(merged)==4 and all(x['strict']=='1' for x in merged)
    for p in ('float','double'):
        a=R/'guard'/('previous-'+p+'.csv')
        guards=rows(a)
        assert len(guards)==416 and len({(x['case'],x['seed']) for x in guards})==416
        assert sum(int(x['compact']) for x in guards)==192
        for mode in ('profile','release','san'):assert a.read_bytes()==(R/'guard'/(mode+'-'+p+'.csv')).read_bytes()
        for file,col,n in [('raw','signature',12*12*19),('distribution','hash',10*8*17)]:
            points=[r for r in rows(R/'profile'/(file+'.csv')) if r['precision']==p]
            assert len(points)==n and all(matched[p][0]==r[col] for r in points)
            if file=='raw':
                assert all(int(x['groups'])>0 and int(x['hits'])==(int(x['groups']) if x['mode'] in ('guard','joint-loop','scalar') else 0) for x in points)
        assert (p+' san 13x32 MATCH') in read(R/'guard.log')
    criteria=dict(long_runs_pass=sum(hi<=0 for _,_,_,hi in results),
                  formal_pooled_pass=sum(float(t['hi_pct'])<=0 for t in merged),
                  longest_upper_pct=round(max(hi for _,_,_,hi in results),5),guard_cases=832)
    criteria['passed']=criteria['long_runs_pass']==8 and criteria['formal_pooled_pass']==4
    return out.getvalue(),criteria
