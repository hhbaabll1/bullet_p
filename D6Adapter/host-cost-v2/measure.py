"""Verify the historical paired protocol. Complement it with combined 20-block estimates."""
from pathlib import Path
import sys,json,csv,io,collections,math,statistics as st,random
assert __debug__
def read(p):return p.read_text(encoding='utf8')
def rows(p):return list(csv.DictReader(io.StringIO(read(p))))
def perc(xx,p):return sorted(xx)[math.ceil(len(xx)*p)-1]
def summarize(root):
    out=[];by={};signatures={};blocks={}
    names=['baseline','official','confirm']
    for test in names:
        d=root/test
        results=json.loads(read(d/'summary.json'))
        assert results['cpus']==[2] and results['blocks']==10 and results['samples']==5
        assert results['points']==72 and results['frames']==230400 and not results['mismatches']
        data=rows(d/'samples.csv')
        assert len(data)==7200
        def key(r):return tuple(r[k] for k in ('precision','route','mode','arm'))
        samples=collections.defaultdict(list)
        raw=collections.defaultdict(list)
        for r in data:
            k=key(r)
            state=tuple(r[x] for x in ('checksum','peak_x','gap','peak_v','point_impulse','fixed_impulse','d6_impulse','si_published','tgs_rows','overlap'))
            assert state==signatures.setdefault(k,state),(test,k)
            assert int(r['overlap'])==(6 if k[1].startswith('3') else 0)
            frames=[int(r['ns_'+str(i)]) for i in range(9,41)]
            assert min(frames)>0 and sum(frames)/32000==float(r['mean_us'])
            samples[k,int(r['block']),int(r['slot'])].append(sum(frames)/32000)
            raw[k].extend(frames)
        assert len(samples)==1440 and all(len(v)==5 for v in samples.values())
        blocks[test]=b=collections.defaultdict(list)
        for row in rows(d/'blocks.csv'):
            k=key(row);i=int(row['block'])
            assert i==len(b[k])
            v=sorted((slot,st.median(samples[k,i,slot])) for slot in range(10) if (k,i,slot) in samples)
            assert len(v)==2 and v[0][0]+v[1][0]==(9 if k[2]=='builtin' else 3)
            t=[x[1] for x in v];c=st.mean(t)
            assert c==float(row['center_us']) and abs(t[0]-t[1])/c==float(row['aa_fraction'])
            b[k].append((c,float(row['aa_fraction'])))
        assert len(b)==72 and all(len(xx)==10 for xx in b.values())
        for r in rows(d/'points.csv'):
            assert int(r['frames'])==3200 and float(r['frame_p95_us'])==perc(raw[key(r)],.95)/1000
        table=rows(d/'comparisons.csv')
        assert len(table)==72
        by[test]={(r['group'],r['precision'],r['route'],r['mode']):r for r in table if r['group']!='B_builtin'}
        assert len(by[test])==56 and all(x['matching']=='1' and x['loose']=='1' for x in by[test].values())
    rng=random.Random(2019)
    def fmt(x):return f'{x:.5f}'
    for descriptor,primary in sorted(by['official'].items()):
        group,p,route,mode=descriptor
        paired=[];noise=[];measure=[]
        for tag in names:
            row=by[tag][descriptor]
            ref=blocks[tag][p,route,mode,row['ref']]
            cand=blocks[tag][p,route,mode,row['candidate']]
            ratios=[l[0]/r[0] for l,r in zip(ref,cand)]
            assert st.median(ratios)==float(row['speed_ratio'])
            assert perc([n for t,n in ref+cand],.95)==float(row['aa_p95'])
            measure.append(fmt((1/st.median(ratios)-1)*100))
            if tag!='baseline':
                paired.extend(ratios);noise.extend(n for t,n in ref+cand)
        speed=st.median(paired);aa=perc(noise,.95)
        bootstrap=[st.median(rng.choices(paired,k=len(paired))) for _ in range(5000)]
        lo,hi=perc(bootstrap,.025),perc(bootstrap,.975)
        decision='slower' if hi<1 and speed<1-aa else 'faster' if lo>1 and speed>1+aa else 'unresolved'
        second=by['confirm'][descriptor]
        out.append([*descriptor,*measure,fmt((1/speed-1)*100),fmt((1/hi-1)*100),fmt((1/lo-1)*100),
            fmt(aa*100),primary['decision'],second['decision'],decision,primary['strict'],
            fmt(float(primary['ref_us'])),fmt(float(primary['candidate_us'])),fmt(float(primary['ref_p95'])),fmt(float(primary['candidate_p95']))])
    header='group precision route mode prior_pct first_pct repeat_pct pooled_pct lo_pct hi_pct aa_p95_pct first_decision repeat_decision pooled_decision strict first_ref_us first_candidate_us first_ref_p95_us first_candidate_p95_us'.split()
    s=io.StringIO();w=csv.writer(s,lineterminator='\n');w.writerow(header);w.writerows(out)
    summary={}
    for g in sorted(set(r[0] for r in out)):
        t=[r for r in out if r[0]==g]
        summary[g]=dict(n=len(t),prior=round(st.median(float(r[4]) for r in t),4),pooled=round(st.median(float(r[7]) for r in t),4),
          slower=[sum(r[i]=='slower' for r in t) for i in (11,12,13)],
          faster=[sum(r[i]=='faster' for r in t) for i in (11,12,13)],strict=sum(int(r[14]) for r in t))
    return s.getvalue(),summary
if __name__=='__main__':
    f,s=summarize(Path(sys.argv[1]))
    print(json.dumps(s,indent=2))
    print('\n'.join(x for x in f.splitlines() if x.startswith('D_all,')))
