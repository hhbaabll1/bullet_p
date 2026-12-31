#!/usr/bin/env python3
"""Offline audit. All checks run outside the timing region."""
from collections import defaultdict, Counter
from pathlib import Path
from statistics import median as med,mean
import sys,csv,json,gzip,hashlib,math,subprocess as sp,random
if not __debug__:raise RuntimeError("disable -O")
r=Path(sys.argv[1]).resolve(strict=True)
def read(f):
    with (r/f).open(newline='') as t:return list(csv.DictReader(t))
def data(f):return json.loads((r/f).read_text())
def sha(p):
    with p.open('rb') as h:return hashlib.file_digest(h,'sha256').hexdigest()
def check(f,root):
    for s in f.read_text().splitlines():
        d,k=s.split('  ',1)
        path=(root/k).resolve(strict=True)
        assert path.is_relative_to(root) and sha(path)==d,k
def p95(v):return sorted(v)[math.ceil(len(v)*.95)-1]
def close(a,b):assert math.isclose(float(a),float(b),rel_tol=1e-11,abs_tol=1e-10),(a,b)
def ci(t):
    g=random.Random(20261221)
    k=sorted(med(g.choices(t,k=len(t))) for _ in range(5000))
    return k[124],k[4874]
def thresholds(x,g,v):
    assert all(t>=0 and math.isfinite(t) for t in (x,g,v))
    return dict(loose=max(x,g)<=1e-3 and v<=.05,strict=max(x,g)<=1e-4 and v<=.005)
if (r/'SHA256SUMS').is_file():check(r/'SHA256SUMS',r)
if (r/'bundle.sha256').is_file():check(r/'bundle.sha256',r)
def frozen():
    proto=read('frozen/sealed.csv')
    assert len(proto)==96 and len({tuple(v.values())[:5] for v in proto})==96
    for name in ['run1','run2']:
        seq=read('frozen/'+name+'.csv')
        assert 'checks=12961968 failures=0' in (r/'frozen'/(name+'.log')).read_text()
        assert len(seq)==96
        for x,y in zip(proto,seq):
            for k in list(x)[:8]+list(x)[12:]:assert x[k]==y[k],(k,x[k],y[k])
    for f,m in [('check',37344),('first-step-check',544)]:
        assert f'checks={m} failures=0' in (r/'frozen'/(f+'.log')).read_text()
    print('PASS original 96 x 2')
def identity():
    assert (r/'before.git').read_bytes()==(r/'after.git').read_bytes()
    for n in ['before','after']:
        assert 'BASELINES OK' in (r/(n+'.log')).read_text()
    for q in 'before build original cost routes cost-audit bind fxbuild smoke extra fixed confirmation after'.split():
        assert int((r/(q+'.rc')).read_text())==0,q
    assert int((r/'protect.rc').read_text()) in (0,3)
    print('PASS input snapshots')
def grid():
    env=data('precision/environment.json')
    assert env['cpu']==[2] and not env['smoke']
    meta=data('precision/summary.json')
    assert meta['points']==540 and meta['cases']==90 and meta['targets']==180
    check(r/'precision/frozen.sha256',r/'precision')
    assert meta['frozen']==sha(r/'precision/best.csv')
    rec=read('precision/runs.csv')
    assert len(rec)==meta['processes']
    group=defaultdict(list)
    def key(x):return x['world'],x['route'],x['profile']
    frames=0
    with (r/'precision/commands.jsonl').open() as h:
        for index,x in enumerate(rec):
            d=json.loads(next(h))
            z=tuple(d['case']);k=d['k']
            assert d['code']==0 and key(x)==z and int(x['k'])==k and x['stage']==d['stage']
            assert int(x['block'])==d['block'] and int(x['slot'])==d['slot']
            t=[v.split(',') for v in d['stdout'].strip().splitlines()]
            a=t[0]
            if z[0]=='chain':
                assert len(t)==1 and len(a)==46 and int(a[1])==k
                assert a[0]==(z[1].split('_')[1] if z[2]=='original32' else z[1])
                assert a[6]==x['hash'] and '|'.join(a[2:7])==x['signature']
                dx,dv,dg=map(float,a[2:5])
                times=list(map(float,a[9:14]))
                lat=list(map(float,a[14:]))
                frames+=192
            else:
                assert len(t)==5 and all(o[1:11]==a[1:11] and len(o)==44 for o in t)
                assert a[1]==x['hash'] and '|'.join(a[1:11])==x['signature']
                dx,dg,dv=map(float,a[2:5])
                route=z[1].split('_')[0]
                assert int(a[10])==(k+k//2 if route in ('3A','3B') else 0)
                assert int(a[9])==8*((6 if route!='1' else 0)+int(route in ('2','3B')))
                assert float(a[7])>1e-6 and (route=='2' or float(a[5])>1e-6) and (route=='1' or float(a[6])>1e-6)
                batches=[[float(y)*.001 for y in v[12:]] for v in t]
                times=list(map(mean,batches))
                lat=sum(batches,[])
                frames+=160
            for n,v in zip(('x_m','gap_m','speed_m_s'),(dx,dg,dv)):close(x[n],v)
            for a0,b0 in thresholds(dx,dg,dv).items():assert int(x[a0])==b0
            close(x['us'],med(times))
            close(x['p95_us'],p95(lat))
            group[x['stage'],z,k].append((x,lat))
        assert not h.read().strip()
    assert frames==meta['timed_steps']
    scans=read('precision/grid.csv')
    lookup={(key(x),int(x['k'])):x for x in scans}
    assert len(scans)==len(lookup)==540
    for (z,k),p in lookup.items():
        assert k in (4,8,16,32,64,128)
        items=group['scan',z,k]
        assert [int(x['block']) for x,_ in items]==list(range(4))
        for x,_ in items:
            assert all(x[t]==p[t] for t in ('signature','hash','x_m','gap_m','speed_m_s','loose','strict'))
        close(p['us'],med(float(x['us']) for x,_ in items))
        close(p['p95_us'],p95([a for _,v in items for a in v]))
    old={(x['impl'],x['precision'],x['route'],int(x['k'])):x for x in read('cost/grid.csv')}
    match=0
    for (z,k),p in lookup.items():
        if z[0]=='chain' and z[2] in ['original32','default']:
            a,b,n= ('after','double',z[1]) if z[2]=='default' else (z[1].split('_')[0],'float',z[1].split('_')[1])
            v=old[a,b,n,k]
            assert v['state_hash']==p['hash'] and (v['loose'],v['strict'])==(p['loose'],p['strict'])
            match+=1
    assert match==102
    points={(z['route'],z['mode']):z for z in read('routes/points.csv') if z['precision']=='double' and z['arm']=='next'}
    for (z,k),p in lookup.items():
        if z[0]=='shared' and k==4 and z[2]=='default':
            n,m=z[1].split('_');v=points[n,'advanced' if m=='single' else m]
            assert v['checksum']==p['hash'] and (v['loose'],v['strict'])==(p['loose'],p['strict'])
    best=read('precision/best.csv')
    assert len(best)==180
    winners={(key(t),t['target']):t for t in read('precision/validated.csv')}
    assert len(winners)==meta['qualified']
    blocks={(key(t),t['target'],int(t['block'])):t for t in read('precision/blocks.csv')}
    assert len(blocks)==len(winners)*10
    validated=set()
    for x in best:
        z,t=key(x),x['target']
        candidates=[v for (c,k),v in lookup.items() if c==z and int(v[t])]
        assert len(candidates)==int(x['eligible'])
        if not candidates:
            assert x['k']=='' and (z,t) not in winners
            continue
        pp=min(candidates,key=lambda t:(float(t['us']),int(t['k'])))
        k=int(pp['k'])
        v=winners[z,t]
        assert v['k']==pp['k']==x['k'] and pp['hash']==v['hash']==x['hash']
        samples=group['validation',z,k]
        validated.add((z,k))
        assert len(samples)==20 and all(y['signature']==pp['signature'] and y[t]=='1' for y,_ in samples)
        close(v['p95_us'],p95([d for _,q in samples for d in q]))
        for b in range(10):
            u=[y for y,_ in samples if int(y['block'])==b]
            assert len(u)==2
            close(blocks[z,t,b]['us'],mean(float(q['us']) for q in u))
        close(v['us'],med(float(blocks[z,t,b]['us']) for b in range(10)))
    assert len(rec)==2160+20*len(validated)
    for z,k in validated:
        samples=group['validation',z,k]
        for b in range(10):
            slots=[int(y['slot']) for y,_ in samples if int(y['block'])==b]
            assert sum(slots)==2*len(validated)-1
    for x in read('precision/comparisons.csv'):
        z,t=key(x),x['target']
        a=(z[0],x['ref_route'],x['ref_profile'])
        ratios=[float(blocks[z,t,b]['us'])/float(blocks[a,t,b]['us']) for b in range(10)]
        low,high=ci(ratios)
        close(med(ratios),x['candidate_over_ref']);close(low,x['low']);close(high,x['high'])
    print('PASS matched grid, selectors and blocks',len(rec),frames,len(winners))
def fixed():
    s=data('fixed/summary.json')
    assert s['cases']==96 and s['frames']==307200 and s['launches']==1536 and s['common_count']==56
    assert data('fixed/metadata.json')['cpu']==[2]
    trials={(x['trial'],x['case'],x['engine']):x for x in read('fixed/trials.csv')}
    assert len(trials)==1536
    cases={(x['case'],x['engine']):x for x in read('fixed/cases.csv')}
    assert len(cases)==768
    timings=defaultdict(list)
    refs=read('fixed/oracle.csv')
    columns=['ready','pseeds','vseeds','nonzero']
    with gzip.open(r/'fixed/frames.csv.gz','rt',newline='') as f:
        raw=csv.DictReader(f)
        for i in range(len(trials)):
            items=[next(raw) for _ in range(200)]
            x=items[0]
            name=(x['trial'],x['case'],x['engine'])
            info=trials[name]
            seed=[]
            batches=[]
            for idx,d in enumerate(items):
                assert name==(d['trial'],d['case'],d['engine'])
                assert int(d['frame'])==idx%40+1 and int(d['sample'])==idx//40
                seed.append([d[k] for k in columns])
                assert seed[-1]==seed[idx%40] and d['digest']==items[idx%40]['digest']
                if idx%40>=8:
                    assert int(d['step_ns'])>0
                    timings[name[1:]].append(int(d['step_ns']))
            assert hashlib.sha256(str(seed).encode()).hexdigest()==info['frame_seed_sha']==trials[name[0],name[1],'direct']['frame_seed_sha']
            for sample in range(5):
                batches.append(mean(int(t['step_ns']) for t in items[sample*40+8:sample*40+40])*.001)
            close(info['median_sample_us'],med(batches))
            assert info['trace_sha']==trials['1',*name[1:]]['trace_sha']
            if name[2]=='direct':assert items[-1]['digest']==refs[int(name[1])]['state_checksum']
            for k in ('frame_seed_match','seed_counts','frozen_match','repeat'):assert info[k]=='1'
        assert next(raw,None) is None
    for key,d in cases.items():
        times=timings[key]
        assert len(times)==320
        close(d['p95_us'],p95(times)*.001)
        close(d['median_us'],med(float(trials[trial,*key]['median_sample_us']) for trial in ('1','2')))
        passed=all(float(d[k])<=v for k,v in zip(('dx','dangle','dv','domega','dimpulse'),(1e-5,1e-5,1e-4,1e-4,2e-5)))
        assert passed==(d['admissible']=='1')
        if passed:close(d['ratio_to_direct'],float(d['median_us'])/float(cases[key[0],'direct']['median_us']))
        else:assert d['ratio_to_direct']==''
    common=[str(j) for j in range(96) if all(cases[str(j),n]['admissible']=='1' for n in s['passed'])]
    assert list(map(int,common))==s['common_cases']
    for n,count in s['passed'].items():
        valid=[x for x in cases.values() if x['engine']==n and x['admissible']=='1']
        assert len(valid)==count
        close(s['common_ratio_to_direct'][n],med(float(x['ratio_to_direct']) for x in valid if x['case'] in common))
    print('PASS 96 cases, 8 programs/policies, 2 rounds',s['passed'])
def original():
    sp.run([sys.executable,'-B',Path(__file__).with_name('audit.py'),r/'cost'],check=True)
    assert all(x['same_physics']=='1' for x in read('cost/fixed.csv'))
    meta=data('routes/summary.json')
    assert meta['cpus']==[2] and meta['points']==72 and meta['frames']==230400 and not meta['mismatches']
    pts=read('routes/points.csv')
    assert len(pts)==72 and all(v['processes']=='20' for v in pts)
    samples=defaultdict(list)
    for x in read('routes/samples.csv'):
        ns=[int(x['ns_'+str(j)]) for j in range(9,41)]
        assert min(ns)>0
        close(x['mean_us'],mean(ns)*.001)
        samples[tuple(x[k] for k in ('precision','route','mode','arm'))].append(x)
    for t in pts:
        sub=samples[tuple(t[k] for k in ('precision','route','mode','arm'))]
        assert len(sub)==100 and all(v['checksum']==t['checksum'] for v in sub)
        close(t['frame_p95_us'],p95([int(x['ns_'+str(j)])*.001 for x in sub for j in range(9,41)]))
    comp=[v for v in read('routes/comparisons.csv') if v['group']=='B']
    assert len(comp)==16 and all(v['matching']=='1' and v['loose']=='1' for v in comp)
    print('PASS shared fixed-budget routes 16/16')
def confirm():
    check(r/'confirmation/frozen.sha256',r)
    results=read('confirmation/summary.csv')
    assert len(results)==26
    blocks=read('confirmation/blocks.csv')
    assert len(blocks)==260
    jobs=defaultdict(list)
    with (r/'confirmation/commands.jsonl').open() as h:
        for line in h:
            x=json.loads(line)
            assert x['code']==0
            vals=x['stdout'].strip().split(',')
            jobs[x['name'],x['target'],x['block']].append((med(map(float,vals[9:14])),list(map(float,vals[14:])),x['arm'][0]))
    for q in results:
        n,t=q['route'],q['target']
        items=[b for b in blocks if b['route']==n and b['target']==t]
        assert len(items)==10
        ratios=[]
        tails=[[],[]]
        for b in items:
            k=int(b['block'])
            assert b['pattern']==('ABBA' if k%2==0 else 'BAAB')
            times=[[],[]]
            for (us,lat,who),slot in zip(jobs[n,t,k],b['pattern'],strict=True):
                assert (who=='after')==(slot=='B')
                times[int(slot=='B')].append(us)
                tails[int(slot=='B')].extend(lat)
            a,c=map(mean,times)
            close(a,b['ref_us']);close(c,b['us']);close(c/a,b['ratio'])
            ratios.append(c/a)
        low,high=ci(ratios)
        close(q['ratio'],med(ratios));close(q['low'],low);close(q['high'],high)
        close(q['ref_p95'],p95(tails[0]));close(q['p95'],p95(tails[1]))
    print('PASS ABBA/BAAB confirmations 26 x 10')
tasks=[frozen,original,grid,fixed,confirm,identity]
for task in tasks:
    if len(sys.argv)<3 or task.__name__ in sys.argv[2:]:task()
