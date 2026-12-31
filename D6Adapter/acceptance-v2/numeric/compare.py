"""Offline replay of independent SDK, direct D6, compatibility and live tables.
Keep numeric failures in the tables, distinct from changes relative to baseline.
"""
import csv, json, math, sys
from pathlib import Path
if not __debug__: raise RuntimeError("run without -O")
d=Path(sys.argv[1])
labels="free lock_x lock_twist drive_x drive_twist interval locked6 distance twist_range cone pyramid swing slerp split_swing".split()
cases="free lock_x lock_x_pair lock_twist lock_twist_pair drive_x drive_x_pair drive_twist drive_twist_pair upper lower limit_pair".split()
limits=cases[-3:]
fields="dx_m dangle_rad dv_m_s domega_rad_s".split()
tol=(1e-5,1e-5,1e-4,1e-4)
phasefields="position_rhs velocity_rhs position_total velocity_total lower upper".split()
summary=dict(poses=238,raw_rows=459,fields=12512,cases=cases,tolerances=dict(zip(fields,tol)),
             samples=0,comparisons={},phase={},raw_differences={},unexpected=[])
def write(name,arr):
    with (d/name).open('w',newline='') as f:csv.writer(f).writerows(arr)
def read(name):
    with (d/name).open() as f:yield from csv.reader(f)
def values(strings,n):
    a=list(map(float,strings))
    assert len(a)==n and all(map(math.isfinite,a))
    return a
def raw(p):
    a={}
    for i,k,j,*v in read(p+'.rows'):
        key=int(i),int(k),int(j)
        assert key not in a
        a[key]=values(v,14 if key[-1]==-1 else 20)
    expected=[]
    for i in range(len(labels)):
        for k in range(-8,9):
            n=a[i,k,-1][0]
            assert int(n)==n and 0<=n<=20
            expected.extend((i,k,j) for j in range(-1,int(n)))
    assert list(a)==expected and len(a)==238+459 and sum(map(len,a.values()))==12512
    return a
def load(name,engines):
    tables={e:{} for e in engines}
    for engine,c,f,b,*v in read(name+'.csv'):
        x,q,w,vx,wx=values(v,5)
        assert abs(q*q+w*w-1)<1e-5
        key=c,int(f),int(b)
        t=tables[engine]
        assert key not in t
        t[key]=(x,2*math.atan2(q,w),vx,wx)
    for e,t in tables.items():
        sub=limits if e.endswith('erp1') else cases
        assert list(t)==[(c,f,b) for c in sub for f in range(1,33) for b in range(2)],e
        summary['samples']+=len(t)
    return tables
def phase(p):
    a={}
    for c,f,k,*v in read(p+'.phase.csv'):
        key=c,int(f),int(k)
        assert key not in a
        a[key]=values(v,6)
    assert list(a)==[(c,f,k) for c in cases if c!='free' for f in range(1,33) for k in range(2 if c in limits else 1)]
    assert len(a)==448
    return a
trajectories=[['precision','engine','reference','case','role','inside',*fields,*['peak_frame_'+s for s in fields],'first_outside']]
rows=[['precision','probe','inputs','rows','fields','different','max_delta']]
deltas=[['precision','case','frame','row','field','source','v2','absolute_error','tolerance','inside']]
def compare(p,a,b,data,role='acceptance'):
    key='/'.join([p,a,b])
    subset=limits if a.endswith('erp1') else cases
    failed=[]
    maxima=[0.]*4
    for c in subset:
        worst=[0.]*4
        peak=[0]*4
        first=0
        for f in range(1,33):
            for side in range(2):
                k=c,f,side
                for i,(x,y) in enumerate(zip(data[a][k],data[b][k])):
                    err=abs(math.remainder(x-y,2*math.pi) if i==1 else x-y)
                    if err>worst[i]:worst[i]=err;peak[i]=f
                    if err>tol[i] and not first:first=f
        if first:failed.append(c)
        maxima=list(map(max,worst,maxima))
        trajectories.append([p,a,b,c,role,int(not first),*worst,*peak,first])
    info=dict(cases=len(subset),passed=len(subset)-len(failed),role=role,outside=failed,maxima=maxima)
    summary['comparisons'][key]=info
    print(key,'passed',info['passed'],'/',len(subset),role,'outside',failed)
    if role=='cross_solver':return
    if role=='default_si':
        if any(c not in limits for c in failed) or maxima[0]>=.013 or maxima[2]>=.6:summary['unexpected'].append(key)
    elif failed:summary['unexpected'].append(key)
sdk=raw('sdk')
ref=load('sdk',['sdk_pgs','sdk_tgs'])
ref.update(load('source',['source']))
ph=phase('source')
compare('fp32','source','sdk_pgs',ref)
for p in ['float','double']:
    z=raw(p)
    diff=0
    for i,length in enumerate(labels):
        keys=[k for k in sdk if k[0]==i]
        errors=[abs(v-w) for k in keys for v,w in zip(sdk[k],z[k])]
        bad=sum(x!=0 for x in errors)
        diff+=bad
        rows.append([p,length,17,len(keys)-17,len(errors),bad,max(errors)])
    summary['raw_differences'][p]=diff
    if diff:summary['unexpected'].append(p+'/sdk.rows')
    data=load(p,['v2_si','v2_pgs','v2_tgs','v2_phase'])
    data.update(load(p+'.legacy',['ext_pgs','ext_tgs','builtin_pgs','builtin_tgs','ext_erp1','builtin_erp1']))
    data.update(ref)
    for a,b in [('v2_si','builtin_pgs'),('v2_si','ext_pgs'),('v2_tgs','builtin_tgs'),('v2_tgs','ext_tgs'),
                ('v2_tgs','sdk_tgs'),('v2_pgs','sdk_pgs'),('v2_pgs','source'),('v2_phase','source'),('v2_phase','sdk_pgs')]:
        compare(p,a,b,data)
    for a in ['v2_si','builtin_pgs','ext_pgs']:
        for b in ['sdk_pgs','source']:compare(p,a,b,data,'default_si')
    for a in ['ext_erp1','builtin_erp1']:
        for b in ['sdk_pgs','source']:compare(p,a,b,data,'control')
    compare(p,'v2_tgs','source',data,'cross_solver')
    observed=phase(p)
    counts=[0]*6
    worst=[0.]*6
    for k,src in ph.items():
        for i,(refval,val) in enumerate(zip(src,observed[k])):
            # Phase-v2/tests/oracle.cpp. No per-case loosening.
            eps=2e-5*abs(refval)+1e-32 if i<2 else 2e-5 if i<4 else 0.
            err=abs(refval-val)
            counts[i]+=int(err>eps)
            worst[i]=max(worst[i],err)
            deltas.append([p,*k,phasefields[i],refval,val,err,eps,int(err<=eps)])
    summary['phase'][p]=dict(rows=len(ph),fields=len(ph)*6,outside=dict(zip(phasefields,counts)),maxima=dict(zip(phasefields,worst)))
    if any(counts):summary['unexpected'].append(p+'/phase')
    print('stages',p,summary['phase'][p])
summary['slices']=len(trajectories)-1
write('rows.csv',rows)
write('comparisons.csv',trajectories)
write('phase-deltas.csv',deltas)
(d/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('samples',summary['samples'],'slices',summary['slices'],'raw differences',summary['raw_differences'],'unexpected',summary['unexpected'])
if summary['unexpected']:raise SystemExit(1)
