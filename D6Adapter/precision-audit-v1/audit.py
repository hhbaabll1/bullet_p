"""Offline analysis with the original failure gates. Does not launch simulations."""
import csv,hashlib,math,sys,json,collections,struct
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
R=Path(sys.argv[1]).resolve()
O=Path(sys.argv[2]).resolve()
O.mkdir()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):
    with (R/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def table(p,rows):
    with (O/p).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def j(p):return json.loads((R/p).read_text(encoding='utf8'))
def fp(x):return struct.unpack('f',struct.pack('f',x))[0]
if (R/'SHA256SUMS').exists():
    for line in (R/'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        h,n=line.split('  ',1);path=(R/n).resolve()
        assert path.is_relative_to(R) and sha(path)==h,n
for p in ('pinned','freeze1','analytic','tr1','stage1','large1','early1','micro3'):
    assert int((R/(p+'.rc')).read_text())==0,p
for k in ['before','after']:
    txt=(R/(k+'.log')).read_text()
    assert all(a in txt for a in ['MATCH D6','MATCH bullet_p','D6 v2 Step 1 MATCH','Source and syntax OK']),k
assert (R/'before.git').read_bytes()==(R/'after.git').read_bytes()
assert int((R/'after.rc').read_text())==0
assert 'AFTER SOURCE AND BINARY HASHES OK' in (R/'after.log').read_text()
def original(name):
    return [r for r in read(name) if r.get('precision','double')=='double']
assert j('freeze/summary-freeze.json')==dict(files=16,small_outside=53,matrix=96,large_outside=40,routes=32,frames=57840,sha_matches=294,strict=False)
assert int((R/'freeze/numeric.rc').read_text())==1 and j('freeze/summary.json')['unexpected']==['double/phase']
assert len(read('freeze/routes.csv'))==32
bad=original('freeze/outside53.csv')
assert len(bad)==53
assert collections.Counter((x['case'],x['field']) for x in bad)=={('lock_x_pair','velocity_rhs'):4,('lock_x_pair','position_rhs'):3,('limit_pair','velocity_rhs'):23,('limit_pair','position_rhs'):23}
for p in ['source','float','double']:
    for suffix,old in [('state.csv','csv'),('phase.csv','phase.csv')]:
        assert sha(R/'trace'/(p+'.'+suffix))==sha(R/'freeze'/(p+'.'+old))
cases=('lock_x_pair','limit_pair')
diffs=[]
for name,N in [('inputs',384),('raw',448),('ops',2240)]:
    a,b,c=[read('trace/'+p+'.'+name+'.csv') for p in ['source','float','double']]
    assert len(a)==len(b)==len(c)==N
    totals=collections.Counter()
    first=set()
    for l,r,q in zip(a,b,c):
        for k in l:
            if k in ('case','kernel','frame','sweep','seq','row'):
                assert l[k]==r[k]==q[k]
                if k=='kernel':assert l[k]=='scalar_reference'
                continue
            assert float(l[k])==float(r[k]),(k,l,r)
            if float(l[k])==float(q[k]):continue
            if l['case'] not in first:
                diffs.append(dict(scene=l['case'],part=name,frame=l['frame'],sweep=l.get('sweep',''),row=l.get('row',''),field=k,reference=l[k],double=q[k],applied32=l.get('applied',''),applied64=q.get('applied','')))
                first.add(l['case'])
    if name=='ops':src,fl,db=a,b,c
table('first-any.csv',diffs)
# Reconcile every measured sweep with raw phase output by row. No inference from the API alone.
for p,ops in zip(['source','float','double'],[src,fl,db]):
    phases={(x[0],x[1],x[2]):list(map(float,x[3:])) for x in csv.reader((R/'trace'/(p+'.phase.csv')).open())}
    assert len(phases)==448
    for x in ops:
        k=(x['case'],x['frame'],x['row']);it=int(x['sweep'])
        assert 1<=it<=5
        a=phases[k]
        assert float(x['rhs'])==a[int(it==5)] and [float(x['lower']),float(x['upper'])]==a[4:]
        if it>=4:assert float(x['stored'])==a[it-2],(k,it)
lookup={'dot_a':'dotA','dot_b':'dotB','rhs_cfm':'begin','project_a':'mulA','subtract_a':'subA','project_b':'mulB','subtract_b':'raw','candidate':'candidate','stored_delta':'storedDelta','accumulate_a':'newA','accumulate_b':'newB'}
pred={(r['scene'],r['model'],r['phase'],r['operation']):float(r['decimal']) for r in read('analytic/operations.csv') if r['masses']=='base'}
first=[];matched=[]
for c,frame,field in zip(cases,['1','9'],['subA','mulA']):
    at=[]
    for x,y in zip(src,db):
        if x['case']!=c or x['frame']!=frame or x['row']!='0':continue
        it=int(x['sweep'])
        s='P'+str(it) if it<=4 else 'V1'
        for k in list(x)[6:]:
            if float(x[k])!=float(y[k]):at.append((it,k,x[k],y[k]))
        for eng,row,model in [('source',x,'F32'),('double',y,'mixed')]:
            for opname,k in lookup.items():
                target=pred[c,model,s,opname]
                assert float(row[k])==target,(c,s,eng,opname,row[k],target)
                matched.append(dict(scene=c,frame=frame,stage=s,engine=eng,operation=opname,kernel=row[k],predicted=target))
    assert at[0][:2]==(2,field)
    first.append(dict(scene=c,frame=frame,phase='P2',row=0,operation=field,source=at[0][2],double=at[0][3],first_rhs_outside=min(int(x['frame']) for x in bad if x['case']==c)))
table('first-active.csv',first);table('model-vs-kernel.csv',matched)
ctl=read('microfinal/values.csv')
assert len(ctl)==256 and all(int(x['matches']) for x in ctl)
assert sum(1-int(x['report_matches']) for x in ctl)==4
assert j('analytic/summary.json')['equal_fields']==48
s=read('stage/interventions.csv');assert len(s)==44
for c in cases:
    for r in [x for x in s if x['scene']==c]:
        cnt=int(r['position_rhs'])+int(r['velocity_rhs'])
        if r['mask']=='0':assert cnt==(7 if c==cases[0] else 46)
        if r['mask']=='63':assert cnt==(0 if c==cases[0] else 44)
        if r['mask']=='127':assert cnt==0 and int(r['nonidentical'])==0 and float(r['state_dx'])==float(r['state_dv'])==0 and r['sync']=='0'
g=read('early/comparison.csv')
grid=[r for r in g if r['grid']=='1']
assert len(grid)==576
fresh=read('freeze/replay.csv')
for e,tag in [('float','new_float'),('double','new_double')]:
    orig={x['case']:x for x in fresh if x['engine']==tag}
    for r in grid:
        if r['engine']==e:assert r['sha']==orig[r['case']]['sha'] and int(r['first_off'])==int(orig[r['case']]['first_off'])
for r in g:
    assert int(r['physical'])==int(not int(r['first_off']))
    assert int(r['physical'])==int(all(float(r[k])<=tol for k,tol in [('dx',1e-5),('dangle',1e-5),('dv',1e-4),('domega',1e-4),('dimpulse',2e-5)]))
    if r['engine']=='add':assert r['seeds_equal']==r['physical']=='1' and not int(r['pose_rejects'])
early=j('early/summary.json')
totals=[]
for eng in ['float','double','delta','late','add','both']:
    t=early['grid'][eng];m=[r for r in grid if r['engine']==eng]
    assert t['outside']==sum(int(r['physical'])==0 for r in m)
    assert t['seed_drift']==sum(int(r['seeds_equal'])==0 for r in m)
    assert t['external_pose_rejected']==sum(int(r['pose_rejects']) for r in m)
    totals.append(dict(engine=eng,**t))
assert [q['outside'] for q in totals]==[0,40,40,12,0,0]
assert [q['seed_drift'] for q in totals]==[0,0,0,72,0,0]
table('grid.csv',totals)
recs={}
for q in g:
    if q['grid']=='0' and q['pressure']=='0':continue
    key=q['case'] if q['grid']=='1' else 'extra'+q['joints']
    z=recs.setdefault(key,{k:q[k] for k in ['case','topology','joints','scaled','preprocessing','mode']})
    for k in ['dx','first_off','seeds_equal']:z[q['engine']+'_'+k]=q[k]
table('all-cases.csv',list(recs.values()))
assert len(recs)==98
a=read('early/integration.csv')
for row in a:
    x=float(row['x']);vel=float(row['used']);z=x+vel/128
    assert float(row['unrounded_sum'])==z
    if row['engine']=='float':z=fp(z)
    assert float(row['integrated'])==z
    if row['engine'] in ('add','both'):z=fp(z)
    assert float(row['committed'])==z
assert len(read('large/trials.csv'))==266 and j('large/summary.json')['zero_checks']==330
assert len(read('large/shift_summary.csv'))==24
out=dict(scope='frozen FP64 differences, instrumentation and diagnostic interventions',investigation_passed=True,
 original_strict_passed=False,production_changed=False,small_rhs_outside=53,matrix_outside=40,pressure_256_outside=True,
 kernels=3,ops_per_kernel=len(src),exact_model_checks=len(matched),first_active=first,controls=len(ctl),timeline_checks=len(a),
 early_rounding=early['grid']['add'],late_rounding=early['grid']['late'],free=early['grid']['double'])
(O/'summary.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n',encoding='utf8',newline='\n')
if (R/'audit').is_dir() and O.resolve()!=(R/'audit').resolve():
    for f in O.iterdir():assert sha(f)==sha(R/'audit'/f.name),f.name
print(json.dumps(out,ensure_ascii=False))
