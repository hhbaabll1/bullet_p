"""Verify the frozen physical contrasts, analytical controls and release evidence."""
from pathlib import Path
import re,csv,hashlib,io,json,math,sys,tarfile
if not __debug__:raise RuntimeError('requires assertions')
S=Path(__file__).resolve().parent
A=S.parent
R=Path(sys.argv[1]).resolve()
emit=sys.argv[2:]==['--emit']
assert emit or len(sys.argv)==2
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(path,name):
    hashes={line[68:]:line[:64] for line in (path/name).read_text().splitlines()}
    for f,h in hashes.items():
        p=path/f
        assert p.resolve().is_relative_to(path) and sha(p)==h,f
    return sha(path/name)
def save(name,data):
    if isinstance(data,list):
        f=io.StringIO()
        csv.writer(f,lineterminator='\n').writerows(data)
        out=f.getvalue()
    else:out=json.dumps(data,indent=2,sort_keys=True,ensure_ascii=False)+'\n'
    if emit:(R/name).write_bytes(out.encode())
    else:assert (R/name).read_bytes()==out.encode(),name
def rows(path):return list(csv.DictReader(path.read_text().splitlines()))
src=check(S,'SOURCE.sha256')
if not emit:check(R,'SHA256SUMS')
for log,need in [('before','ADAPTER RETAINED PASS --full'),('after','ADAPTER RETAINED PASS --quick'),
                 ('release','OVERLAY PASS'),('checked','OVERLAY PASS'),('prev','matched external paths PASS'),
                 ('four_release','FOUR PASS pairs=917 negatives=605')]:
    assert need in (R/(log+'.log')).read_text(),log
assert (R/'c11.log').read_text().count(' PASS')==2
assert (R/'old-four.log').read_text().count('FOUR PASS pairs=917 negatives=605')==2
assert '-fsanitize=address,undefined' in (R/'checked.log').read_text()
for folder in ('normal','checked','relocated'):
    log=(R/folder/'ctest.log').read_text()
    passed=re.findall(r'Test\s+#\d+: ([\w]+)\s*\.+\s+Passed\s',log)
    assert len(passed)==len(set(passed))==24 and '100% tests passed' in log and 'runtime error:' not in log,(folder,len(passed),log[:230])
    assert {p.stem for p in (R/folder).glob('*.csv')}==set(passed)
files={'loaded':48,'enabled':48,'gyro':576,'axes':20,'angular':104,'pairs':40,'response':48,
       'guards':92,'routing':160,'friction':67,'islands':19,'boundary':80}
summary={'source_manifest':src,'per_precision_records':files,'physical_check':'PASS',
         'ctest':{'release':24,'instrumented':24,'relocated':24}}
original={}
def match(f,path):
    if emit:assert path.read_bytes()==f.read_bytes(),f
    original[f.relative_to(R).as_posix()]=sha(f)
for f,num,h in [('frames',11184,'77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),
                ('events',215712,'d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    p=R/'four_release'/(f+'.csv')
    assert sha(p)==h and len(p.read_bytes().splitlines())==num+1
    summary[f]=num
summary.update(route_pairs=917,negative_routes=605)
contrasts=[['host','id','route','native','option','reference','old_delta','new_delta','angular_delta','tangent_delta','control']]
for precision in ['float','double']:
    d={}
    for key,num in files.items():
        p=R/'normal'/(key+'_'+precision+'.csv')
        d[key]=rows(p)
        assert len(d[key])==num
        for folder in ('checked','relocated'):assert p.read_bytes()==(R/folder/p.name).read_bytes(),p
        if key=='loaded':match(p,A/'results/d6-external-v2-step19-20261219-0319/boundary'/(precision+'.csv'))
        if key in ['boundary','routing','friction','islands']:
            match(p,A/'build/d6-fp64-step13-20261221-01/final'/('contact_'+p.name))
    def table(k):return {(r['id'],r['route'],r['native'],int(r['option'])):r for r in d[k]}
    before,after=table('loaded'),table('enabled')
    assert len(before)==len(after)==48 and set(before)==set(after)
    for key,r in after.items():
        i,route,n,opt=key
        assert r['status']=='0' and float(r['normal'])>1e-4 and abs(float(r['d6_x']))>1e-4
        if route=='3B':assert float(r['si_reaction'])>1e-4
        positive=i=='F06' and opt==3
        if not positive:assert float(r['tangent'])>1e-4
        if opt==0 or positive:assert before[key]==after[key]
        if not opt:continue
        ref=int(i=='F07' and opt!=1)
        def delta(m,keys='vx vy vz wx wy wz'):
            v=[abs(float(m[key][k])-float(m[i,route,n,ref][k])) for k in keys.split()]
            assert all(map(math.isfinite,v))
            return max(v)
        a,b,c,t=delta(before),delta(after),delta(after,'wx wy wz'),delta(after,'tangent')
        if positive:assert a>0 and b>0 and t>1e-4
        else:assert a==0 and b>1e-6
        contrasts.append([precision,i,route,n,opt,ref,a,b,c,t,int(positive)])
    rejected=[r for r in d['guards'] if int(r['case'])<17]
    assert len(rejected)==68 and all(int(r['status'])!=0 for r in rejected)
    for r in d['guards']:
        if r['case']=='17':assert int(r['reused'])==int(r['frame'] in ('1','3'))
    assert all(float(r['peak_roll'])<=float(r['peak_bound']) and float(r['peak_spin'])<=float(r['peak_bound']) for r in d['angular'])
    assert {r['policy'] for r in d['gyro']}==set('012345')
    assert all(int(r['gyro_bodies'])==int(r['mode']!='0') for r in d['gyro'])
    assert all(abs(float(r['spin'])-.25*float(r['sign'])*float(r['capped']))<6e-5 for r in d['pairs'])
    assert all(int(r['points'])==4 and float(r['capped'])>1 for r in d['pairs'] if r['kind']=='2')
    errors=dict(gyro=max(float(r['max_velocity_error']) for r in d['gyro']),
           axis=max(float(r['max_axis_error']) for r in d['axes']),
           patch_limit=max(abs(math.hypot(float(r['lambda0']),float(r['lambda1']))-.5*float(r['normal'])) for r in d['axes']),
           torque=max(float(r['angular_error']) for r in d['angular']),
           response=max(abs(float(r['impulse'])-float(r['expected'])) for r in d['response']))
    assert errors['gyro']==0 and errors['axis']<1e-5 and max(errors.values())<6e-5
    summary[precision]=errors
    summary[precision]['rejected']=len(rejected)
assert len(contrasts)==73 and sum(r[-1] for r in contrasts[1:])==8
summary.update(activated=64,positive_controls=8,old_byte_matches=original,
               min_effect=min(r[7] for r in contrasts[1:] if not r[-1]))
matrix=[['id','route','scope','status','evidence']]
for route in ('2','3B'):
    for code,scope,ev in [('F06','切向各向异性','axes, response'),('F07','各向异性滚动','angular, response'),
                          ('F08','陀螺增量','gyro')]:
        c=[r for r in contrasts[1:] if r[1]==code and r[2]==route and not r[-1]]
        assert len(c)==(8 if code=='F06' else 12)
        matrix.append([code,route,scope,'受测范围通过',f'contrasts {len(c)}/{len(c)}, '+ev])
    matrix.extend([['F04',route,'滚动、自旋、PATCH 半径扭转共存','受测范围通过','angular, pairs'],
                   ['F01',route,'跳过传入 PATCH 锚点，未覆盖完整 PGS 冷启合同','限定范围','guards'],
                   ['F09',route,'许可、几何、参数、错误传播，未外推任意拓扑或回滚','限定范围','guards, boundary']])
pkg=R/'D6S-Linux-x86_64.tar.gz'
with tarfile.open(pkg) as t:
    names=set(t.getnames())
    for n in ('sdk/tree/install/include/d6s/host.h','replay.sh','tests/scene.hpp','tests/gyro.cpp','SDK.sha256'):
        assert './'+n in names,n
    assert t.extractfile('./sdk/tree/install/include/d6s/host.h').read()==(S/'host.h').read_bytes()
summary['sdk_sha256']=sha(pkg)
save('summary.json',summary)
save('contrasts.csv',contrasts)
save('matrix.csv',matrix)
print('PASS D6S 64/64 contrasts + 8 controls, 24 x 3 tests, 917 route pairs, 605 rejections')
