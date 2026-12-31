"""Offline evidence check for the D6OC original worker and existing host routes."""
import hashlib,csv,io,json,re,sys,tarfile,collections
from pathlib import Path
if not __debug__:raise RuntimeError('do not use -O')
S=Path(__file__).resolve().parent
R=Path(sys.argv[1]).resolve()
emit=sys.argv[2:]==['--emit']
assert emit or len(sys.argv)==2
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(directory,name):
    lines=(directory/name).read_text(encoding='utf-8').splitlines()
    assert lines and len(set(lines))==len(lines)
    for line in lines:
        f=directory/line[68:]
        assert f.resolve().is_relative_to(directory) and f.is_file() and digest(f)==line[:64],line
    return digest(directory/name)
source=verify(S,'SOURCE.sha256')
if not emit:verify(R,'SHA256SUMS')
def log(name,*parts):
    s=(R/name).read_text(encoding='utf-8')
    for part in parts:assert part in s,(name,part)
    assert 'runtime error:' not in s and 'ERROR: AddressSanitizer' not in s
    return s
def table(name,n):
    data=list(csv.DictReader((R/name).read_text(encoding='utf-8-sig').splitlines()))
    assert len(data)==n,(name,len(data))
    return data
def write(name,data):
    if isinstance(data,list):
        buf=io.StringIO()
        csv.writer(buf,lineterminator='\n').writerows(data)
        text=buf.getvalue()
    else:text=json.dumps(data,indent=2,sort_keys=True,ensure_ascii=False)+'\n'
    if emit:(R/name).write_bytes(text.encode())
    else:assert (R/name).read_bytes()==text.encode(),name
log('before.log','MATCH D6','MATCH bullet_p','PAIRED MATCH','ADAPTER RETAINED PASS --full')
log('after.log','ADAPTER RETAINED PASS --quick')
log('prev.log','64/64')
counts={'normal':149,'paired':680,'basis':1378,'rect':1728,'position':4,'velocity':4,'fault':4,'capture':3}
d={}
for p in ['scalar17','simd','checked']:
    old=log(p+'/old.log','100% tests passed')
    assert len(re.findall(r'Test\s+#\d+: .*Passed',old))==6
    log(p+'/paired.log','worlds=110 steps=680 plain_pairs=28','fields=94132','negative=78','distinct_phase_totals=12')
    log(p+'/basis.log','shapes=462','flags=17 accepted=1319 rejected=59')
    log(p+'/rect.log','actual_d6_rectangular_shader_cases,0','PREFLIGHT PASS shapes=462',
        'RECT PASS frames=1152 mismatches=192 policy=96 converted=1056 direct=192')
    buf=log(p+'/public.log',*['PUBLIC '+x+' PASS' for x in ('normal','fault','capture','position','velocity')])
    assert buf.count('invalid or infeasible seed')==2
    if p!='checked':
        log(p+'/native55.log','D6O_DIRECT PASS')
        log(p+'/param14.log','D6U ORIGINAL PASS checks=8926')
        log(p+'/nearoriginal.log','NEAR_D6O PASS cases=896','exact_fields=127232')
        log(p+'/loads.log','PASS checks=16682 submissions=176')
    for key,n in counts.items():
        f=key+'.csv'
        d[key]=table(p+'/'+f,n)
        assert digest(R/p/f)==digest(R/'scalar17'/f),(p,f)
before={r['case']:r for r in table('scalar17/before.csv',6)}
normal={r['case']:r for r in d['normal']}
for k in ('zero_step','half_step','enable_again'):
    assert before[k]['rows']=='0' and before[k]['snapshot']=='1'
    assert all(normal[k][field]=='1' for field in ('rows','motion','cache','snapshot'))
    assert normal[k]['serial']==before[k]['serial']
    if k!='enable_again':assert before[k]['motion']=='0'
for label in ['discard','sleep','disable','broken','discard_broken']:
    r=normal[label];assert r['cache']==r['rows']==r['snapshot']=='0'
for label in ['repair','new_endpoint_same_id','wake','discard_cold','independent_discard','axis_removed','bound_changed','explicit_setter']:
    assert normal[label]['admit']=='14' and normal[label]['pos_mask']=='0'
assert normal['arm_changed']['admit']=='10' and normal['arm_reused']['admit']=='0'
for key in ('position','velocity','fault','capture'):
    prev,bad,next_,ready=([None]+d[key] if key=='capture' else d[key])
    if key=='capture':assert bad['capture']=='1' and bad['snapshot']=='0' and bad['cache']=='1'
    else:assert bad['status']=='5' and bad['cache']==bad['snapshot']==bad['rows']==bad['motion']=='0'
    assert next_['admit']=='14' and next_['pos_mask']=='0'
    assert ready['admit']=='0' and ready['pos_mask']=='3' and ready['pos_nonzero']=='1'
admit={int(r['reason']) for r in d['basis']}|{int(r['admit']) for r in d['normal'] if r['cache']=='1'}
assert admit==set(range(20))
assert sum(r['reason']=='0' for r in d['basis'])==1319
assert collections.Counter(r['fixture'] for r in d['paired'])=={'lock':72,'moving':96,'moving_mixed':72,'offset_hard':96,'policy':80,'scaled':48,'slerp':72,'sort_zero':72,'teleport':72}
assert sum(r['admission']=='0' for r in d['paired'])==332
for r in d['paired']:
    assert int(r['source'])==int(r['active'])
    if r['admission']!='0':assert r['position_mask']==r['velocity_mask']=='0'
    if r['restart']=='0':assert r['velocity_mask']=='0'
rect=d['rect']
assert len({(r['strict'],r['variant'],r['frame'],r['joint']) for r in rect})==1728
assert sum(int(r['converted']) for r in rect)==1056 and sum(int(r['direct']) for r in rect)==192
assert collections.Counter(int(r['admission']) for r in rect)=={14:192,19:192,7:96,0:1248}
for r in rect:
    assert r['omitted']=='2' and r['capture']=='0' and 1<=float(r['condition'])<=256
    if r['admission']!='0':assert r['pos_mask']==r['vel_mask']=='0'
assert sum(int(r['physical_checks']) for r in rect)==84672
for p,m in [('float',1),('double',3)]:
    log('host/fp7routes_'+p+'.log','ROUTES PASS','worlds='+str(m*160))
    log('host/fp7phase_'+p+'.log','PHASE PASS','frames='+str(m*13))
    t=table('host/fp7routes_'+p+'.csv',m*512)
    assert {int(x['route']) for x in t}=={1,2,3,4}
    table('host/fp7phase_'+p+'.csv',m*13)
    for r in table('host/host17_'+p+'.csv',m*112):
        frame=int(r['frame'])
        assert r['admission']==('14' if not frame else '7' if frame==12 else '0')
        assert int(r['position_mask'])==int(r['apply']=='1' and r['admission']=='0')
        assert r['velocity_mask']=='0'
        if frame==2:assert r['anchor']=='0' and r['cold']=='1'
log('four.log','FOUR PASS pairs=917 negatives=605')
assert digest(R/'four/frames.csv')=='77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'
assert digest(R/'four/events.csv')=='d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25'
log('relocated.log','scalar17 MATCH','simd MATCH')
pkg=R/'D6OC-Linux-x86_64.tar.gz'
with tarfile.open(pkg) as t:
    names=t.getnames()
    for p in ['scalar17','simd']:
        assert t.extractfile('./'+p+'/include/d6oc/cache.h').read()==(S/'cache.h').read_bytes()
        assert './'+p+'/lib/d6-original-fp32' in names
    assert not any('cert-only' in x or 'seed-fault' in x or 'test-only' in x for x in names)
cases=[
('冲量快照','normal, fault, capture','开关、首步、零步、失败与断裂'),
('源冲量回映射','paired, rect','真实双阶段与受控矩形的源行回映'),
('只观察缓存','paired','28 组无注入轨迹比较'),
('热启动准入','normal, paired, basis','首步、步长、策略、轴、界、身份和重绑'),
('缩放响应热启动','paired, normal','缩放许可、拒绝与质量变化'),
('混合行缓存','paired, basis','混合实景与受控语义 ID 失配'),
('准备行缓存','rect, normal, basis','实际增删行与受控准备行重排、变维、限幅及注入'),
('变基与数值准入','rect, basis','受控满秩、秩亏、条件数 256、像空间与恢复'),
('运动关节复用','paired, normal','连续运动、改变力臂和外部传送'),
('运动混合基底复用','paired, basis','真实许可开关与受控不可表示历史'),
('历史提交与失效','position, velocity, fault, capture, normal','双阶段拒绝、捕获失败、提交前失败、休眠与冷恢复')]
out=[['id','feature','original_worker_evidence','scope','original_worker','host_routes']]
for i,(name,files,scope) in enumerate(cases,1):
    out.append(['K%02d'%i,name,files,scope,'受测范围通过','一、二、三 A、三 B 原有基线及种子回归通过'])
write('matrix.csv',out)
write('summary.json',dict(status='PASS',input_manifest=source,sdk_sha256=digest(pkg),profiles=['scalar17','simd','checked'],
      paired_worlds=110,paired_frames=680,paired_fields=94132,observe_pairs=28,status_codes=sorted(admit),
      policy_shapes=462,policy_accept=1319,policy_reject=59,rectangular_shader_observed=0,
      controlled_frames=1152,controlled_joint_frames=1728,converted=1056,direct=192,
      layout_reject=192,rect_policy_reject=96,host_worlds=640,host_phase_records=52,contact_frames=448,
      route_pairs=917,route_rejections=605,frames=11184,events=215712))
print('PASS K01-K11. D6O 110 pairs / 680 steps, 20 statuses, controlled compaction 1152 frames. Host 4 routes MATCH.')
