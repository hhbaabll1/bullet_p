"""Verify step 18 experiment cells, archive integrity and reference traces without a live SDK."""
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
from itertools import product
import statistics,math
log('before.log','MATCH D6','MATCH bullet_p','PAIRED MATCH','ADAPTER RETAINED PASS --full')
log('after.log','ADAPTER RETAINED PASS --quick','bullet_p MATCH metadata','D6 MATCH metadata')
log('prev.log','PASS K01-K11')
log('release.log','HOST PASS')
log('san.log','HOST PASS','-fsanitize=address,undefined')
log('four18.log','FOUR PASS pairs=917 negatives=605')
assert digest(R/'four18/frames.csv')=='77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'
assert digest(R/'four18/events.csv')=='d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25'
log('relocated.log','100% tests passed out of 40','SDK PASS host=40 ABI=4,8 exact-replay=6')
def cells(rows,fields):
    return {tuple(r[x] for x in fields.split()) for r in rows}
old=table('scalar/final/old.csv',74)
before=[x for x in old if x['same_views']=='0']
assert len(before)==37 and all(x['rows']==x['motion']=='0' and x['status']!='0' for x in before)
timing={}
for prof in ['scalar','simd','checked']:
    def fn(x):return prof+'/'+x
    log(fn('old.log'),'100% tests passed out of 6')
    log(fn('final/normal.log'),'normal PASS')
    log(fn('final/fault.log'),'fault PASS')
    log(fn('paired.log'),'PAIRED PASS worlds=110 steps=680 plain_pairs=28 fields=94132')
    log(fn('rect.log'),'RECT PASS frames=1152')
    log(fn('basis.log'),'BASIS PASS shapes=462')
    log(fn('public.log'),*['PUBLIC '+a+' PASS' for a in ['normal','fault','position','velocity','capture']])
    log(fn('topology/test.log'),'PASS cases=60 workers=120 injections=120 matched_retries=180')
    log(fn('topology/diagnostic.log'),'DIAGNOSTIC PASS provider_missing=1 pairs=14')
    a=table(fn('final/normal.csv'),218)
    q={tuple(x[k] for k in ['case','variant','rollback']):x for x in a}
    for r in before:
        x=q[tuple(r[k] for k in ['case','variant','rollback'])]
        assert x['same_views']==x['rows']==x['motion']=='1' and x['status']==r['status']
    t=[x for x in a if x['case']=='threshold']
    assert len(t)==45
    for x in t:assert int(x['broken'])==int(int(x['variant'])%10>=3)==int(x['event'])
    fault=table(fn('final/fault.csv'),14)
    assert sum(x['case']=='post_tick_fault' and x['status']!='0' for x in fault)==6
    runs=table(fn('topology/test.csv'),180)
    assert cells(runs,'mode target stage rollback retry')==set(product(['unit','scaled','stored'],'12',
        ['setup_after','position_iteration','velocity_iteration','finish_before','finish_after'],'01','123'))
    assert all(r['explicit_cleanup_equal']=='1' and r['status']!='0' for r in runs)
    d=table(fn('topology/diagnostic.csv'),28)
    assert cells(d,'trial options read')==set(product('0123456','07','01'))
    assert all(float(x['ns_per_step'])>0 and x['same']=='1' for x in d)
    timing[prof]={f:[statistics.median(float(x['ns_per_step']) for x in d if x['options']==f and x['read']==v) for v in '01'] for f in '07'}
routes=['1','3A','2','3B']
for k in ['final-release','final-san']:
    log(k+'/ctest.log','100% tests passed out of 40')
    for p in ['float','double']:
        def host(case,n):
            f=case+'_'+p+'.csv'
            if case in ('atomic18','islands18','ccd18'):
                assert digest(R/k/f)==digest(R/'final-release'/f)
            return table(k+'/'+f,n)
        a=host('atomic18',104)
        ring=[x for x in a if x['case']=='ring']
        assert cells(ring,'route native cap fail_at')==set(product(routes,'01','0123','136'))
        assert all(x['matched']==x['cold']=='1' and x['callback_count']==x['rolled_back']==x['fail_at'] for x in ring)
        assert cells([x for x in a if x['case']=='rebuild'],'route native')==set(product(routes,'01'))
        g=host('islands18',96)
        assert cells(g,'route native target stage')==set(product(routes,'01','012',['prepared','position','velocity','writeback']))
        assert all(x['warm_mask']=='7' and x['retry_mask']=='0' and x['aborts']=='1' and x['status']!='0' for x in g)
        assert all(x['groups']=='3' for x in g if x['route']=='1')
        a=host('ccd18',96)
        assert collections.Counter(x['stage'] for x in a)==dict(abort=24,retry=24,throw_break=8,throw_report=8,throw_modify=8,retry_callback=24)
        assert cells([x for x in a if x['stage']=='abort'],'route native policy fail_at break_case')=={
            (r,n,policy,fail,br) for r,n,policy in product(['2','3B'],'01','12') for fail,br in [('1','1'),('1','0'),('3','0')]}
        for x in a:
            assert x['failed']=='0'
            if x['stage'].startswith('retry'):
                assert x['status']=='0' and 0<float(x['toi'])<1 and float(x['impulse'])>0 and x['edits']=='2'
            else:
                assert x['status']!='0' and x['edits']=='1' and x['broken']=='0'
                assert int(x['rolled_back'])==(1 if x['policy']=='1' else int(x['fail_at']))
                if x['stage']=='abort':assert x['busy']=='5' and x['events']==x['breaks']=='0'
        for name,n in [('feedback',64),('recovery',18),('rollback',24),('platform',8),('coupling',12)]:host(name,n)
pkg=R/'D6LR-Linux-x86_64.tar.gz'
with tarfile.open(pkg) as tf:
    members={m.name.removeprefix('./'):m for m in tf if m.isfile()}
    assert not any(s in n for n in members for s in ['test-only','group-only','seed-fault','cert-only'])
    for name in ['replay.sh','HANDOFF.md','USAGE.md','host.h','atomic18.cpp','islands18.cpp','ccd18.cpp','original18.cpp']:
        path={'host.h':'release/install/include/d6lr/','original18.cpp':'worker/'}.get(name,'tests/' if name.endswith('.cpp') else '')
        assert tf.extractfile(members[path+name]).read()==(S/name).read_bytes()
    signed=tf.extractfile(members['SDK.sha256']).read().decode().splitlines()
    assert len(signed)==len(members)-1
    for row in signed:assert hashlib.sha256(tf.extractfile(members[row[68:]]).read()).hexdigest()==row[:64]
features=[
 ('注册与释放','final/normal、缺提供者','atomic18、recovery'),
 ('行诊断与有效期','paired、topology/diagnostic','islands18、rollback'),
 ('反力与参考点','final/normal','feedback'),
 ('反馈候选提交','final/fault','atomic18、ccd18'),
 ('严格断裂阈值','final/normal','feedback、ccd18'),
 ('事件保留与修复','final/normal、final/fault','feedback、recovery、ccd18'),
 ('拓扑保护','topology/test、final/normal','atomic18、islands18'),
 ('预检和错误传播','final/old、final/normal','atomic18、guards'),
 ('失败组与重试','topology/test、position、velocity、capture','islands18'),
 ('有界整步撤销','final/fault、topology/test','atomic18、ccd18'),
 ('Gear 与 Rack 引用','','coupling'),
 ('外置归档和重建','','recovery、atomic18')]
matrix=[['id','feature','route','evidence','result','scope']]
for i,(title,o,b) in enumerate(features,1):
    for r in ['D6O']+routes:
        original=r=='D6O'
        evidence=o if original else b
        if i==11 and r=='1':evidence=''
        if i in (4,5,6,10) and r in ('1','3A'):evidence=evidence.replace('、ccd18','')
        scope='原版 FP32 工作进程' if original else '宿主 float / double'
        if i==2 and original:scope+='，计时开关为客户端读回'
        if i==7:scope+='，受支持的公开变更入口'
        if i==9 and not original:scope+='，三个独立分量，组数以实际调度为准'
        if i==10:scope+=('，CCD 实际命中中止' if r in ('2','3B') else '，CCD 不支持域拒绝')+'，不撤销外部副作用'
        if i==12 and evidence:scope+='，匹配模型、显式槽映射与冷恢复'
        matrix.append(['L%02d'%i,title,r,evidence,'受测范围通过' if evidence else '不适用',scope])
write('matrix.csv',matrix)
write('summary.json',dict(status='PASS',source_sha256=source,package_sha256=digest(pkg),applicable_cells=57,
    original_profiles=['scalar','simd','checked'],original_per_profile=dict(existing_ctest=6,admission_preserved=37,
    normal_records=218,fault_records=14,threshold_samples=45,group_cases=60,retries=180,paired_worlds=110,paired_steps=680),
    timing_median_ns_no_read_and_read=timing,host_tests={'release':40,'sanitizers':40,'relocated':40},
    per_precision=dict(island_failures=96,ccd_failures=48,ccd_retries=48,ring_failures=96,reverse_rebuilds=8),
    four_pairs=917,four_rejects=605,frame_count=11184,event_count=215712))
print('PASS L01-L12 57 applicable + 3 N/A. CCD 48, islands 96, rings 96, reorders 8 per precision. Four MATCH.')
