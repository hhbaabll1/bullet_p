#!/usr/bin/env python3
"""Step 22 evidence gate. Verify existing ratings by default. --strict keeps unresolved items red."""
from pathlib import Path
import sys,csv,io,json,hashlib,math,argparse
from collections import Counter,defaultdict
if not __debug__: raise RuntimeError("do not disable assertions")
cli=argparse.ArgumentParser()
cli.add_argument('results',type=Path)
cli.add_argument('--emit',action='store_true')
cli.add_argument('--strict',action='store_true')
opt=cli.parse_args()
root=opt.results.resolve()
def raw(path):
    return (root/path).read_bytes()
def sha(p):return hashlib.sha256(raw(p)).hexdigest()
def txt(path):
    return raw(path).decode("utf-8-sig")
def data(path,n=None):
    with (root/path).open(encoding="utf-8-sig",newline="") as f:
        r=list(csv.DictReader(f))
    assert r and (n is None or len(r)==n),(path,n,len(r))
    return r
def js(p):return json.loads(txt(p))
def expect(p,*markers):
    text=txt(p)
    for m in markers:assert m in text,(p,m)
def file(p):
    f=root/p
    assert f.is_file() and f.stat().st_size and f.resolve().is_relative_to(root),p
    return p
out=root/'review'
if opt.emit:out.mkdir(exist_ok=True)
def save(name,obj):
    p=out/name
    if opt.emit and not p.exists():
        with p.open("xb") as f:f.write(obj)
    assert p.read_bytes()==obj,'stale or modified '+name
def write(name,rows):
    b=io.StringIO(newline='')
    csv.writer(b,lineterminator='\n').writerows(rows)
    save(name,b.getvalue().encode('utf-8-sig'))
def keyed(p,*fields):
    d=data(p)
    a={tuple(r[x] for x in fields):r for r in d}
    assert len(a)==len(d)
    return a
if (root/'SHA256SUMS').is_file():
    checked=set()
    for line in txt('SHA256SUMS').splitlines():
        assert line[64:68]=='  ./'
        p=line[68:]
        assert (root/p).resolve().is_relative_to(root) and p not in checked and sha(p)==line[:64],p
        checked.add(p)
    assert checked=={p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}-{'SHA256SUMS'}
for f,digest in {
 'frozen/acceptance.csv':'cdcd89872f1bdecd67a312d882241b347f86328669c886702e41419a5cfe70bd',
 'frozen/integration.csv':'8b7f4eac80d111c9e250ca8ec0a311bc829693cde6dd007f0252e32a9dee609c',
 'frozen/additional.csv':'f5d412946c7a3e4ee2371e58651a9bd448a9886c03ea0cb13b3cf567df67ebb6',
 'four/frames.csv':'77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77',
 'four/events.csv':'d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25',
}.items():assert sha(f)==digest,f
if (root/'closing.log').is_file():
    expect('closing.log','D6 MATCH','bullet_p MATCH','ADAPTER RETAINED PASS --quick 297975 entries')
assert len(txt('relink/commands.log').splitlines())==174
expect('retests/cache.log','FP7 ROUTES PASS width=8','FP7 PHASE PASS host=8')
expect('verified/16.log','64/64 contrasts','8 controls')
expect('verified/17.log','680 steps','1152 frames')
expect('verified/18.log','57 applicable','CCD 48')
for p in ('before.log','after.log'):
    expect(p,'D6 MATCH','bullet_p MATCH','ADAPTER RETAINED PASS --quick 297975 entries')
a=[s.split('\t') for s in txt('verified/checks.tsv').splitlines() if s]
assert [r[0] for r in a]==list(map(str,range(13,22)))+['21pgs']
assert [r[3] for r in a]==[r[4] for r in a]==list('3330000200')
for n in ('14','15','16','17','18','19','20','21','21pgs'):
    file('verified/'+n+'.csv')
expect('verified/14.log','29/4103')
expect('verified/19.log','107/108','108/108')
expect('verified/20.log','187/191','188/191','Stand fails')
expect('verified/21pgs.log','PGS_RESIDUAL_CLEARED')
expect('retests/archives.log','REPLAY scalar MATCH','REPLAY simd MATCH','81 / 81','117 CSV')
expect('retests/four.log','917 negatives=605')
expect('relink/ctest.log','100% tests passed out of 184')
for n in ['params','release','san']:
    expect('retests/'+n+'.log','100% tests passed out of '+('9' if n=='params' else '40'))
a=list((root/'release').glob('*.csv'))
assert len(a)==40
for p in a:assert p.read_bytes()==raw('san/'+p.name),p
for p in ['float','double']:
    for f in ['fp7phase','fp7routes','host17']:file('retests/'+f+'_'+p+'.csv')
for name in ['d6','linux_all']:
    expect('cross2/'+name+'.log','rollback_guard_cases,20','rollback_success_frames,56','rollback_clone_retry_cases,42')
def orig(m):return 'worker22/orig/'+m+'/'
def edge(s):return 'cross2/edge/'+s
cov={}
for m in ('scalar','simd'):
    o=orig(m)
    q=js(o+'summary.json')
    assert [q[k] for k in ('samples','completed','live_exact','phase_both','phase_rows','max_rows','setters')]==[5124,5037,5037,5037,34806,20,381]
    cv={v['id']:v for v in data(o+'coverage.csv',42)}
    if cov:assert cv==cov
    cov=cv
    cases=data(o+'cases.csv',5124)
    ok=[t for t in cases if t['step']=='0']
    assert len(ok)==5037 and all(t['live']=='1' and t['expected_hash']==t['actual_hash'] for t in ok)
    assert sum(t['step']=='5' for t in cases)==71
    assert all([r[k] for k in ('old_rc','hard','soft','hard_live','soft_live')]==['5','2','0','1','1'] for r in data(o+'zero_width.csv',9))
    expect(orig('extra/'+m)+'run.log','P05 real=8 policy=40','C23 unsaturated=96','C24 grouped=16 individual=48','C05 cover=40 restored=8','D6O EXTRA PASS')
    for name,num in [('errors',40),('mixed',36),('maps',26),('rollback',6),('masks',96)]:
        rr=data(edge(name+'_'+m+'.csv'),num)
        if name in ['errors','mixed']:
            k='message_match' if name=='errors' else 'healthy_retry'
            assert all(r[k]=='1' and r['worker_rc']=='5' for r in rr)
        if name=='rollback':
            assert all(r['rollback']==r['same'] and int(r['rc'])==5*int(r['rollback']) for r in rr)
        if name=='masks':
            assert len({tuple(list(r.values())[:6]) for r in rr})==96
            assert sum(r['pos_mask']=='3' and r['load']=='0' and r['pos_nonzero']=='0' for r in rr)==8
            assert sum(r['vel_mask']=='3' and r['load']=='0' and r['vel_nonzero']=='0' for r in rr)==4
    for name in ['views','masks','rollback']:
        assert raw('ipc2/'+m+'/off-'+name+'.csv')==raw('ipc2/'+m+'/on-'+name+'.csv')==raw(edge(name+'_'+m+'.csv'))
    ipc=js('ipc2/'+m+'/summary.json')
    assert ipc['bridge_units']==33 and ipc['steps']>=5037 and len(ipc['stages'])==21 and ipc['stages']['rows']>0
    assert ipc['steps']==6042 and min(ipc['stages'].values())>0
    assert raw('ipc2/'+m+'/off-paired.csv')==raw('ipc2/'+m+'/on-paired.csv')
    data('ipc2/'+m+'/on-paired.csv',680)
    assert len(ipc['signature'])==8
    for f,h in ipc['signature'].items():
        assert sha((o if f in ('domain.csv','rows.csv','cases.csv','zero_width.csv') else orig('extra/'+m))+f)==h
for m in ('scalar','simd','float','double'):
    data(edge('loads_rows_'+m+'.csv'),576)
    data(edge('loads_state_'+m+'.csv'),384)
loads=data(edge('loads_summary.csv'),24)
assert max(float(a['max_independent']) for a in loads)<1e-6
assert max(float(a['max_vs_scalar']) for a in loads)<1e-6
assert all(int(a['nonexact_vs_scalar'])==0 for a in loads if a['group'] in ('coefficients','rhs','impulses'))
for p in ['float','double']:
    contact=data(edge('contact_'+p+'.csv'),64)
    assert all(int(r['status'])=={'permission':12,'posttick':15}[r['fault']] and int(r['rolled_back'])>0 for r in contact)
    trials=data('domain/'+p+'.csv',2528)
    def canon(i):
        return [tuple(v for k,v in t.items() if k not in ['repeat','ns']) for t in trials if t['repeat']==str(i)]
    assert canon(0)==canon(1)
    for t in trials:
        assert all(math.isfinite(float(v)) for v in t.values())
        f,i,s,rt=map(int,(t['family'],t['index'],t['scale'],t['route']))
        code=0
        if f==3 and i<3:code=[5,12,12][i]
        if f==4 and (i%5<3 or i==3 and s%2):code=5
        assert int(t['rc'])==code,(p,t)
        if not code:
            assert int(t['ready'])==1 and int(t['interleaved'])==(6 if rt>=3 else 0)
            if f==0 and rt in (2,4):
                z=(1 if i>=3 else -1)*(.78125 if i%3==2 else 0)
                assert abs(float(t['vx'])-z)<2e-5,t
    for rt in '1234':
        r=[t for t in trials if t['route']==rt and t['row']=='0' and int(t['frame'])<1 and t['repeat']=='0']
        drives={(int(t['index']),int(t['scale'])):t for t in r if t['family']=='1'}
        assert len(drives)==16
        for i in [0,2]:
            for s in range(4):
                pair=[drives[a,s] for a in [i,i+1]]
                response=float(pair[0]['response'])
                assert abs(response-float(pair[1]['response']))<1e-6
                if response==1:assert abs(float(pair[0]['impulse'])-float(pair[1]['impulse']))<1e-6
                if response<.5:assert abs(float(pair[1]['impulse']))>abs(float(pair[0]['impulse']))*1.5
        assert Counter(int(t['rc']) for t in r)=={0:110,5:30,12:8}

stats={}
base=data('budget/baseline.csv',24)
assert all(r['baseline_match']==r['repeat_match']=='yes' for r in base)
assert sum(int(r['strict']) for r in base)==16 and all(r['strict']=='0' for r in base if r['route']=='3A')
scan=data('budget/scan.csv',208)
assert all(r['repeat_match']=='yes' for r in scan)
for row in base+scan:
    strict=int(float(row['peak_x'])<=1.e-4 and float(row['gap'])<=1.e-4 and float(row['peak_v'])<=5.e-3)
    assert strict==int(row['strict'])
    if row['route']=='3A':
        assert min(abs(float(row[k])) for k in ['point_impulse','fixed_impulse','d6_impulse'])>0
for limit,required in [((24,8,1),8),((8,4,2),8),((16,4,1),6)]:
    a=[t for t in scan if tuple(int(t[k]) for k in ['positions','velocities','subdivisions'])==limit]
    assert len(a)==8 and sum(int(r['strict']) for r in a)==required
cells=data('loaded/budget/mixed.csv',768)
assert len({(r['precision'],r['route'],r['case']) for r in cells})==768
assert Counter(t['status'] for t in cells)=={'mixed_pass':672,'unsupported_verified':96}
for r in cells:
    if r['status']=='mixed_pass':
        assert r['frames']=='40' and int(r['d6_loaded'])>0
        if r['route']!='2':assert int(r['p2p_loaded'])>0
        if r['route']!='1':assert int(r['fixed_loaded'])>0
    else:assert r['route'] in ('2','3B') and r['mode']=='restart'
pf=js('profile/summary.json')
assert pf['matching_signatures']==120 and pf['expired_batch_checks']==1600
for p,n in [('events',7600),('rows',2560),('cache',2560),('timings',4800),('signatures',120)]:
    data('profile/'+p+'.csv',n)
sig=defaultdict(set)
for r in data('profile/signatures.csv'):
    sig[r['precision'],r['route']].add(r['checksum'])
assert len(sig)==8 and all(len(v)==1 for v in sig.values())
extra=[['复核项','样本单位','达标或未超界','未达标或超界','证据','判据及限制']]
def detail(n,unit,a,b,path,note):
    extra.append([n,unit,a,b,file(path),note])
for policy,pair in {'numeric':(26,27),'mixed64':(26,27),'native':(27,23),'host64':(27,23),'source32':(0,0)}.items():
    path='precision3/'+policy+'/summary.json'
    j=js(path)
    assert j['samples']==15360 and not any(j['raw_differences'].values())
    q=j['phase']['double']['outside']
    assert (q['position_rhs'],q['velocity_rhs'])==pair and sum(q.values())==sum(pair)
    for phase,b in zip(['位置','速度'],pair):
        detail(policy+' '+phase+' RHS','阶段行',448-b,b,path,'累计冲量及上下界均无超差。numeric 为默认对照')
for optn in ('default','relative64','grid32'):
    for p in (['source32'] if optn=='default' else [])+['mixed64','host64']:
        path='precision3/'+optn+'/'+p+'-grid/trials.csv'
        trials=[r for r in data(path,98) if r['grid']=='1']
        b=sum(int(t['physical']) for t in trials)
        assert len(trials)==96 and b==(96 if p=='source32' or optn=='grid32' else 56),(path,b)
        detail(optn+' '+p,'固定预算工况',b,96-b,path,'位置阈值 1e−5 m。另有 2 个压力样本不并入 96 格')
trans='analysis/translation_cases.csv'
cases=data(trans,552)
for flag,ok,total in [('0',240,336),('1',0,216)]:
    c=[r for r in cases if r['tgs_float']==flag]
    assert len(c)==total and sum(int(r['outside_frames'])==0 for r in c)==ok
    detail('平移 tgs_float='+flag,'平移对',ok,total-ok,trans,'按原逐帧四项误差阈值')
def inside(r):
    return all(abs(float(r[k]))<=t for k,t in zip(['dx','dv','di','dfdt'],[1e-5,1e-4,1e-5,1e-5]))
for path,n in [('analysis/registration_order.csv',4968),('controls/orders.csv',576)]:
    g=defaultdict(list)
    for r in data(path,n):
        g[r['route'],r.get('position','all')].append(inside(r))
    for (rt,pos),arr in sorted(g.items()):
        detail('反序 '+('3A' if rt=='3' else rt)+' 位置轮数 '+pos,'帧',sum(arr),len(arr)-sum(arr),path,'独立敏感性统计。dx、di、dfdt 用 1e−5，dv 用 1e−4')
for n,passed in [('4+2 原预算',0),('16+4 原步长',6),('24+8 原步长',8),('8+4 两个半步',8)]:
    detail('三 A '+n,'配置',passed,8-passed,'budget/baseline.csv' if not passed else 'budget/scan.csv','不同预算不得互相代替')
for rt in ['1','2','3A','3B']:
    passed=sum(r['status']=='mixed_pass' for r in cells if r['route']==rt)
    detail('带载 '+rt,'实际求解格',passed,192-passed,'loaded/budget/mixed.csv','右列只表示按合同拒绝 PGS 重启，拒绝不计为真实求解')
write('diagnostics.csv',extra)

life=keyed('verified/18.csv','id','route')
cache=keyed('verified/17.csv','id')
contact=keyed('verified/16.csv','id','route')
motion=keyed('verified/15.csv','编号')
yes='受测通过'
part='部分'
diff='有差异'
wait='待验'
aliases={'原版外部入口':'D6O','一':'1','二':'2','三 A':'3A','三 B':'3B'}
b='verified/'
edgep=edge('contact_double.csv')
ot=orig('scalar')
four='analysis/routes.csv'
rel='relink/ctest.log'
basep='budget/baseline.csv'
grid='precision3/default/host64-grid/trials.csv'
rhs='precision3/mixed64/summary.json'
loaded='loaded/budget/mixed.csv'
dom=['domain/float.csv','domain/double.csv']
def rate(k,t):
    origpath=t=='D6O'
    tgs=t in ('2','3B')
    if k in cov and origpath:
        x=cov[k]
        note=f"每种内核样本 {x['tests']}，预览 {x['preview']}，双阶段完成 {x['two_phase']}，实取行一致 {x['live']}，准备行 {x['prepared_rows']}。"
        paths=[ot+'coverage.csv',orig('simd')+'coverage.csv',ot+'cases.csv',ot+'rows.csv']
        if k=='C02':
            return diff,'每内核 381 次更新，253 次拒绝，128 次接受。受保护接口通过。原版未加保护的 Release SDK 仍有 29/4103 断言失败。',[ot+'domain.csv',b+'14.log',b+'14.csv','retests/params.log']
        if k.startswith('P'):
            note+=f"独立计划及系数分别核对 {x['plan_exact']}、{x['coeff_exact']} 组，转置回映 {x['transpose_exact']} 组。"
        remarks={
        'C01':'729 组轴掩码 × 3 种模式 × 双端顺序，另验默认值与非法重叠。',
        'C03':'含 COM 偏移及非单位朝向。缺同一场景平移前后全部 Jacobian 和力矩成对对照。',
        'C04':'世界、静态、运动学及动态端点换序。',
        'C05':'另测有符号跨 π 40 步及恢复 8 次，未承诺从单个姿态反演任意圈数。',
        'C07':'含单摆退化，拒绝独列。详细限制见 C27。',
        'C13':'含棱锥与互斥组合，未对完整四角逐项扫界。',
        'C14':'仅测直线双向阈值和反弹，未穷尽角限位反弹。',
        'C23':'另有 96 组未饱和弹簧，比较两种质量模式。',
        'C24':'另有 16 组批步与 48 个单步，力和冲量单位分开。',
        'C25':'单驱动行输出开关已对照，缺混合驱动逐行力矩求和断言。',
        'C26':'包含零值及小倍率拒绝，负值单测。非单位倍率成功样本才对照系数。',
        'C27':'30 组均只到预览，实际步骤因极小正响应或零响应等被拒绝。没有独立进程连续穿过退化点的通过证据。',
        'P01':'逐字段、20 行满容量、短缓冲，拒绝样本只核对已可见字段。',
        'P02':'检查双端偏心和实取 Jacobian，缺所有双端初速的独立重建。',
        'P03':'连续改参、预览及实跑已比对。没有对每次预检和运动学变更后的内部构行次数独立计数。',
        'P04':'合法零行与错误拒绝分别统计。',
        'P05':'8 项真实保留，40 项受控省略策略。受控删行不证明真实关节在相同条件下已删行。',
        'P09':'正交计划可复核。缺实际秩亏、删行与混合反馈联合覆盖。',
        'P11':'实取行 Tᵀ 回映已核。真实矩形删行不足，不授予任意跨步逆映射。',
        'P12':'零、极小、非单位和普通响应分测。长力臂、非有限输入的全组合仍缺。',
        'P13':'开关和小响应拒绝已核，未逐一验证每个浮点阈值的相邻可表示数。',
        'P14':'小弹簧拒绝与成功分开。原版工作进程微小系数样本仅固定步长，宿主另列。',
        'P15':'以实取初速及响应校验系数。外载重建另见 A11，不外推到任意速度来源。',
        }
        for code,f in [('C05','cover'),('C23','elastic'),('C24','multi'),('P05','compact')]:
            if k==code:paths.append(orig('extra/scalar')+f+'.csv')
        if k in ['C23','C24','C25']:paths.append(ot+'equivalence.csv')
        return part if k in 'C03 C13 C14 C25 C27 P02 P03 P05 P09 P11 P12 P13 P14'.split() else yes,note+remarks.get(k,''),paths
    if k in ['C14','C23','C27','P12','P13','P14','P15']:
        assessment={
          'C14':(yes,'两方向 × 3 档速度 × 4 档质量，阈值 1，反弹系数 0.625。阈值内及等于时末速近零，超阈值反向 0.78125。只据直线硬限位判定。'),
          'C23':(part,'16 组线性力与加速度弹簧含偏心、质量与倍率。相同响应对照和非单位响应分离已核。角驱动未做相同组合的独立轨迹对照。'),
          'C27':(part,'π 附近 9 姿态 × 4 档质量 × 5 帧。完成有限性和确定性检查。缺同轨迹 SDK 对照，原版另见 H03。'),
          'P12':(yes,'32 个响应输入，20 个成功，4 个零响应和 8 个微小正响应被拒。含力臂 4，按质量倍率与惯量重算正响应。'),
          'P13':(part,'1e−10 和 1e−8 被拒，1e−6 起有成功样本。没有将原版 PGS 的小响应许可映射成 TGS 开关。'),
          'P14':(part,'40 组 K、D、步长与质量交叉，成功 14，拒绝 26。未证明 TGS 有原版小弹簧放宽许可。'),
          'P15':(part,'实取响应、速度、逆对角、偏置、CFM、两阶段 RHS 及冲量限幅。TGS 使用子步系数，缺同输入独立 SDK TGS 全字段对照。')}
        status,note=assessment[k]
        return status,'每精度每路重复两次。'+note,dom+[rel]
    if k.startswith('K'):
        rec=cache[k,]
        assert rec['original_worker']=='受测范围通过'
        return yes,rec['scope']+'。顺序 17 原进程复核 '+rec['original_worker_evidence']+'。本轮另跑两种内核配对、缓存掩码与宿主双精度种子。受控换基与真实启动分列。',[b+'17.csv',b+'17.log','ipc2/scalar/on-paired.csv','ipc2/simd/on-paired.csv',edge('masks_scalar.csv'),'retests/fp7routes_double.csv']
    if k.startswith('L'):
        v=life[k,t]
        assert v['result']=='受测范围通过'
        e=[b+'18.csv',b+'18.log']
        if origpath:
            e.extend([ot+'cases.csv','cross2/d6.log',edge('rollback_scalar.csv')])
        else:
            f={'L02':'islands18','L04':'atomic18','L07':'atomic18','L09':'islands18','L10':'ccd18' if tgs else 'atomic18','L12':'recovery'}[k]
            e.extend(['release/'+f+'_double.csv','san/'+f+'_float.csv',rel])
            if k=='L02':e.append('profile/rows.csv')
            if k=='L10' and tgs:e.append(edgep)
        return yes,v['scope']+'。'+v['evidence']+'。只按公开生命周期合同判定。',e
    if k.startswith('F'):
        if tgs:
            v=contact[k,t]
            f={'F01':'guards','F04':'angular','F06':'axes','F07':'angular','F08':'gyro','F09':'boundary'}[k]
            return yes if v['status']=='受测范围通过' else part,'显式 D6S 路径。'+v['scope']+'，'+v['evidence']+'。只改 Bullet 标志仍不能代替 D6S 许可。',[b+'16.csv',b+'16.log','release/'+f+'_double.csv','san/'+f+'_float.csv',edgep]
        assert k=='F09'
        if origpath:return part,'原进程冷接触许可与求解前拒绝分测，守卫 20 项、成功 56 帧。尚无限制域外任意拓扑或 CCD 的原版支持。',['cross2/d6.log','cross2/linux_all.log',edge('rollback_scalar.csv'),b+'18.csv']
        return part,'SI 冷接触的许可与拒绝按现有接口核验。滑动各向异性与非零传送带互斥。未将双接触后端或任意拓扑外推为支持。',['release/guards_double.csv','san/boundary_float.csv',rel]
    if k in ['S04','S05','H02','H03']:
        if origpath:
            v=motion[k,]
            return diff,v['本次同语义结果']+'。'+v['单列差异或范围']+'。原始跨语义严格判据保留。',[b+'15.csv',b+'15.log',ot+'cases.csv']
        return diff,'宿主双阶段默认位置、速度 RHS 分别 26、27 项超界。HOST64 为 27、23。SOURCE32 为 0、0。累计冲量和上下界均未超界。',[rhs,'precision3/host64/summary.json','precision3/source32/summary.json','retests/fp7phase_double.csv']
    if k=='S01':
        if origpath:return yes,'配对原版与两种工作进程守卫通过，拒绝与重入分开。',['cross2/d6.log','cross2/linux_all.log',edge('rollback_simd.csv'),b+'17.log']
        return part,'宿主配对、后端选择与路由守卫已核。内部交错 SI 按宿主调度，未复刻原版上下文的所有错配条件。',[rel,four]
    if k=='S07':
        if origpath:return yes,'倍率计划、非单位正响应和允许的微小响应按原版实际准备行核对。独立计时见 B04。',[ot+'rows.csv',ot+'coverage.csv',orig('simd')+'coverage.csv']
        return yes,'线性与偏心响应、质量倍率、带载冲量已核。混合网格中的比例变化不等于原版等精度加速。',dom+[loaded]
    if k in ['S09','S10','S11']:
        if origpath:
            return part,{'S09':'独立世界、分组与拒绝守卫。','S10':'运动学和世界端点实取行一致。','S11':'保留原版陀螺许可及拒绝证据。'}[k]+'未完成全部分岛、运动学与陀螺拓扑交叉。',[ot+'cases.csv',b+'18.csv','cross2/d6.log','frozen/acceptance.csv']
        f={'S09':'islands','S10':'platform','S11':'gyro'}[k]
        return yes,{'S09':'接触合岛、独立分量、带载独立岛及长链。','S10':'运动学平台与传送带，另测运动学端点。','S11':'D6S 显式开启，陀螺接触 12/12 对照。'}[k]+'按宿主 TGS 支持域验收，未赋予原版 PGS 许可。',['release/'+f+'_double.csv','san/'+f+'_float.csv',rel,b+'16.csv',loaded]
    if k=='M06':
        return part,'双精度与单精度 tree_direct、endurance、stability、restore 通过。直接 link 限扩展 TGS，树状态限同世界。大规模纯刚体链另列。',[rel,loaded,grid]
    if k=='B03':
        msg={'1':'纯双阶段双精度 HOST64/MIXED64 各 56/96，SOURCE32 为 96/96。另测混用每精度 96/96 实际受力。',
             '3A':'混用每精度 96/96 实际受力，但原 4+2 严格 0/8。24+8 或两次 8+4 各 8/8，不替换原预算。'}.get(t,'每精度 72/96 实际受力，24/96 按合同拒绝 PGS 专属重启。')
        return diff if t in ['1','3A'] else part,msg+'新增共享体场景只验混用功能，不作原版 96 格等价计时。',[loaded,basep,'budget/scan.csv',grid]
    if k=='B04':
        if origpath:return part,'两种内核各重编 33 个原版单元，启用 21 个阶段计数器，逐文件核对关闭与开启结果。未在 IPC 进程内对完整 96 格做等预算剖析。',['ipc2/scalar/summary.json','ipc2/simd/summary.json','ipc2/scalar/stages.csv','ipc2/simd/stages.csv']
        return yes,'四路双精度及单精度共 120 个物理签名相等。关闭、只读钩子、逐行读回分测。限公开事件区间，嵌套时间不能相加。',['profile/summary.json','profile/phases.csv','profile/signatures.csv']

    if k in ['H01','H04']:
        return (diff if k=='H01' else wait),('Linux Release 187/191，Checked 188/191。Windows 仅完成 540 tick 离线推理，原生 C++、vc143 Checked 和交互未过。' if k=='H01' else '重放 81/81 的退出与标记一致，117 CSV 一致。原版起身和最终策略缺输入，按用户决定待验。公开策略短程 12/18，长程 3/6，不能替代原版。'),[b+'20.csv',b+'20.log',b+'coverage191.csv','retests/archives.log']
    if k in ['H05','X15']:
        return diff,'原始标量 107/108，PhysXDomains-phases 20 行场景实际回退 1 次，断言要求 2 次。SIMD 108/108。各自与直跑一致，回退不能算 Newton 收敛。',[b+'19.csv',b+'19.log','retests/archives.log']
    if k=='X13':
        return yes,'每精度 16 次许可或 posttick 中止，共 32 次中止及 128 次冷恢复对照。含后续子步异常，原版另验 20 项守卫。不撤销回调与 I/O。',[edgep,edge('contact_float.csv'),'release/ccd18_double.csv','cross2/d6.log']
    if k=='X16':
        return diff,'顺序 21.5 无外部关节的 PGS 开销检查维持通过。双精度 40/96 格仍超差，三 A 原预算 0/8。额外迭代与诊断耗时不计为等误差优势。',[b+'13.log',b+'21pgs.log',b+'residual.csv','profile/phases.csv',basep,grid]
    if k=='A02':
        return yes,'每内核 3 轴 × 3 中心，同输入旧入口返回 5，统一硬限位保留两行，软中心为零行。',[orig(m)+'zero_width.csv' for m in ('scalar','simd')]
    if k=='A07':
        return yes,'两种内核共 192 帧，世界与关节开关、重启、Stored、外载交叉。零种子进入位置掩码，速度掩码另需重启，非零计数独立。',[edge('masks_'+m+'.csv') for m in ('scalar','simd')]
    if k=='A10':
        return part,'80 项直行、72 项混合行异常，另有 52 项映射对照。可重建来源并核对重试。工作进程错误仅有消息，不能从公开 ABI 直接取完整结构化身份、数值和分类。',[edge(f+'_'+m+'.csv') for f in ('errors','maps','mixed') for m in ('scalar','simd')]
    if k=='A11':
        return part,'192 场 × 4 个执行端，共 2304 行。SOURCE32 的系数、RHS 和阶段冲量与原版一致。独立重算最大差 9.40e−8 内，double 初速 248 个字段、末态 226 个字段非位相同。HOST64 不在该对照内。',[edge('loads_summary.csv')]+[edge('loads_rows_'+m+'.csv') for m in ['scalar','simd','float','double']]
    if k=='A12':
        return yes,'原版两种构建各 20 项守卫、42 个克隆重试。另验 12 项角色和许可，含有动作、接触及取消许可。未承诺外部副作用恢复。',['cross2/d6.log','cross2/linux_all.log',edge('rollback_scalar.csv'),edge('rollback_simd.csv')]
    raise ValueError((k,t))
head=['表','编号','路由','能力','顺序13状态','原验收条件','原边界与理由','顺序22判定','补验结果和适用边界','证据相对结果根目录']
audit=[]
allrows=[]
seen=set()
for table,n,needed in [('acceptance',540,155),('integration',16,3),('additional',16,5)]:
    original=[r for r in csv.reader(io.StringIO(txt('frozen/'+table+'.csv'))) if r]
    assert len(original)==n+1
    current=[original[0]+head[-3:]]
    main=table=='acceptance'
    count=0
    for r in original[1:]:
        k=r[0]
        t=aliases[r[2]] if main else table
        assert (k,t) not in seen
        seen.add((k,t))
        old=r[5 if main else 7]
        if old in ['部分','有差异']:
            status,msg,paths=rate(k,t)
            ev=' | '.join(file(p) for p in paths)
            audit.append([table,k,t,r[1 if main else 3],old,r[11 if main else 6],r[8 if main else 9],status,msg,ev])
            current.append(r+[status,msg,ev])
            count+=1
        else:
            assert old in ('受测通过','不适用'),old
            status=old
            current.append(r+[old,'沿用冻结判定，不计作新增补验。','frozen/'+table+'.csv'])
        allrows.append(status)
    assert count==needed,(table,count)
    write(table+'.csv',current)
assert len(audit)==163 and len(seen)==572
write('retest.csv',[head]+audit)
pending=[r for r in audit if r[7]!=yes]
write('open.csv',[head]+pending)
results=Counter(r[7] for r in audit)
stats={'total':len(audit),'original':dict(Counter(r[4] for r in audit)),'reviewed':dict(results),'open':len(pending),
       'all_572':dict(Counter(allrows)),'by_route':{t:dict(Counter(r[7] for r in audit if r[2]==t)) for t in [*aliases.values(),'integration','additional']},
       'changed':dict(Counter(r[4]+' → '+r[7] for r in audit)),
       'strict_pass':not pending}
save('summary.json',(json.dumps(stats,ensure_ascii=False,indent=2)+'\n').encode())
print('Evidence MATCH',json.dumps(stats,ensure_ascii=False))
if opt.strict and pending:sys.exit(3)
