"""Independent step-19 evidence checker. Does not treat upstream xfail as green."""
import csv, hashlib, io, json, sys, tarfile
import xml.etree.ElementTree as ET
from pathlib import Path
if not __debug__:raise RuntimeError('Assertions required')
S=Path(__file__).resolve().parent
R=Path(sys.argv[1]).resolve()
emit=sys.argv[2:]==['--emit']
assert emit or len(sys.argv)==2
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return p.read_text(encoding='utf-8')
def verify(base,manifest):
    keep=set()
    for line in read(base/manifest).splitlines():
        sub=line[68:]
        assert line[64:68]=='  ./' and sub not in keep and (base/sub).resolve().is_relative_to(base)
        assert digest(base/sub)==line[:64],sub
        keep.add(sub)
    assert keep and keep=={v.relative_to(base).as_posix() for v in base.rglob('*') if v.is_file() and v!=base/manifest}
def save(name,s):
    if emit:(R/name).write_bytes(s.encode('utf-8'))
    else:assert (R/name).read_bytes()==s.encode('utf-8'),name
def rows(p):return list(csv.DictReader(io.StringIO(read(p))))
verify(S,'SOURCE.sha256')
if not emit:verify(R,'SHA256SUMS')
def records(p):
    return [a for a in csv.reader(io.StringIO(read(p))) if a and a[0] in ['matrix','status','fallback']]
assert 'PASS L01-L12' in read(R/'prev.log')
for name,mode in [('before','--full'),('after','--quick')]:
    s=read(R/(name+'.log'))
    for tag in ['D6 MATCH metadata','bullet_p MATCH metadata','Verification passed','ADAPTER RETAINED PASS '+mode]:
        assert tag in s
assert 'PAIRED MATCH' in read(R/'before.log')
assert 'FOUR PASS pairs=917 negatives=605' in read(R/'four.log')
for name,h in [('frames','77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),
               ('events','d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    assert digest(R/'four'/(name+'.csv'))==h
report=[['profile','item','outcome','evidence','scope']]
def mark(task,path,note,status='PASS'):
    report.append([p,task,status,f'{p}/{path}' if p else path,note])
for p in ['scalar','simd','checked']:
    d=R/p
    checks=d/'checks'
    tree=ET.parse(d/'results.xml').getroot()
    failed=[t.attrib['name'] for t in tree.findall('testcase') if t.find('failure') is not None]
    assert len(tree.findall('testcase'))==(4 if p=='checked' else 108)
    assert tree.attrib['skipped']=='0' and tree.attrib['disabled']=='0'
    assert failed==(['PhysXDomains-phases'] if p=='scalar' else []),failed
    assert int(read(d/'ctest.exit'))==(8 if failed else 0)
    mark('原始 CTest','ctest.log','107/108，原断言未通过' if failed else ('4/4' if p=='checked' else '108/108'),'UPSTREAM_FAIL' if failed else 'PASS')
    assert [x.split()[-1] for x in read(d/'exports.log').splitlines() if ' T ' in x]==['d6h_query@@D6H_2.0']
    if p=='checked':assert '-fsanitize=address,undefined' in read(d/'worker.flags')
    if p=='simd':assert '-DBT_USE_SSE' in read(d/'worker.flags')
    for n,lines in [('edge59',15),('check59',112),('fault59',384),('native59',8),('group59',320)]:
        target=checks/(n+'.csv')
        assert len(rows(target))==lines and ' PASS ' in read(checks/(n+'.log'))
        assert 'runtime error:' not in read(checks/(n+'.log')) and 'Sanitizer' not in read(checks/(n+'.log'))
        if p=='checked':assert digest(target)==digest(R/'scalar/checks'/target.name)
    a=rows(checks/'edge59.csv')
    assert {x['backend'] for x in a}==set('012') and a[-1]['dropped']=='8' and a[-1]['stored']=='512'
    assert any(int(x['met']) and int(x['unmet']) for x in a)
    mark('后端选择、阈值和容量','checks/edge59.csv','15 个世界，520 阶段，保留 512')
    a=rows(checks/'fault59.csv')
    assert sum(int(x['fallback']) for x in a)==64 and sum(int(x['rejected']) for x in a)==32
    assert [sum(x['route']==t for x in a) for t in '23']==[32,32]
    assert all(x['fallback']=='0' for x in a if x['step']=='2')
    assert 'aborts=32' in read(checks/'fault59.log')
    mark('受控失败和中止','checks/fault59.csv','96 个两步场景，普通和缩放 SI 各 32 次。另有 32 次中止')
    assert sum(int(x['calls']) for x in rows(checks/'native59.csv'))==12
    mark('原生 P2P 分离冲量','checks/native59.csv','8 个场景，12 次后端调用')
    a=rows(checks/'group59.csv')
    assert a[-1]['misses']=='35' and {x['group'] for x in a}==set('12')
    mark('分组和矩阵预算','checks/group59.csv','133 关节，40 子步，2 组，开启和关闭采集')
    a=rows(checks/'check59.csv')
    first=[x for x in a if x['scenario']=='twenty']
    assert len(first)==16 and max(float(x['state_diff']) for x in first)<=2e-5
    for x in first:
        assert x['completed']=='1' and x['status']=='37'
        assert int(x['backend_rows'])==(17 if x['reduce']=='1' and x['phase']=='0' else 20)
        if x['scaled']=='1':assert x['route']=='3'
        elif x['reduce']=='0':assert x['fallbacks']==('2' if p=='simd' else '1')
    mark('真实 Newton 回退及多子步','checks/check59.csv','8 组，112 个阶段，预检拒绝和零步')
    red=records(d/'evidence/domain-reduced.csv')
    assert len(red)==1384 and [x[2] for x in red if x[0]=='fallback']==['1','1']
    mark('成对硬限位约简','evidence/domain-reduced.csv','位置 20→17，速度 20→20')
    if p=='checked':continue
    assert digest(d/'original18.csv')=='f460e2c2d4e67224adc856a949a822baa299ef9bcecf75c6d307da9951d4230c'
    mark('顺序 18 原有生命周期','original18.csv','218 条，同前版逐字节一致')
    assert len(rows(d/'evidence/user.csv'))==130
    for tag in ('matrix_samples=280','world_samples=75','checks=581','failures=0'):assert tag in read(d/'benchmark.log')
    mark('原始 NewtonBenchmark','benchmark.log','280 个矩阵样本，75 个世界样本，581 项检查')
    q=d/'evidence/domain'
    direct=records(q/'direct.log')
    other=records(q/'external.csv')
    assert len(direct)==len(other)==1606 and not read(q/'differences.txt')
    for x,y in zip(direct,other):assert x[0]==y[0] and list(map(float,x[1:]))==list(map(float,y[1:]))
    assert [x[2] for x in direct if x[0]=='fallback']==(['1','1'] if p=='scalar' else ['2','2'])
    e=read(q/'direct.err')
    assert e.count('FAIL 20-row dependent hard pairs use verified Newton fallback')==(2 if p=='scalar' else 0)
    assert 'checks=6276 failures='+('2' if p=='scalar' else '0') in e
    mark('原版直调与外部接口','evidence/domain/external.csv','1600 个矩阵单元和 6 条状态记录')
    cross=rows(d/'cross.csv')
    assert len(cross)==76 and digest(d/'cross.csv')==digest(R/'scalar/cross.csv')
    flips=[]
    for x in cross:
        if x['phase']=='0':assert x['status']=='8'
        elif x['changed_row']=='-1':assert x['status']==('3' if x['seed']=='0' else '8')
        elif x['seed']=='0' and x['ok']=='0':flips.append((int(x['assembly']),int(x['changed_row'])))
    assert flips==[(0,14),(0,18),(1,14),(1,16),(1,18)]
    mark('两套内核交叉重放','cross.csv','76 例，输入相同时内核结果一致')
    assert 'REPLAY '+p+' MATCH' in read(R/'replay.log')
p=''
pkg=R/'D6History19-linux-x86_64.tar.gz'
with tarfile.open(pkg,'r:gz') as z:
    files={x.name for x in z if x.isfile()}
    assert not any('fault' in x for x in files)
    for k in ('scalar','simd'):
        prefix='D6History19/'+k+'/'
        assert sum(x.startswith(prefix+'libexec/d6-history-newton/') for x in files)==7
        assert z.extractfile(prefix+'include/d6hf/fallback.h').read()==(S/'fallback.h').read_bytes()
        assert b'test backend aborted' not in z.extractfile(prefix+'lib/d6-history-fp32').read()
    assert z.extractfile('D6History19/USAGE.md').read()==(S/'USAGE.md').read_bytes()
mark('独立包解压运行','replay.log','两版 C11 头、CMake 和 C++ 示例')
mark('宿主四路回归','four.log','917 组，605 个反例，帧和事件基线一致')
mark('原仓和历史输入','after.log','运行前全量检查，运行后快速检查')
f=io.StringIO()
csv.writer(f,lineterminator='\n').writerows(report)
save('matrix.csv',f.getvalue())
save('summary.json',json.dumps(dict(adapter='PASS',original_ctest={'scalar':'107/108','simd':'108/108','checked_subset':'4/4'},
    pending='scalar PhysXDomains-phases expects two fallbacks and gets one per assembly',
    direct_ipc_records_per_profile=1606,cross_replays_per_kernel=76,host_frames=11184,host_events=215712,
    source_sha256=digest(S/'SOURCE.sha256'),package_sha256=digest(pkg)),indent=2)+'\n')
print('D6HF PASS | upstream scalar 107/108 (PhysXDomains-phases FAIL), SIMD 108/108, checked 4/4 | direct=1606 x 2 | four MATCH | package MATCH')
