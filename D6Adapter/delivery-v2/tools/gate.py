"""Build the release evidence matrix. Exit 3 means reproducible delivery with open acceptance issues."""
from pathlib import Path
import sys,hashlib,subprocess as sp,csv,json,xml.etree.ElementTree as ET,os
if not __debug__:raise SystemExit('Use python without -O')
S=Path(__file__).resolve().parent.parent
R,O=map(Path,sys.argv[1:3])
O.mkdir()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8'))
def dump(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def step(n):
    return (R/(n+'.rc')).read_text().strip()=='0'
def xml(f,n):
    root=ET.parse(R/f).getroot()
    tests=root.findall('testcase')
    assert len(tests)==n==int(root.get('tests')) and all(int(root.get(k,0))==0 for k in ['failures','errors','skipped','disabled']),f
    assert all(v.get('status')=='run' and all(v.find(k)==None for k in ('failure','error','skipped')) for v in tests),f
    assert len({x.get('name') for x in tests})==n
    return {x.get('name'):x.findtext('system-out','') for x in tests}
sp.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=S,check=True)
sp.run([sys.executable,'-B',S/'ledger/run.py','--verify',S/'evidence'],check=True)
for f in (S/'tools').iterdir():
    if f.suffix=='.py':compile(f.read_bytes(),str(f),'exec')
    elif f.suffix=='.sh':sp.run(['bash','-n',f],check=True)
for k in ('before after final rebuild host host-san relink original original-san loads loads-san public2 public2-validation measure-build pack1 examples shipped history origins baseline').split():
    assert step(k),k
for k in ('before','after','final'):
    log=(R/(k+'.log')).read_text()
    assert all(x in log for x in ['MATCH D6','MATCH bullet_p','D6 v2 Step 1 MATCH 142 adapter files','Verification passed','Source and syntax OK'])
    assert (R/(k+'.git')).read_bytes()==(R/'before.git').read_bytes()
for k in ('host','host-san','relink'):xml(k+'/results.xml',148)
for k in ('batch','batch-san'):xml(k+'/results.xml',6)
for k in ('loads','loads-san'):assert 'PASS checks=16682 submissions=176' in (R/k/'test.log').read_text()
for d in ['host','host-san']:
    assert 'inputs=7696 accepted=7679 rejected=17 zero=48' in (R/d/'oracle.log').read_text()
    assert 'rows=51319 comparisons=1129018 kinds=0x1fff flags=0x7f differences=0' in (R/d/'oracle.log').read_text()
    assert 'plans=61432 empty=384 forward_only=8' in (R/d/'corpus.log').read_text() and 'differences=0' in (R/d/'corpus.log').read_text()
xml('history/consumer.xml',1)
assert 'HISTORY_RELOCATED' in (R/'history.log').read_text()
for p in ('tree','public2'):
    entries=xml('baseline/'+p+'.xml',45)
    xml('shipped/'+p+'.xml',5)
    assert 'seed_masks=1/1' in entries['original_drive'] and 'original_abi' in entries
    assert all(k+'_'+prec+'_'+r in entries for k in ('mixed','abi','closed','route') for prec in ('float','double') for r in ('1','2','3A','3B'))
assert 'seed_masks=1/1' in (R/'shipped/batch.txt').read_text()
assert sha(R/'D6Adapter-Linux-x86_64.tar.gz')==(R/'pack1/archive.sha256').read_text().split()[0]
off=rows(R/'baseline/compare.csv')
assert len(off)==16 and len({(x['config'],x['precision'],x['route']) for x in off})==16
assert all(x['stock']==x['loaded']==x['closed'] and len(x['stock'].split(','))==11 for x in off)
assert 'OFF PASS' in (R/'baseline.log').read_text()
assert read(R/'origins/summary.json')==dict(entries=98,units=7,profiles=2,precisions=2,paired_cases=16,external_errors=17,source_intact=True)
orig=rows(R/'origins/calls.csv')
assert len(orig)==98
for v in orig:
    a,b=('external','builtin') if v['policy']=='1' else ('builtin','external')
    assert int(v[a])>0 and int(v[b])==0 and int(v['rc'])==int(v['blocked'].lower()==a)
demo=read(R/'examples/profile.json')
assert [demo[k] for k in ('ordinary_examples','source_units','full_identical','first_identical')]==[8,33,96,32] and len(demo['profile_stages'])==21
prev=R.parent/'d6-external-v2-step20-20261219-0346'
patches=sorted((R/'host').glob('*.patch'))
assert len(patches)==16
with (O/'patches.csv').open('x') as f:
    writer=csv.writer(f);writer.writerow(['file','sha256','matches_step20','files','targets'])
    for p in patches:
        q=prev/'host'/p.name
        assert sha(p)==sha(q),p
        files=[l[4:].split('\t')[0] for l in p.read_text().splitlines() if l.startswith('+++ ')]
        assert files and (p.name!='solver-hooks.patch' or len(files)==6)
        writer.writerow([str(p.relative_to(R)),sha(p),'yes',len(files),' | '.join(files)])
files='summary.json rows.csv comparisons.csv phase-deltas.csv double.rows double.csv double.phase.csv double.legacy.csv float.rows float.csv float.phase.csv float.legacy.csv source.csv source.phase.csv sdk.rows sdk.csv'.split()
with (O/'numerics.sha256').open('x') as h:
    for name in files:
        p=R/'numeric'/name
        assert sha(p)==sha(prev/'numeric'/name)==sha(R/'public2/numeric'/name),name
        print(sha(p)+'  numeric/'+name,file=h)
numeric=read(R/'numeric/summary.json')
assert numeric['raw_differences']=={'float':0,'double':0} and numeric['samples']==15360 and numeric['fields']==12512
assert numeric['unexpected']==['double/phase'] and not step('numeric')
assert numeric['phase']['double']['outside']==dict(position_rhs=26,velocity_rhs=27,position_total=0,velocity_total=0,lower=0,upper=0)
past=read(S/'evidence/step19/gate.json')
def check(msg,ok=True):return {'passed':ok,'evidence':msg}
cur={
 'rebuild':check('host、host-san、relink 各 148/148。batch、batch-san 各 6/6。见各自 results.xml。'),
 'clients':check('baseline/{tree,public2}.xml 各 45/45。shipped/ 另复建安装自带示例。'),
 'abi':check('baseline/*.xml 的 original_abi、abi_*。缺文件、缺符号、错误 ABI、容量和未知标志。'),
 'precision':check('baseline/*.xml 的 original_abi、abi_*。浮点输入边界与拒绝。'),
 'reload':check('baseline/*.xml 的 original_abi、abi_*。独立运行库与插件卸载、再加载，静态宿主仅卸载提供者。'),
 'capability':check('baseline/*.xml，original_abi、abi_* 与 mixed_*。逐路验证已测能力。'),
 'origins':check('origins/summary.json、calls.csv。原进程 2 次，宿主 16 个组合各 6 次。'),
 'paired':check('origins/calls.csv。策略 1 和策略 0 对照，逐入口禁用，含预期失败。'),
 'off':check('baseline/compare.csv、dependencies.csv。16 个宿主组合与原宿主对照。独立工作进程另有自己的 Bullet。'),
 'standalone':check('baseline/*.xml 的 original_drive 与 loads{,-san}/test.log。非零种子与批量载荷。'),
 'baseline_demo':check('examples/ 原仓 8 个演示的 CSV。'),
 'profile':check('examples/profile.json。33 单元，96 组全程与 32 组首步，原仓直跑。'),
 'history':check('history/consumer.xml 安装消费通过。顺序 19 仍为 107/108，PhysXDomains-phases 失败。',past['history']['passed']==past['history']['total']),
 'hashes':check('before、after、final 的 .log 和 .git，review/patches.csv。'),
 'numeric':check('numeric/summary.json、review/numerics.sha256。两配置复现双精度阶段 RHS 超差。顺序 19 的 SDK 失败保留。',step('numeric') and past['passed']),
 'performance':check('delivery-v2/evidence/step20 与 examples/profile.json。只确认记录和复核，不代表各路达到性能要求。')}
dump(O/'current.json',cur)
sp.run([sys.executable,'-B',S/'matrix/run.py',S/'evidence',O/'current.json',O/'matrix'],check=True)
s=read(O/'matrix/summary.json')
assert not s['absent_current'] and s['coverage_rows']==540
g=dict(sdk_install_accepted=True,original_sources_unchanged=True,strict_passed=s['strict_passed'],
    sdk_sha256=sha(R/'D6Adapter-Linux-x86_64.tar.gz'),history_archive_sha256=sha(R/'history/install.tar.gz'),
    checks_not_passed=s['failed_current'],features=s['verdicts'],integration=s['X'],additional=s['A'],
    original_sdk_release=past['sdk']['passed'],original_sdk_checked=past['checked-sdk']['passed'],history=past['history']['passed'])
dump(O/'gate.json',g)
print(json.dumps(g,ensure_ascii=False))
sys.exit(0 if g['strict_passed'] else 3)
