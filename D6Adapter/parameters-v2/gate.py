"""Read-only evidence check by default. Emit a separate additive C02 record on --emit."""
from pathlib import Path
from xml.etree import ElementTree as ET
import subprocess as sp, sys, csv, io, json, hashlib
S=Path(__file__).resolve().parent
A=S.parent
R=Path(sys.argv[1]).resolve()
if not __debug__ or R.parent!=A/'results' or not R.name.startswith('d6-param-step14-'):
    raise SystemExit('Use python3 -B gate.py ABSOLUTE_RESULT_DIRECTORY [--emit] [--strict]')
Q=R/'qualification'
P=R/'package'
controls=R/'controls03'
def checkfile(path,*tokens):
    s=path.read_text()
    for token in tokens:
        if token not in s:raise ValueError((path,token))
def ct(path,count):
    root=ET.parse(path).getroot()
    assert all(int(root.attrib[k])==0 for k in ['failures','skipped','disabled']),path
    assert int(root.attrib['tests'])==len(root.findall('testcase'))==count,path
    assert not root.findall('.//failure') and not root.findall('.//error'),path
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def verify(path,manifest):
    sp.run(['sha256sum','-c','--quiet',manifest],cwd=path,check=True)
verify(S,'SOURCE.sha256')
verify(P,'archive.sha256')
verify(controls,'source.sha256')
checkfile(R/'before.log','PAIRED MATCH','ADAPTER RETAINED PASS --full','D6 MATCH','bullet_p MATCH')
checkfile(R/'after.log','ADAPTER RETAINED PASS --quick','D6 MATCH','bullet_p MATCH')
for profile in ('tree','public2'):
    checkfile(R/'four.log',profile+' FOUR PASS pairs=917 negatives=605',
              profile+' frames 77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77 MATCH',
              profile+' events d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25 MATCH')
for mode in ('normal','sanitized'):
    ct(Q/mode/'results.xml',6)
    checkfile(Q/(mode+'-loads')/'test.log','PASS checks=16682 submissions=176','rejected_prefix_cases=41 PASS')
    checkfile(Q/(mode+'.log'),'PASS '+mode)
assert digest(Q/'normal/parameters.patch')==digest(Q/'sanitized/parameters.patch')
for tag in ('tree02','fresh02','san02'):
    ct(Q/tag/'results.xml',9)
    f=Q/tag/'full.log'
    checkfile(f,'D6J domain created=2667 rejected=5313 unsupported=21','HOST14 PASS pairs=21 live=210 rejected=546',
              'D6O domain cases=381 accepted=128 rejected=253 paired_frames=3',
              'D6O normalization accepted=62 raw_unit=30 edge_probes=36 constructors=4 witness_live=3',
              'D6U ORIGINAL PASS checks=8926','C11 PARAMETER API PASS')
    for route in range(1,5):
        for width in (4,8):
            checkfile(f,f'DOMAIN route={route} bytes={width} accepted=127 rejected=253 unsupported=1')
for tag,count in [('c11',1),('cpp',2)]:
    ct(P/(tag+'.xml'),count)
    checkfile(P/(tag+'.log'),'C11 PARAMETER API PASS')
checkfile(P/'cpp.log','D6U ORIGINAL PASS checks=8926')
checkfile(R/'package.log','D6U RELOCATION PASS')
s=json.loads((controls/'summary.json').read_text())
assert set(s)=={'sdk-raw','sdk-guarded','checked-sdk-raw','checked-sdk-guarded'}
for name,r in s.items():
    if name=='sdk-raw':
        old=A/'results/d6-external-v2-step19-20261219-0319/sse-probe/sdk-PhysXPGSParameterNormalization.err'
        err=controls/(name+'.err')
        assert err.read_bytes()==old.read_bytes()
        checkfile(err,'checks=4103 failures=29')
        assert r==dict(rc=1,callback_failures=17,getter_failures=11)
    else:
        assert r==dict(rc=0,callback_failures=0,getter_failures=0)
        checkfile(controls/(name+'.err'),'checks=4103 failures=0')
        if name.endswith('guarded'):checkfile(controls/(name+'.out'),'D6U_GUARDED_GROUP_PASS 3 invalid + 1 valid')
prior=A/'results/d6-fp64-step13-20261221-01/review/acceptance.csv'
priorRows=[r for r in csv.reader(prior.read_text(encoding='utf-8-sig').splitlines()) if r[0]=='C02']
assert len(priorRows)==5 and [r[5] for r in priorRows]==['有差异']+['受测通过']*4
buf=io.StringIO()
write=csv.writer(buf).writerow
write(['编号','入口','顺序13原判','顺序14受测结论','边界','本次证据'])
for i,row in enumerate(priorRows):
    note=('D6O 参数与显式重设通过。Release SDK 直接调用另列' if not i else
          '381 输入含 1 个 MLCP 专用选项显式拒绝。动态配对为 Host_double')
    write(['C02',row[2],row[5],'外部接口受测通过',note,'qualification/{tree02,fresh02,san02}/full.log'])
for key,route in [('sdk-raw','SDK Release 直调'),('checked-sdk-raw','SDK Checked 直调'),
                  ('sdk-guarded','SDK Release 保护入口'),('checked-sdk-guarded','SDK Checked 保护入口')]:
    raw=key=='sdk-raw'
    write(['C02',route,'单列对照','有差异' if raw else '受测通过',
           '4103 项中 29 项失败，错误日志与原件相同' if raw else '4103 项通过','controls03/'+key+'.err'])
summary=dict(scope='C02 Step 14',external_tested='PASS',strict_including_raw_release='DIFFERENCE',
    upstream_release=s['sdk-raw'], sdk=s,prior_sha256=digest(prior),source_manifest=digest(S/'SOURCE.sha256'),
    engine_ctest=[6,6],consumer_ctest=[9,9,9],relocated_ctest=[1,2],domain_cases=381,
    original_accepted=128,host_accepted=127,host_unsupported=['allow_pair_reduction=1'],
    invalid_parameters=253,host_double_pairs=21,host_double_frames=210,host_double_additional_invalid_edits=546,
    route_regression_per_profile=dict(pairs=917,negatives=605,frames='MATCH',events='MATCH'),
    package_sha256=digest(P/'D6U-linux-x86_64-step14.tar.gz'))
for file,data in [('gate.json',(json.dumps(summary,ensure_ascii=False,indent=2)+'\n').encode()),('C02.csv',buf.getvalue().encode('utf-8-sig'))]:
    dst=R/file
    if '--emit' in sys.argv and not dst.exists():
        with dst.open('xb') as f:f.write(data)
    assert dst.read_bytes()==data,file
if (R/'SHA256SUMS').is_file():verify(R,'SHA256SUMS')
print('C02 D6U + host four + guarded SDK PASS. Unmodified Release SDK DIFFERENCE (29/4103).')
if '--strict' in sys.argv:sys.exit(3)
