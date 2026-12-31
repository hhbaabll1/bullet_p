"""Independent step-21 evidence checker. Does not treat upstream xfail as green."""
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
import measure
if emit:assert not (R/'SHA256SUMS').exists()
else:
    verify(S,'SOURCE.sha256')
    verify(R,'SHA256SUMS')
table,performance=measure.summarize(R)
save('performance.csv',table)
for n,hash_ in [('run.py','03cd2ea16e391e61e644ecbb78648dc195608a8dd2abeb67f9215982aa607b39'),('fixture.cpp','927e754c3ca11088961b7b2c9240660d29e58aae62783ce50f573c8175d390e1')]:
    assert digest(S/n)==hash_
for n,hash_ in [('frames','77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),('events','d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    assert digest(R/'four'/(n+'.csv'))==hash_
assert 'FOUR PASS pairs=917 negatives=605' in read(R/'four.log')
for time in ['before','after']:
    log=read(R/(time+'.log'))
    assert all(n in log for n in ('D6 MATCH metadata','bullet_p MATCH metadata','ADAPTER RETAINED PASS --quick'))
for mode in ['release','san']:
    assert '100% tests passed out of 40' in read(R/('test-'+mode)/'ctest.log')
    assert mode+' observations 40 byte differences []' in read(R/'archive.log')
for p in ('float','double'):
    test=rows(R/'native'/(p+'.csv'))
    assert len(test)==1101 and len({r['test'] for r in test})==1101 and len({r['target'] for r in test})==20
    assert all((r['stock'],r['base'],r['new'])==('0','0','0') for r in test)
    for name in ('edit','rotation','main','transition'):
        path=p+'-'+name+'.csv'
        raw=(R/'old-api'/path).read_bytes()
        for mode in ('release','san'):
            assert raw==(R/(mode+'-api')/path).read_bytes()
        if name=='edit':assert b'edits=234 rejected_and_retried=208' in raw
        if name=='transition':
            assert raw==(R/'trace-api'/path).read_bytes()
            c={r['case']:r for r in rows(R/'trace-api'/path)}
            assert len(c)==16 and c['reject']['steps']=='-1' and c['retry']['steps']=='1'
            assert c['advanced-tgs']['tgs_rows']=='2' and c['retired']['tgs_rows']=='1'
            assert c['derived']['tgs_rows']=='2' and c['advanced-pgs-no-listener']['si_rows']=='1'
assert 'OFFLINE PASS' in read(R/'pack-log.log')
assert '100% tests passed out of 8' in read(R/'pack-log.log')
assert 'FUNCTIONAL MATCH' in read(R/'functional.log')
archives=json.loads(read(R/'archive.json'))
assert len(archives)==6
package=R/'D6HostCost21-PGS-linux-x86_64.tar.gz'
with tarfile.open(package,mode='r|gz') as z:
    hashes={t.name:hashlib.sha256(z.extractfile(t).read()).hexdigest() for t in z if t.isfile()}
for a in archives:
    assert a['changed']==['btPhysXTgsDynamicsWorld.cpp.o','btSequentialImpulseConstraintSolver.cpp.o']
    if a['build']=='release':
        assert hashes['HostCost21/release/install/host/lib/'+a['scalar']+'/libBulletDynamics.a']==a['after']
        assert a['after'] in read(R/'official/inputs.sha256')
        assert a['before'] in read(R/'baseline/inputs.sha256')
for n in ['official','confirm']:
    assert read(R/n/'executables.sha256')==read(R/'official/executables.sha256')
    assert (R/n/'driver.sha256').read_text().startswith(digest(S/'fixture.cpp'))
extra=rows(R/'pgs-extra/comparisons.csv')
assert read(R/'pgs-extra/executables.sha256')==read(R/'official/executables.sha256')
info=json.loads(read(R/'pgs-extra/summary.json'))
assert info['frames']==652800 and info['blocks']==20 and info['samples']==51
assert len(extra)==10 and all(t['matching']=='1' and t['strict']=='1' for t in extra)
probe={t['precision']:{'overhead_pct':round((1/float(t['speed_ratio'])-1)*100,4),'decision':t['decision']} for t in extra if t['group']=='D_all'}
from statistics import median
blocks=rows(R/'pgs-extra/blocks.csv')
assert len(blocks)==200
for x in extra:
    def center(arm):return [float(v['center_us']) for v in blocks if v['precision']==x['precision'] and v['arm']==arm]
    a,b=center(x['ref']),center(x['candidate'])
    assert len(a)==len(b)==20 and median(u/v for u,v in zip(a,b))==float(x['speed_ratio'])
flag=any(any(s['slower']) for s in performance.values())
extra_flag=any(t['decision']=='slower' for t in extra)
import residual
data,crit=residual.audit(R,table)
save('residual.csv',data)
changes=json.loads(read(R/'vs21.json'))
assert len(changes)==2
for v in changes:
    assert v['changed']==['btSequentialImpulseConstraintSolver.cpp.o']
    assert v['before'] in read(R/'baseline/inputs.sha256') and v['before'] in read(R/'official/inputs.sha256')
    assert v['after'] in read(R/'official/inputs.sha256')
summary=dict(step='21.1-21.5',pgs_residual=crit,physical_signatures='MATCH',configuration_count=72,frames_per_campaign=230400,performance=performance,pgs_extra=probe,
    primary_slowdown=flag,status='MEASURED_REGRESSION' if flag else ('PGS_RESIDUAL' if extra_flag or not crit['passed'] else 'PGS_RESIDUAL_CLEARED'),zero_cost_proven=False,additional_regressions=[t['precision']+' '+t['group'] for t in extra if t['decision']=='slower'],
    strict_all=False,host_tests=2202,host_comparisons=6606,release_tests=40,asan_ubsan_tests=40,
    package_sha256=digest(package))
save('summary.json',json.dumps(summary,indent=2,sort_keys=True)+'\n')
print('Evidence MATCH |',summary['status'],'| 72 configurations x 2 | 2202 host tests x 3 | 40+40 | 917+605')
if summary['status']!='PGS_RESIDUAL_CLEARED':sys.exit(2)
